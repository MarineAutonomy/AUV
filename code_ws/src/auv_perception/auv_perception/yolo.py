"""YOLO (ultralytics) camera detector producing the same `Detection2D`s as the HSV detector.

Several trained models can be loaded at once (see `model_registry`); `ModelBank` keeps them and
runs exactly one, the active one chosen by the mission. On the vehicle a model should be a
TensorRT engine built ON the Jetson (engines are tied to the GPU and TensorRT version):

    auv_models export gate        # uses the registry entry's `source` weights

`.pt` and `.onnx` also load (slower). Output goes through `wire.encode_detections_2d`, so
world_tracker_node and the missions are unchanged.
"""

from __future__ import annotations

import os
from typing import Callable, Dict, List, Mapping, Optional, Sequence, Tuple

import numpy as np

from .model_registry import ModelSpec, Registry
from .vision import Detection2D


def boxes_to_detections(
    xyxy: Sequence[Sequence[float]],
    conf: Sequence[float],
    cls: Sequence[float],
    names: Mapping[int, str],
    class_map: Mapping[str, int],
    stamp: float,
    width: int,
    height: int,
    min_conf: float = 0.0,
) -> List[Detection2D]:
    """Model boxes -> Detection2D. `class_map` maps model class names to our class_ids and
    drops every other class (the registry always lists the classes a model may publish)."""
    out: List[Detection2D] = []
    for (x1, y1, x2, y2), c, k in zip(xyxy, conf, cls):
        if float(c) < min_conf:
            continue
        name = names.get(int(k), str(int(k)))
        if name not in class_map:
            continue
        class_id = int(class_map[name])
        x1, x2 = max(0.0, float(x1)), min(float(width), float(x2))
        y1, y2 = max(0.0, float(y1)), min(float(height), float(y2))
        if x2 <= x1 or y2 <= y1:
            continue
        out.append(
            Detection2D(
                stamp=stamp,
                class_id=class_id,
                u_center_px=0.5 * (x1 + x2),
                v_center_px=0.5 * (y1 + y2),
                width_px=x2 - x1,
                height_px=y2 - y1,
                confidence=float(c),
                image_width=width,
                image_height=height,
            )
        )
    return out


class YoloDetector:
    """Thin ultralytics wrapper; imports torch/ultralytics only when constructed."""

    def __init__(
        self,
        model_path: str,
        device: str = "0",
        imgsz: int = 640,
        conf: float = 0.35,
        iou: float = 0.5,
        half: bool = True,
    ) -> None:
        if not model_path or not os.path.isfile(model_path):
            raise FileNotFoundError(f"YOLO model not found: {model_path!r}")
        # Never pip-install or phone home from the vehicle at runtime.
        os.environ.setdefault("YOLO_AUTOINSTALL", "false")
        os.environ.setdefault("YOLO_OFFLINE", "1")
        from ultralytics import YOLO

        self.model = YOLO(model_path, task="detect")
        self.device = device
        self.imgsz = int(imgsz)
        self.conf = float(conf)
        self.iou = float(iou)
        self.half = bool(half) and device not in ("cpu", "")
        self.names: Dict[int, str] = {int(k): str(v) for k, v in dict(self.model.names).items()}

    def warmup(self, width: int = 640, height: int = 480) -> None:
        """First call builds CUDA/TensorRT contexts (seconds); do it before real frames."""
        self.infer_bgr(np.zeros((height, width, 3), dtype=np.uint8))

    def infer_bgr(self, bgr: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(xyxy[N,4], conf[N], cls[N]) in input-image pixels. ultralytics expects BGR arrays."""
        res = self.model.predict(
            bgr,
            imgsz=self.imgsz,
            conf=self.conf,
            iou=self.iou,
            device=self.device,
            # ultralytics 8.4 replaced `half`; an .engine keeps the precision it was exported with
            quantize=16 if self.half else None,
            verbose=False,
        )[0]
        b = res.boxes
        if b is None or len(b) == 0:
            empty = np.zeros((0,), dtype=np.float32)
            return np.zeros((0, 4), dtype=np.float32), empty, empty
        return b.xyxy.cpu().numpy(), b.conf.cpu().numpy(), b.cls.cpu().numpy()


def load_detector(spec: ModelSpec, device: str = "0", half: bool = True) -> YoloDetector:
    """Build and warm up the detector for one registry entry; raises if the file or its labels
    do not match the registry (so a bad model fails at startup, not on the first mission)."""
    det = YoloDetector(
        spec.file,
        device=device,
        imgsz=spec.imgsz,
        conf=spec.conf_threshold,
        iou=spec.iou_threshold,
        half=half,
    )
    det.warmup()
    unknown = sorted(set(spec.classes) - set(det.names.values()))
    if unknown:
        raise ValueError(f"classes {unknown} are not labels of the model (has {det.names})")
    return det


class ModelBank:
    """Every registry model loaded at startup; at most one is active (the one a mission chose).

    `factory(spec)` builds a detector (`YoloDetector` on the vehicle, a stub in tests). A model
    that fails to load is recorded in `errors` and simply cannot be activated; the others work.
    """

    def __init__(self, registry: Registry, factory: Callable[[ModelSpec], object]) -> None:
        self._registry = registry
        self._factory = factory
        self._loaded: Dict[str, object] = {}
        self._errors: Dict[str, str] = {}
        self._active = ""

    def load_all(self) -> None:
        for name, spec in self._registry.models.items():
            try:
                self._loaded[name] = self._factory(spec)
            except Exception as exc:  # missing file, torch/ultralytics absent, bad engine
                self._errors[name] = str(exc)

    @property
    def loaded(self) -> List[str]:
        return sorted(self._loaded)

    @property
    def errors(self) -> Dict[str, str]:
        return dict(self._errors)

    @property
    def active(self) -> str:
        return self._active

    def activate(self, name: str) -> None:
        """Make `name` the active model ('' = none). Raises if it is not loaded."""
        if not name:
            self._active = ""
            return
        if name in self._errors:
            raise RuntimeError(f"model '{name}' failed to load: {self._errors[name]}")
        if name not in self._loaded:
            raise KeyError(f"model '{name}' is not loaded (loaded: {self.loaded})")
        self._active = name

    def current(self) -> Optional[Tuple[ModelSpec, object]]:
        """(spec, detector) of the active model, or None."""
        if not self._active:
            return None
        return self._registry.models[self._active], self._loaded[self._active]


def image_msg_to_bgr(data, width: int, height: int, step: int, encoding: str) -> Optional[np.ndarray]:
    """sensor_msgs/Image rgb8|bgr8 payload -> HxWx3 BGR array (handles row padding)."""
    enc = encoding.lower()
    if enc not in ("rgb8", "bgr8") or width <= 0 or height <= 0:
        return None
    step = step if step >= width * 3 else width * 3
    buf = np.frombuffer(data, dtype=np.uint8)
    if buf.size < step * height:
        return None
    img = buf[: step * height].reshape(height, step)[:, : width * 3].reshape(height, width, 3)
    return np.ascontiguousarray(img[:, :, ::-1] if enc == "rgb8" else img)
