"""YOLO model registry: which trained models exist on the vehicle and how to use them.

One YAML file (`vehicle_data/models/registry.yaml`, next to the weights). Each entry is one trained model:

    models:
      gate:
        file: gate/model.engine        # relative to the registry folder (or absolute)
        classes: {gate: 1}             # model label -> class_id published to the tracker/missions
        conf_threshold: 0.35
        iou_threshold: 0.5
        imgsz: 640
        source: gate/model.pt          # optional: weights the engine was exported from
        notes: "pool set v2"           # optional, free text

The perception node loads every entry; a mission picks one by name (`camera_model`). This module
is pure Python (no ROS, no torch) so it is shared by the node, the missions and `auv_models`.
"""

from __future__ import annotations

import os
import re
from dataclasses import dataclass, field
from typing import Any, Dict, List, Mapping, Optional

import yaml

REGISTRY_FILE_NAME = "registry.yaml"
_NAME_RE = re.compile(r"^[a-z][a-z0-9_]{0,31}$")
_ALLOWED_KEYS = {"file", "classes", "conf_threshold", "iou_threshold", "imgsz", "source", "notes"}


@dataclass(frozen=True)
class ModelSpec:
    name: str
    file: str  # absolute path (resolved against the registry folder)
    classes: Mapping[str, int]  # model label -> class_id
    conf_threshold: float = 0.35
    iou_threshold: float = 0.5
    imgsz: int = 640
    source: str = ""
    notes: str = ""

    def class_id(self, label: str) -> int:
        """class_id for a model label; KeyError lists the labels the model actually has."""
        if label not in self.classes:
            raise KeyError(f"model '{self.name}' has no class '{label}' (has {sorted(self.classes)})")
        return int(self.classes[label])


@dataclass(frozen=True)
class Registry:
    path: str
    models_dir: str
    models: Mapping[str, ModelSpec] = field(default_factory=dict)

    def get(self, name: str) -> ModelSpec:
        """Model by name; KeyError lists the registered names."""
        if name not in self.models:
            raise KeyError(f"model '{name}' is not in {self.path} (registered: {sorted(self.models)})")
        return self.models[name]


def _check_entry(name: str, raw: Any, models_dir: str, errors: List[str]) -> Optional[ModelSpec]:
    where = f"models.{name}"
    n_before = len(errors)
    if not _NAME_RE.match(name):
        errors.append(f"{where}: name must match {_NAME_RE.pattern} (lower case, digits, '_')")
    if not isinstance(raw, dict):
        errors.append(f"{where}: must be a mapping")
        return None
    unknown = sorted(set(raw) - _ALLOWED_KEYS)
    if unknown:
        errors.append(f"{where}: unknown keys {unknown}")

    file_entry = raw.get("file")
    if not isinstance(file_entry, str) or not file_entry:
        errors.append(f"{where}.file: required (path to the .engine, .pt or .onnx)")
        file_entry = ""
    path = file_entry if os.path.isabs(file_entry) else os.path.join(models_dir, file_entry)

    classes_raw = raw.get("classes")
    classes: Dict[str, int] = {}
    if not isinstance(classes_raw, dict) or not classes_raw:
        errors.append(f"{where}.classes: required, a mapping of model label -> class_id")
    else:
        for label, cid in classes_raw.items():
            if isinstance(cid, bool) or not isinstance(cid, int) or cid < 0:
                errors.append(f"{where}.classes.{label}: class_id must be an integer >= 0")
            else:
                classes[str(label)] = int(cid)
        ids = list(classes.values())
        if len(set(ids)) != len(ids):
            errors.append(f"{where}.classes: class_ids must be unique within a model")

    def num(key: str, default: float, lo: float, hi: float, is_int: bool = False) -> float:
        value = raw.get(key, default)
        ok = isinstance(value, (int, float)) and not isinstance(value, bool)
        if not ok or not (lo <= value <= hi):
            errors.append(f"{where}.{key}: must be a number in [{lo}, {hi}], got {value!r}")
            return default
        return int(value) if is_int else float(value)

    conf = num("conf_threshold", 0.35, 0.0, 1.0)
    iou = num("iou_threshold", 0.5, 0.0, 1.0)
    imgsz = num("imgsz", 640, 32, 4096, is_int=True)
    if len(errors) > n_before:
        return None
    return ModelSpec(
        name=name,
        file=os.path.normpath(path),
        classes=classes,
        conf_threshold=conf,
        iou_threshold=iou,
        imgsz=imgsz,
        source=str(raw.get("source", "") or ""),
        notes=str(raw.get("notes", "") or ""),
    )


def parse_registry(data: Any, path: str = "registry.yaml", models_dir: Optional[str] = None) -> Registry:
    """Validate a parsed registry mapping. Raises ValueError listing every problem at once."""
    models_dir = models_dir or os.path.dirname(os.path.abspath(path))
    errors: List[str] = []
    if not isinstance(data, dict) or not isinstance(data.get("models"), dict):
        raise ValueError(f"{path}: top level must have a 'models' mapping")
    if not data["models"]:
        errors.append("models: no models registered")
    specs: Dict[str, ModelSpec] = {}
    for name, raw in data["models"].items():
        spec = _check_entry(str(name), raw, models_dir, errors)
        if spec is not None:
            specs[str(name)] = spec
    if errors:
        raise ValueError(f"{path} has {len(errors)} problem(s):\n  " + "\n  ".join(errors))
    return Registry(path=os.path.abspath(path), models_dir=models_dir, models=specs)


def load_registry(path: str) -> Registry:
    """Read and validate a registry file. Missing file -> FileNotFoundError with the fix."""
    if not path or not os.path.isfile(path):
        raise FileNotFoundError(
            f"model registry not found: {path!r} (copy vehicle_data/models/registry.example.yaml to "
            f"vehicle_data/models/registry.yaml and list your models)"
        )
    with open(path, "r", encoding="utf-8") as fh:
        data = yaml.safe_load(fh)
    return parse_registry(data, path=path)
