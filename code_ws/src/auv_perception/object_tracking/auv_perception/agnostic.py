"""Class-agnostic camera proposals (unknown objects).

Produces Detection2D with class_id=0 so the world tracker can associate camera
confirmations to Ping360/FrontScan contacts without a YOLO model.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np

from .vision import Detection2D, _clean_mask, _find_blobs, opencv_module


@dataclass(frozen=True)
class AgnosticConfig:
    """Tuned for pool/open water: prefer mid-frame blobs that stand out from water."""

    downsample: int = 2
    morph_close_px: int = 3
    morph_open_px: int = 1
    min_area_px: int = 220  # full-res bbox area
    max_detections: int = 8
    border_frac: float = 0.06
    contrast_thresh: float = 22.0
    min_fill_frac: float = 0.012
    max_fill_frac: float = 0.35


def _to_gray_u8(rgb: np.ndarray) -> np.ndarray:
    r = rgb[:, :, 0].astype(np.float32)
    g = rgb[:, :, 1].astype(np.float32)
    b = rgb[:, :, 2].astype(np.float32)
    y = 0.299 * r + 0.587 * g + 0.114 * b
    return np.clip(y, 0, 255).astype(np.uint8)


def _box_blur(gray: np.ndarray, k: int) -> np.ndarray:
    k = max(3, int(k) | 1)
    cv2 = opencv_module()
    if cv2 is not None:
        return cv2.blur(gray, (k, k))
    pad = k // 2
    g = gray.astype(np.float32)
    g = np.pad(g, ((pad, pad), (pad, pad)), mode="edge")
    c = np.cumsum(np.cumsum(g, axis=0), axis=1)
    h, w = gray.shape
    out = np.empty((h, w), dtype=np.float32)
    for i in range(h):
        i0, i1 = i, i + k
        row = c[i1] - c[i0]
        for j in range(w):
            out[i, j] = (row[j + k] - row[j]) / (k * k)
    return np.clip(out, 0, 255).astype(np.uint8)


def _contrast_mask(gray: np.ndarray, cfg: AgnosticConfig) -> np.ndarray:
    h, w = gray.shape
    k = max(15, (min(h, w) // 8) | 1)
    blur = _box_blur(gray, k)
    diff = np.abs(gray.astype(np.int16) - blur.astype(np.int16))
    mask = (diff >= cfg.contrast_thresh).astype(np.uint8) * 255
    bf = cfg.border_frac
    y0, y1 = int(h * bf), int(h * (1.0 - bf))
    x0, x1 = int(w * bf), int(w * (1.0 - bf))
    bordered = np.zeros_like(mask)
    bordered[y0:y1, x0:x1] = mask[y0:y1, x0:x1]
    return bordered


def detect_agnostic_targets_rgb8(
    rgb_bytes: bytes,
    width: int,
    height: int,
    *,
    stamp: float = 0.0,
    cfg: Optional[AgnosticConfig] = None,
    backend: str = "auto",
) -> List[Detection2D]:
    """Find class-agnostic blobs; all detections use class_id=0."""
    c = cfg or AgnosticConfig()
    if width <= 0 or height <= 0 or len(rgb_bytes) < width * height * 3:
        return []
    if backend not in ("auto", "opencv", "numpy"):
        raise ValueError(f"unknown backend {backend!r}")
    cv2 = opencv_module() if backend != "numpy" else None
    use_cv2 = cv2 is not None

    rgb = np.frombuffer(rgb_bytes, dtype=np.uint8, count=width * height * 3).reshape(
        (height, width, 3)
    )
    ds = max(1, int(c.downsample))
    sub = rgb[::ds, ::ds]
    gray = _to_gray_u8(sub)
    mask = _contrast_mask(gray, c)
    mask = _clean_mask(mask, c.morph_open_px, c.morph_close_px, use_cv2)
    # NumPy labeler needs a boolean mask; OpenCV connectedComponents wants 0/255 uint8.
    mask_bool = np.asarray(mask) > 0
    mask_for_blobs = (
        (mask_bool.astype(np.uint8) * 255) if use_cv2 else mask_bool
    )

    keep_sub = max(8, int(c.min_area_px / (ds * ds)))
    blobs = _find_blobs(
        mask_for_blobs,
        ds=ds,
        keep_sub=keep_sub,
        max_blobs=c.max_detections * 2,
        split_frames=False,
        use_cv2=use_cv2,
    )

    sh, sw = gray.shape
    frame_a = float(max(1, sh * sw))
    scored: List[Tuple[float, Detection2D]] = []
    for b in blobs:
        w_px = max(1.0, b.width)
        h_px = max(1.0, b.height)
        area_full = w_px * h_px
        fill = float(b.area_sub) / frame_a
        if area_full < c.min_area_px:
            continue
        if fill < c.min_fill_frac or fill > c.max_fill_frac:
            continue
        aspect = max(w_px, h_px) / max(1.0, min(w_px, h_px))
        if aspect > 8.0:
            continue
        conf = float(
            np.clip(
                0.35 + 0.4 * min(1.0, fill / 0.08) + 0.15 * min(1.0, 4.0 / aspect),
                0.2,
                0.85,
            )
        )
        scored.append(
            (
                conf * area_full,
                Detection2D(
                    stamp=stamp,
                    class_id=0,
                    u_center_px=float(b.u_c),
                    v_center_px=float(b.v_c),
                    width_px=float(w_px),
                    height_px=float(h_px),
                    confidence=conf,
                    image_width=width,
                    image_height=height,
                ),
            )
        )
    scored.sort(key=lambda x: x[0], reverse=True)
    return [d for _, d in scored[: c.max_detections]]
