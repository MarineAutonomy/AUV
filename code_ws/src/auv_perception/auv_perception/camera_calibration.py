"""Per-resolution camera intrinsics.

Intrinsics belong to the physical camera *and* the image size it runs at, so they are stored
one file per resolution: `vehicle_data/calibration/<camera>/<W>x<H>.yaml` at the repo root, holding only
`fx`, `fy`, `cx`, `cy` (the size comes from the file name). The GUI Sensors tab saves them for
the image width/height set on that camera; `world_tracker_node` loads the whole folder at
start-up and, for every detection, uses the entry for the live image size.

Files are flat `key: value` text (no PyYAML needed). The vehicle agent writes them with the
same keys and ranges, so keep both in step.
"""
from __future__ import annotations

import math
import os
import re
from typing import Dict, Optional, Tuple

from .vision import CameraIntrinsics

# key -> (lo, hi), all floats in pixels.
KEY_RULES: Dict[str, Tuple[float, float]] = {
    "fx": (1.0, 20000.0),
    "fy": (1.0, 20000.0),
    "cx": (0.0, 8192.0),
    "cy": (0.0, 8192.0),
}
SIZE_RANGE = (16, 8192)
_FILE_RE = re.compile(r"^(\d+)x(\d+)\.yaml$")


def size_from_filename(name: str) -> Optional[Tuple[int, int]]:
    m = _FILE_RE.match(name)
    if not m:
        return None
    w, h = int(m.group(1)), int(m.group(2))
    if not (SIZE_RANGE[0] <= w <= SIZE_RANGE[1] and SIZE_RANGE[0] <= h <= SIZE_RANGE[1]):
        return None
    return w, h


def parse_intrinsics_text(text: str, width: int, height: int, source: str = "<text>") -> CameraIntrinsics:
    values: Dict[str, float] = {}
    for lineno, raw in enumerate(text.splitlines(), start=1):
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        if ":" not in line:
            raise ValueError(f"{source}:{lineno}: expected 'key: value', got {raw!r}")
        key, value = (x.strip() for x in line.split(":", 1))
        if key not in KEY_RULES:
            raise ValueError(f"{source}:{lineno}: unknown key '{key}'")
        if key in values:
            raise ValueError(f"{source}:{lineno}: duplicate key '{key}'")
        try:
            v = float(value)
        except ValueError:
            raise ValueError(f"{source}:{lineno}: '{key}' must be a number, got {value!r}")
        lo, hi = KEY_RULES[key]
        if not math.isfinite(v) or not lo <= v <= hi:
            raise ValueError(f"{source}:{lineno}: '{key}' must be between {lo:g} and {hi:g}")
        values[key] = v
    missing = [k for k in KEY_RULES if k not in values]
    if missing:
        raise ValueError(f"{source}: missing keys: {', '.join(missing)}")
    if values["cx"] > width or values["cy"] > height:
        raise ValueError(f"{source}: principal point cx/cy lies outside the {width}x{height} image")
    return CameraIntrinsics(
        calib_width=width,
        calib_height=height,
        fx=values["fx"],
        fy=values["fy"],
        cx=values["cx"],
        cy=values["cy"],
    )


class CameraIntrinsicsSet:
    """All calibrated resolutions of one camera. `scaled_to(w, h)` returns (fx, fy, cx, cy):
    the saved entry for exactly that size, or, if there is none, the closest-width entry with
    the same aspect ratio rescaled (then any closest entry as a last resort; see `has_exact`)."""

    def __init__(self, entries: Dict[Tuple[int, int], CameraIntrinsics]) -> None:
        if not entries:
            raise ValueError("no camera intrinsics given")
        self.entries = dict(entries)

    def sizes(self):
        return sorted(self.entries)

    def has_exact(self, width: int, height: int) -> bool:
        return (int(width), int(height)) in self.entries

    def nearest(self, width: int, height: int) -> CameraIntrinsics:
        w, h = int(width), int(height)
        aspect = w / max(1, h)
        same = [k for k in self.entries if abs(k[0] / max(1, k[1]) - aspect) < 0.01]
        pool = same or list(self.entries)
        best = min(pool, key=lambda k: (abs(k[0] - w), abs(k[1] - h)))
        return self.entries[best]

    def scaled_to(self, width: int, height: int) -> Tuple[float, float, float, float]:
        exact = self.entries.get((int(width), int(height)))
        if exact is not None:
            return exact.fx, exact.fy, exact.cx, exact.cy
        return self.nearest(width, height).scaled_to(width, height)


def load_intrinsics_dir(path: str) -> CameraIntrinsicsSet:
    if not os.path.isdir(path):
        raise RuntimeError(
            f"camera calibration folder not found: {path} "
            "(set intrinsics in the Sensors tab for this camera, or check camera_calibration_dir)"
        )
    entries: Dict[Tuple[int, int], CameraIntrinsics] = {}
    for name in sorted(os.listdir(path)):
        if not name.endswith(".yaml"):
            continue
        size = size_from_filename(name)
        if size is None:
            raise ValueError(f"{os.path.join(path, name)}: file name must be <width>x<height>.yaml")
        full = os.path.join(path, name)
        with open(full, "r", encoding="utf-8") as fh:
            entries[size] = parse_intrinsics_text(fh.read(), size[0], size[1], source=full)
    if not entries:
        raise RuntimeError(f"no <width>x<height>.yaml intrinsics files in {path}")
    return CameraIntrinsicsSet(entries)
