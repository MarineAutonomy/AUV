#!/usr/bin/env python3
"""Load one autonomy/missions/<name>.yaml and print the agent start request."""
from __future__ import annotations

import json
import math
import re
import sys
from pathlib import Path
from typing import Any, Dict, List, Tuple

MISSIONS: Dict[str, Dict[str, str]] = {
    "point_tracking_ilos": {
        "start": "/missions3d/point-tracking/start",
        "stop": "/missions3d/point-tracking/stop",
        "status": "/missions3d/point-tracking/status",
        "kind": "waypoints",
    },
    "point_tracking_los": {
        "start": "/missions3d/point-tracking-los/start",
        "stop": "/missions3d/point-tracking-los/stop",
        "status": "/missions3d/point-tracking-los/status",
        "kind": "waypoints",
    },
    "depth_control": {
        "start": "/missions3d/depth-control/start",
        "stop": "/missions3d/depth-control/stop",
        "status": "/missions3d/depth-control/status",
        "kind": "depth",
    },
    "station_keeping": {
        "start": "/missions3d/station-keeping/start",
        "stop": "/missions3d/station-keeping/stop",
        "status": "/missions3d/station-keeping/status",
        "kind": "station",
    },
    "dwell": {
        "start": "/missions3d/dwell/start",
        "stop": "/missions3d/dwell/stop",
        "status": "/missions3d/dwell/status",
        "kind": "dwell",
    },
    "circle": {
        "start": "/missions3d/circle/start",
        "stop": "/missions3d/circle/stop",
        "status": "/missions3d/circle/status",
        "kind": "circle",
    },
}

SPEED_MIN = 0.02
SPEED_MAX = 0.60


def die(msg: str) -> None:
    print(msg, file=sys.stderr)
    raise SystemExit(1)


def parse_file(path: Path) -> Dict[str, str]:
    values: Dict[str, str] = {}
    for lineno, raw in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        if ":" not in line:
            die(f"{path.name}:{lineno}: expected key: value")
        key, val = line.split(":", 1)
        key = key.strip()
        val = val.strip()
        if not key or not val:
            die(f"{path.name}:{lineno}: empty key or value")
        if key in values:
            die(f"{path.name}:{lineno}: duplicate key {key}")
        values[key] = val
    return values


def as_float(values: Dict[str, str], key: str, path: Path) -> float:
    if key not in values:
        die(f"{path.name}: missing {key}")
    try:
        num = float(values[key])
    except ValueError:
        die(f"{path.name}: {key} must be a number")
    if not math.isfinite(num):
        die(f"{path.name}: {key} must be finite")
    return num


def as_int(values: Dict[str, str], key: str, path: Path) -> int:
    num = as_float(values, key, path)
    if num != int(num):
        die(f"{path.name}: {key} must be an integer")
    return int(num)


def speed(values: Dict[str, str], key: str, path: Path) -> float:
    num = as_float(values, key, path)
    if not (SPEED_MIN <= num <= SPEED_MAX):
        die(f"{path.name}: {key} must be between {SPEED_MIN:.2f} and {SPEED_MAX:.2f} m/s")
    return num


def waypoints(values: Dict[str, str], path: Path) -> List[Dict[str, float]]:
    found: List[Tuple[int, str]] = []
    for key, val in values.items():
        m = re.fullmatch(r"waypoint_(\d+)", key)
        if m:
            found.append((int(m.group(1)), val))
    if len(found) < 2:
        die(f"{path.name}: need at least 2 waypoints")
    found.sort()
    if [n for n, _ in found] != list(range(1, len(found) + 1)):
        die(f"{path.name}: waypoints must be numbered waypoint_1, waypoint_2, ...")
    points: List[Dict[str, float]] = []
    widths = set()
    for n, raw in found:
        parts = [p.strip() for p in raw.split(",")]
        if len(parts) not in (3, 4, 6):
            die(f"{path.name}: waypoint_{n} must be x, y, z or x, y, z, yaw or x, y, z, roll, pitch, yaw")
        try:
            nums = [float(p) for p in parts]
        except ValueError:
            die(f"{path.name}: waypoint_{n} values must be numbers")
        if not all(math.isfinite(v) for v in nums):
            die(f"{path.name}: waypoint_{n} values must be finite")
        widths.add(len(nums))
        point = {"x": nums[0], "y": nums[1], "z": nums[2]}
        if len(nums) == 4:
            point["yaw"] = nums[3]
        if len(nums) == 6:
            point["roll"] = nums[3]
            point["pitch"] = nums[4]
            point["yaw"] = nums[5]
        points.append(point)
    if len(widths) != 1:
        die(f"{path.name}: every waypoint must use the same fields")
    return points


def body_for(name: str, values: Dict[str, str], path: Path) -> Dict[str, Any]:
    kind = MISSIONS[name]["kind"]
    if kind == "waypoints":
        return {
            "points": waypoints(values, path),
            "u_cruise": speed(values, "u_cruise", path),
            "glide_heave_speed": speed(values, "glide_heave_speed", path),
        }
    if kind == "depth":
        depth = as_float(values, "depth", path)
        if depth < 0.0:
            die(f"{path.name}: depth must be >= 0")
        return {"depth": depth, "dive_speed": speed(values, "dive_speed", path)}
    if kind == "station":
        return {
            "x": as_float(values, "x", path),
            "y": as_float(values, "y", path),
            "z": as_float(values, "z", path),
            "roll": as_float(values, "roll", path),
            "pitch": as_float(values, "pitch", path),
            "yaw": as_float(values, "yaw", path),
            "approach_speed": speed(values, "approach_speed", path),
        }
    if kind == "dwell":
        cycles = as_int(values, "cycles", path)
        if cycles < 1:
            die(f"{path.name}: cycles must be >= 1")
        initial_hold = as_float(values, "initial_hold_s", path)
        cycle_hold = as_float(values, "cycle_hold_s", path)
        roll_hold = as_float(values, "roll_hold_s", path)
        if min(initial_hold, cycle_hold, roll_hold) < 0.0:
            die(f"{path.name}: hold times must be >= 0")
        return {
            "x": as_float(values, "x", path),
            "y": as_float(values, "y", path),
            "z": as_float(values, "z", path),
            "pitch": as_float(values, "pitch", path),
            "yaw": as_float(values, "yaw", path),
            "approach_speed": speed(values, "approach_speed", path),
            "initial_hold_s": initial_hold,
            "cycles": cycles,
            "cycle_hold_s": cycle_hold,
            "roll_hold_s": roll_hold,
        }
    if kind == "circle":
        radius = as_float(values, "radius", path)
        depth = as_float(values, "depth", path)
        laps = as_float(values, "laps", path)
        direction = values.get("direction", "").strip().lower()
        if radius < 0.3:
            die(f"{path.name}: radius must be >= 0.3 m")
        if depth < 0.0:
            die(f"{path.name}: depth must be >= 0")
        if laps < 0.0:
            die(f"{path.name}: laps must be >= 0")
        if direction not in ("cw", "ccw"):
            die(f"{path.name}: direction must be cw or ccw")
        return {
            "center_x": as_float(values, "center_x", path),
            "center_y": as_float(values, "center_y", path),
            "radius": radius,
            "depth": depth,
            "direction": direction,
            "laps": laps,
            "u_cruise": speed(values, "u_cruise", path),
        }
    die(f"unknown mission kind for {name}")
    raise AssertionError


def sh_quote(s: str) -> str:
    return "'" + s.replace("'", "'\"'\"'") + "'"


def main() -> int:
    if len(sys.argv) != 2:
        die("usage: _mission_file.py autonomy/missions/<name>.yaml")
    path = Path(sys.argv[1])
    name = path.stem
    if name not in MISSIONS:
        known = ", ".join(sorted(MISSIONS))
        die(f"unknown mission file {path.name}. Known missions: {known}")
    if not path.is_file():
        die(f"mission file missing: {path}")
    values = parse_file(path)
    body = body_for(name, values, path)
    meta = MISSIONS[name]
    exports = {
        "MISSION_NAME": name,
        "MISSION_START_PATH": meta["start"],
        "MISSION_STOP_PATH": meta["stop"],
        "MISSION_STATUS_PATH": meta["status"],
        "MISSION_BODY": json.dumps(body, separators=(",", ":")),
    }
    for key, val in exports.items():
        print(f"{key}={sh_quote(val)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
