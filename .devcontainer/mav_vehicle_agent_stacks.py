"""Nav / control / missions / rosbag helpers for mav_vehicle_agent (local HTTP, no SSH)."""
from __future__ import annotations

import json
import math
import os
import re
import shutil
import signal
import subprocess
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

AUV_DIR = os.environ.get("MAV_AUV_DIR", "/workspaces/mavlab")

NUM_RE = re.compile(
    r"^\s*([a-z_]+):\s*([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)\s*(?:#.*)?$"
)
BOOL_RE = re.compile(r"^\s*([a-z_]+):\s*(true|false)\s*(?:#.*)?$", re.IGNORECASE)
ARR_RE = re.compile(r"^\s*([a-z_]+):\s*\[(.*)\]\s*$")
SENSOR_RE = re.compile(r"^\s*-\s*sensor_type:\s*([A-Z0-9_]+)\s*$")
NOISE_RE = re.compile(
    r"pgrep|\bgrep\b|bash -lc|bash -ic|docker exec|mav_sensor_agent|mav_vehicle_agent"
)

CONTROL_2D_KEYS = [
    "kp_u",
    "ki_u",
    "kd_u",
    "kp_v",
    "ki_v",
    "kd_v",
    "kp_yaw",
    "ki_yaw",
    "kd_yaw",
    "kp_xy",
    "kd_xy",
    "max_xy_speed",
    "max_surge_speed",
    "max_sway_speed",
]
# auv_3d_pid_control (wet 3D path).
CONTROL_3D_KEYS = [
    "kp_xy",
    "kd_xy",
    "kp_z",
    "kd_z",
    "ki_z",
    "heave_bias",
    "z_integral_limit",
    "kp_yaw",
    "kd_yaw",
    "kp_roll",
    "kd_roll",
    "ki_roll",
    "kp_pitch",
    "kd_pitch",
    "ki_pitch",
    "lim_surge",
    "lim_sway",
    "lim_heave",
    "lim_roll",
    "lim_pitch",
    "lim_yaw",
    "max_xy_speed",
    "heave_priority_depth",
    "hydro_max",
    # Speed mode (LOS / ILOS), same keys as 2D
    "kp_u",
    "ki_u",
    "kd_u",
    "kp_v",
    "ki_v",
    "kd_v",
    "max_surge_speed",
    "max_sway_speed",
]

_LOS_SCALARS = [
    "lookahead",
    "acceptance_radius",
    "switch_alongtrack_margin",
    "turn_slow_deg",
    "turn_stop_deg",
    "corner_slow_dist",
]
_ILOS_SCALARS = _LOS_SCALARS + ["ilos_ki", "ilos_int_limit"]
_DEPTH_GATE_SCALARS = ["depth_gate", "depth_lost_gate"]
_PT_SPEED_SCALARS_2D = ["u_cruise", "u_min"]
_PT_SPEED_SCALARS_3D = ["u_cruise", "u_min", "glide_heave_speed"]

MISSION_META: Dict[str, Dict[str, Any]] = {
    "2d_ilos": {
        "pattern": "point_tracking_mission_2d_ilos",
        "pkg": "auv_2d_missions",
        "exe": "point_tracking_mission_2d_ilos",
        "yaml": "code_ws/src/auv_2d_missions/config/point_tracking/point_tracking_ilos.yaml",
        "scalars": _PT_SPEED_SCALARS_2D + _ILOS_SCALARS,
        "waypoints": ["waypoints_x", "waypoints_y"],
        "dims": 2,
        "start": "waypoints",
    },
    "2d_los": {
        "pattern": "point_tracking_mission_2d_los",
        "pkg": "auv_2d_missions",
        "exe": "point_tracking_mission_2d_los",
        "yaml": "code_ws/src/auv_2d_missions/config/point_tracking/point_tracking_los.yaml",
        "scalars": _PT_SPEED_SCALARS_2D + _LOS_SCALARS,
        "waypoints": ["waypoints_x", "waypoints_y"],
        "dims": 2,
        "start": "waypoints",
    },
    "2d_station": {
        "pattern": "station_keeping_mission_2d",
        "pkg": "auv_2d_missions",
        "exe": "station_keeping_mission_2d",
        "yaml": "code_ws/src/auv_2d_missions/config/station_keeping/station_keeping_2d.yaml",
        "scalars": [
            "target_x",
            "target_y",
            "target_yaw_deg",
            "approach_speed",
            "pos_tolerance",
            "yaw_tolerance_deg",
        ],
        "waypoints": [],
        "dims": 2,
        "start": "station",
    },
    "3d_ilos": {
        "pattern": "point_tracking_mission_3d_ilos",
        "pkg": "auv_3d_missions",
        "exe": "point_tracking_mission_3d_ilos",
        "yaml": "code_ws/src/auv_3d_missions/config/point_tracking/point_tracking_ilos_3d.yaml",
        "scalars": _PT_SPEED_SCALARS_3D + _ILOS_SCALARS + _DEPTH_GATE_SCALARS,
        "waypoints": ["waypoints_x", "waypoints_y", "waypoints_z"],
        "dims": 3,
        "start": "waypoints",
    },
    "3d_los": {
        "pattern": "point_tracking_mission_3d_los",
        "pkg": "auv_3d_missions",
        "exe": "point_tracking_mission_3d_los",
        "yaml": "code_ws/src/auv_3d_missions/config/point_tracking/point_tracking_los_3d.yaml",
        "scalars": _PT_SPEED_SCALARS_3D + _LOS_SCALARS + _DEPTH_GATE_SCALARS,
        "waypoints": ["waypoints_x", "waypoints_y", "waypoints_z"],
        "dims": 3,
        "start": "waypoints",
    },
    "3d_depth": {
        "pattern": "depth_control_mission_3d",
        "pkg": "auv_3d_missions",
        "exe": "depth_control_mission_3d",
        "yaml": "code_ws/src/auv_3d_missions/config/depth_control/depth_control_3d.yaml",
        "scalars": [
            "target_depth",
            "dive_speed",
            "depth_tolerance",
        ],
        "waypoints": [],
        "dims": 3,
        "start": "depth",
    },
    "3d_station": {
        "pattern": "station_keeping_mission_3d",
        "pkg": "auv_3d_missions",
        "exe": "station_keeping_mission_3d",
        "yaml": "code_ws/src/auv_3d_missions/config/station_keeping/station_keeping_3d.yaml",
        "scalars": [
            "target_x",
            "target_y",
            "target_z",
            "target_roll_deg",
            "target_pitch_deg",
            "target_yaw_deg",
            "approach_speed",
            "depth_gate",
            "depth_lost_gate",
            "pos_tolerance",
            "yaw_tolerance_deg",
        ],
        "waypoints": [],
        "dims": 3,
        "start": "station",
    },
    "3d_dwell": {
        "pattern": "dwell_mission_3d",
        "pkg": "auv_3d_missions",
        "exe": "dwell_mission_3d",
        "yaml": "code_ws/src/auv_3d_missions/config/dwell/dwell_3d.yaml",
        "scalars": [
            "target_x",
            "target_y",
            "target_z",
            "target_pitch_deg",
            "target_yaw_deg",
            "approach_speed",
            "initial_hold_s",
            "cycles",
            "cycle_hold_s",
            "roll_hold_s",
            "depth_gate",
            "depth_lost_gate",
        ],
        "waypoints": [],
        "dims": 3,
        "start": "dwell",
    },
}

MISSION_META["3d_circle"] = {
    "pattern": "auv_3d_missions.circle.circle",
    "pkg": "auv_3d_missions",
    "exe": "circle_mission_3d",
    # Launched from the source tree (`python3 -m`) so a git pull is enough: no colcon build
    # is needed to get the new `ros2 run` entry point.
    "module": "auv_3d_missions.circle.circle",
    "src": "code_ws/src/auv_3d_missions",
    "yaml": "code_ws/src/auv_3d_missions/config/circle/circle_3d.yaml",
    "scalars": [
        "center_x",
        "center_y",
        "radius",
        "depth",
        "direction",
        "laps",
        "u_cruise",
        "u_min",
        "max_yaw_rate_dps",
        "lookahead",
        "ilos_ki",
        "ilos_int_limit",
        "turn_slow_deg",
        "turn_stop_deg",
        "capture_tolerance",
        "acceptance_radius",
        "depth_gate",
        "depth_lost_gate",
    ],
    "waypoints": [],
    "dims": 3,
    "start": "circle",
}

_bag_active_run: Optional[str] = None
_rosbag_active_name: Optional[str] = None
_rosbag_active_pids: List[int] = []


def _path(*parts: str) -> str:
    return os.path.join(AUV_DIR, *parts)


def process_running(pattern: str) -> bool:
    # Alternation and regex dots need grep -E; plain pgrep -f treats | / .* oddly.
    if "|" in pattern or ".*" in pattern:
        try:
            out = subprocess.check_output(
                [
                    "bash",
                    "-lc",
                    f"pgrep -u mavlab -af . 2>/dev/null | grep -E {pattern!r} "
                    f"| grep -vE 'pgrep|grep|bash -lc|bash -ic|docker exec|"
                    f"mav_sensor_agent|mav_vehicle_agent' || true",
                ],
                text=True,
                stderr=subprocess.DEVNULL,
            )
            return bool(out.strip())
        except Exception:
            return False
    try:
        out = subprocess.check_output(
            ["bash", "-lc", f"pgrep -u mavlab -af {pattern!r} || true"],
            text=True,
            stderr=subprocess.DEVNULL,
        )
    except Exception:
        return False
    return any(ln.strip() and not NOISE_RE.search(ln) for ln in out.splitlines())


def stop_pattern(pattern: str) -> None:
    subprocess.run(
        ["bash", "-lc", f"pkill -u mavlab -9 -f {pattern!r} >/dev/null 2>&1 || true"],
        check=False,
    )


def start_detached(cmd: str) -> None:
    subprocess.Popen(
        cmd,
        shell=True,
        executable="/bin/bash",
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
        env=os.environ.copy(),
    )


def wait_running(pattern: str, attempts: int = 8, interval_s: float = 0.4) -> bool:
    for _ in range(attempts):
        if process_running(pattern):
            return True
        time.sleep(interval_s)
    return False


def read_scalar_yaml(path: str, keys: Sequence[str]) -> Dict[str, float]:
    keyset = set(keys)
    vals: Dict[str, float] = {}
    with open(path, "r", encoding="utf-8") as f:
        for line in f:
            m = NUM_RE.match(line.rstrip("\n"))
            if m and m.group(1) in keyset:
                vals[m.group(1)] = float(m.group(2))
    return vals


def write_scalar_yaml(path: str, updates: Dict[str, float]) -> None:
    with open(path, "r", encoding="utf-8") as f:
        lines = f.readlines()
    out: List[str] = []
    seen = set()
    for line in lines:
        m = NUM_RE.match(line.rstrip("\n"))
        if m and m.group(1) in updates:
            k = m.group(1)
            indent = line[: len(line) - len(line.lstrip())]
            out.append(f"{indent}{k}: {float(updates[k]):.6f}\n")
            seen.add(k)
        else:
            out.append(line)
    missing = [k for k in updates if k not in seen]
    if missing:
        raise RuntimeError(f"missing keys in {path}: {', '.join(missing)}")
    with open(path, "w", encoding="utf-8") as f:
        f.writelines(out)


def read_mission_yaml(path: str, scalars: Sequence[str], waypoints: Sequence[str]) -> Dict[str, Any]:
    skeys = set(scalars)
    wkeys = set(waypoints)
    vals: Dict[str, Any] = {}
    with open(path, "r", encoding="utf-8") as f:
        for line in f:
            s = line.rstrip("\n")
            m = NUM_RE.match(s)
            if m and m.group(1) in skeys:
                vals[m.group(1)] = float(m.group(2))
                continue
            a = ARR_RE.match(s)
            if a and a.group(1) in wkeys:
                raw = a.group(2).strip()
                vals[a.group(1)] = (
                    [] if raw == "" else [float(x.strip()) for x in raw.split(",") if x.strip()]
                )
    return vals


def control_pattern(is3d: bool) -> str:
    return (
        "controller_pid|pid_control.launch.py"
        if is3d
        else "controller_2d|thruster_allocator_2d|control_2d.launch.py"
    )


def control_yaml(is3d: bool) -> str:
    return _path(
        "code_ws/src",
        "auv_3d_pid_control" if is3d else "auv_2d_control",
        "config",
        "pid_control_default.yaml" if is3d else "control_2d_default.yaml",
    )


def control_status(is3d: bool) -> Dict[str, Any]:
    return {"running": process_running(control_pattern(is3d)), "via": "vehicle-agent"}


def control_start(is3d: bool) -> Dict[str, Any]:
    if process_running(control_pattern(is3d)):
        return {
            "code": 0,
            "skipped": True,
            "stdout": f"control{'3d' if is3d else '2d'}: already running (skipped start)\n",
            "via": "vehicle-agent",
        }
    other = not is3d
    if process_running(control_pattern(other)):
        raise ValueError(
            f"control{'3d' if is3d else '2d'} blocked: "
            f"control{'2d' if is3d else '3d'} is already running (stop it first — both publish /auv/thruster_cmd)"
        )
    pkg = "auv_3d_pid_control" if is3d else "auv_2d_control"
    launch = "pid_control.launch.py" if is3d else "control_2d.launch.py"
    # Launch with source-tree YAML so GUI PID saves apply without colcon install sync.
    params = control_yaml(is3d)
    start_detached(f"ros2 launch {pkg} {launch} params_file:={params}")
    return {"code": 0, "via": "vehicle-agent"}


def control_stop(is3d: bool) -> Dict[str, Any]:
    stop_pattern(control_pattern(is3d))
    return {"ok": True, "code": 0, "stdout": "", "stderr": "", "via": "vehicle-agent"}


def control_pid_get(is3d: bool) -> Dict[str, Any]:
    keys = CONTROL_3D_KEYS if is3d else CONTROL_2D_KEYS
    return read_scalar_yaml(control_yaml(is3d), keys)


def control_pid_set(is3d: bool, body: Dict[str, Any]) -> Dict[str, Any]:
    keys = CONTROL_3D_KEYS if is3d else CONTROL_2D_KEYS
    updates = {k: float(body[k]) for k in keys if k in body and body[k] is not None}
    if not updates:
        raise ValueError("no valid control PID keys provided")
    write_scalar_yaml(control_yaml(is3d), updates)
    return {"code": 0, "saved": True, "via": "vehicle-agent"}


def mission_status(kind: str) -> Dict[str, Any]:
    meta = MISSION_META[kind]
    return {"running": process_running(meta["pattern"]), "via": "vehicle-agent"}


def mission_params_get(kind: str) -> Dict[str, Any]:
    meta = MISSION_META[kind]
    return read_mission_yaml(_path(meta["yaml"]), meta["scalars"], meta["waypoints"])


def mission_params_set(kind: str, body: Dict[str, Any]) -> Dict[str, Any]:
    meta = MISSION_META[kind]
    updates = {k: float(body[k]) for k in meta["scalars"] if k in body and body[k] is not None}
    if not updates:
        raise ValueError(f"no valid {kind} parameter keys provided")
    write_scalar_yaml(_path(meta["yaml"]), updates)
    return {"code": 0, "saved": True, "via": "vehicle-agent"}


def _opt_speed(body: Dict[str, Any], key: str, label: str) -> Optional[float]:
    raw = body.get(key)
    if raw is None:
        return None
    val = float(raw)
    if not math.isfinite(val) or not (0.02 <= val <= 0.60):
        raise ValueError(f"{label} {key} must be between 0.02 and 0.60 m/s")
    return val


def mission_start(kind: str, body: Dict[str, Any]) -> Dict[str, Any]:
    meta = MISSION_META[kind]
    if process_running(meta["pattern"]):
        return {
            "code": 0,
            "skipped": True,
            "stdout": f"{kind}: already running (skipped start)\n",
            "via": "vehicle-agent",
        }
    params = _path(meta["yaml"])
    if meta.get("start") == "depth":
        depth = body.get("depth", body.get("target_depth"))
        if depth is None:
            raise ValueError("depth (target depth in meters) required")
        d = float(depth)
        dive_v = _opt_speed(body, "dive_speed", "depth control")
        cmd = (
            f"ros2 run {meta['pkg']} {meta['exe']} --ros-args "
            f"--params-file {params!r} "
            f"-p target_depth:={d:.6f}"
        )
        if dive_v is not None:
            cmd += f" -p dive_speed:={dive_v:.6f}"
        start_detached(cmd)
        return {"code": 0, "via": "vehicle-agent"}

    if meta.get("start") == "station":
        try:
            x = float(body.get("x", body.get("target_x")))
            y = float(body.get("y", body.get("target_y")))
            yaw = float(body.get("yaw", body.get("target_yaw_deg", 0.0)))
        except (TypeError, ValueError) as e:
            raise ValueError("station keeping requires numeric x, y, yaw") from e
        app_v = _opt_speed(body, "approach_speed", "station keeping")
        if int(meta.get("dims", 3)) == 2:
            cmd = (
                f"ros2 run {meta['pkg']} {meta['exe']} --ros-args "
                f"--params-file {params!r} "
                f"-p target_x:={x:.6f} -p target_y:={y:.6f} "
                f"-p target_yaw_deg:={yaw:.6f}"
            )
        else:
            try:
                z = float(body.get("z", body.get("target_z")))
                roll = float(body.get("roll", body.get("target_roll_deg", 0.0)))
                pitch = float(body.get("pitch", body.get("target_pitch_deg", 0.0)))
            except (TypeError, ValueError) as e:
                raise ValueError("3D station keeping requires numeric x, y, z, roll, pitch, yaw") from e
            cmd = (
                f"ros2 run {meta['pkg']} {meta['exe']} --ros-args "
                f"--params-file {params!r} "
                f"-p target_x:={x:.6f} -p target_y:={y:.6f} -p target_z:={z:.6f} "
                f"-p target_roll_deg:={roll:.6f} -p target_pitch_deg:={pitch:.6f} "
                f"-p target_yaw_deg:={yaw:.6f}"
            )
        if app_v is not None:
            cmd += f" -p approach_speed:={app_v:.6f}"
        start_detached(cmd)
        return {"code": 0, "via": "vehicle-agent"}

    if meta.get("start") == "dwell":
        try:
            x = float(body.get("x", body.get("target_x")))
            y = float(body.get("y", body.get("target_y")))
            z = float(body.get("z", body.get("target_z")))
            pitch = float(body.get("pitch", body.get("target_pitch_deg", 0.0)))
            yaw = float(body.get("yaw", body.get("target_yaw_deg", 0.0)))
            initial_hold_s = float(body.get("initial_hold_s", 10.0))
            cycles = int(body.get("cycles", 1))
            cycle_hold_s = float(body.get("cycle_hold_s", 10.0))
            roll_hold_s = float(body.get("roll_hold_s", 4.0))
        except (TypeError, ValueError) as e:
            raise ValueError(
                "dwell requires numeric x, y, z, pitch, yaw, initial_hold_s, cycles, cycle_hold_s, roll_hold_s"
            ) from e
        if cycles < 1:
            raise ValueError("dwell cycles must be >= 1")
        app_v = _opt_speed(body, "approach_speed", "dwell")
        cmd = (
            f"ros2 run {meta['pkg']} {meta['exe']} --ros-args "
            f"--params-file {params!r} "
            f"-p target_x:={x:.6f} -p target_y:={y:.6f} -p target_z:={z:.6f} "
            f"-p target_pitch_deg:={pitch:.6f} -p target_yaw_deg:={yaw:.6f} "
            f"-p initial_hold_s:={initial_hold_s:.6f} -p cycles:={cycles} "
            f"-p cycle_hold_s:={cycle_hold_s:.6f} -p roll_hold_s:={roll_hold_s:.6f}"
        )
        if app_v is not None:
            cmd += f" -p approach_speed:={app_v:.6f}"
        start_detached(cmd)
        return {"code": 0, "via": "vehicle-agent"}

    if meta.get("start") == "circle":
        def _num(*keys: str, default: Optional[float] = None) -> float:
            for k in keys:
                if body.get(k) is not None:
                    return float(body[k])
            if default is None:
                raise ValueError(f"circle requires numeric {keys[0]}")
            return default

        try:
            cx = _num("center_x", "x", default=0.0)
            cy = _num("center_y", "y", default=0.0)
            radius = _num("radius")
            depth = _num("depth", "z", "target_depth")
            laps = _num("laps", default=1.0)
            raw_dir = body.get("direction", "cw")
            if isinstance(raw_dir, str) and not raw_dir.strip().lstrip("+-").replace(".", "", 1).isdigit():
                dname = raw_dir.strip().lower()
                if dname in ("cw", "clockwise"):
                    direction = 1.0
                elif dname in ("ccw", "counterclockwise", "counter-clockwise", "anticlockwise"):
                    direction = -1.0
                else:
                    raise ValueError("circle direction must be cw or ccw")
            else:
                direction = 1.0 if float(raw_dir) >= 0.0 else -1.0
            cruise_v = _opt_speed(body, "u_cruise", "circle")
        except (TypeError, ValueError) as e:
            raise ValueError(f"circle: {e}") from e
        if not all(map(math.isfinite, (cx, cy, radius, depth, laps))):
            raise ValueError("circle values must be finite numbers")
        if radius < 0.3:
            raise ValueError("circle radius must be >= 0.3 m")
        if depth < 0.0:
            raise ValueError("circle depth must be >= 0 (m, positive down)")
        if laps < 0.0:
            raise ValueError("circle laps must be >= 0 (0 = until stopped)")
        src = _path(meta["src"])
        cmd = (
            f"PYTHONPATH={src!r}:$PYTHONPATH python3 -m {meta['module']} --ros-args "
            f"--params-file {params!r} "
            f"-p center_x:={cx:.6f} -p center_y:={cy:.6f} -p radius:={radius:.6f} "
            f"-p depth:={depth:.6f} -p direction:={direction:.1f} -p laps:={laps:.6f}"
        )
        if cruise_v is not None:
            cmd += f" -p u_cruise:={cruise_v:.6f}"
        start_detached(cmd)
        return {"code": 0, "via": "vehicle-agent"}

    points = body.get("points") if isinstance(body, dict) else body
    if not isinstance(points, list):
        points = []
    if len(points) < 2:
        raise ValueError("need at least 2 points")
    cruise_v = _opt_speed(body, "u_cruise", "point tracking") if isinstance(body, dict) else None
    glide_v = (
        _opt_speed(body, "glide_heave_speed", "point tracking")
        if isinstance(body, dict) and meta["dims"] == 3
        else None
    )
    xs = ", ".join(f"{float(p['x']):.3f}" for p in points)
    ys = ", ".join(f"{float(p['y']):.3f}" for p in points)
    cmd = (
        f"ros2 run {meta['pkg']} {meta['exe']} --ros-args "
        f"--params-file {params!r} "
        f'-p waypoints_x:="[{xs}]" -p waypoints_y:="[{ys}]"'
    )
    if meta["dims"] == 3:
        zs = ", ".join(f"{float(p['z']):.3f}" for p in points)
        cmd += f' -p waypoints_z:="[{zs}]"'
        # Optional per-waypoint attitude (deg): roll/pitch held on the leg toward each waypoint,
        # last waypoint's yaw held at the end. Sent only when every point provides the value.
        for key, param in (
            ("roll", "waypoints_roll"),
            ("pitch", "waypoints_pitch"),
            ("yaw", "waypoints_yaw"),
        ):
            if all(isinstance(p, dict) and p.get(key) is not None for p in points):
                vals = [float(p[key]) for p in points]
                if not all(map(math.isfinite, vals)):
                    raise ValueError(f"waypoint {key} values must be finite numbers")
                joined = ", ".join(f"{v:.3f}" for v in vals)
                cmd += f' -p {param}:="[{joined}]"'
    if cruise_v is not None:
        cmd += f" -p u_cruise:={cruise_v:.6f}"
    if glide_v is not None:
        cmd += f" -p glide_heave_speed:={glide_v:.6f}"
    start_detached(cmd)
    return {"code": 0, "via": "vehicle-agent"}


def mission_stop(kind: str) -> Dict[str, Any]:
    stop_pattern(MISSION_META[kind]["pattern"])
    return {"ok": True, "code": 0, "stdout": "", "stderr": "", "via": "vehicle-agent"}


def resolve_vessel_yaml() -> Optional[str]:
    """Same file nav start and EKF GUI get/set must use."""
    candidates = [
        _path("code_ws/src/auv_navigation/config/vessel_data.yml"),
        _path("code_ws/src/auv_navigation/config/vessel_data.example.yml"),
        "/workspaces/mavlab/code_ws/src/auv_navigation/config/vessel_data.yml",
        "/workspaces/mavlab/code_ws/src/auv_navigation/config/vessel_data.example.yml",
        "/home/mavlab/AUV/code_ws/src/auv_navigation/config/vessel_data.yml",
        "/home/mavlab/AUV/code_ws/src/auv_navigation/config/vessel_data.example.yml",
    ]
    for p in candidates:
        if os.path.isfile(p):
            return p
    return None


def _nav_cmd(use_sim_time: bool) -> str:
    sim = " -p use_sim_time:=true" if use_sim_time else ""
    vfile = resolve_vessel_yaml()
    if vfile:
        return f"ros2 run auv_navigation navigation_node --ros-args -p vessel_data_file:={vfile}{sim}"
    return f"ros2 run auv_navigation navigation_node --ros-args{sim}"


def nav_status() -> Dict[str, Any]:
    global _bag_active_run
    running = process_running("navigation_node")
    bag_playback = bool(_bag_active_run)
    if _bag_active_run and not process_running("ros2 bag play"):
        _bag_active_run = None
        bag_playback = False
    return {
        "navigationRunning": running,
        "bagPlayback": bag_playback,
        "bagRun": _bag_active_run,
        "statusTimeout": False,
        "via": "vehicle-agent",
    }


def nav_start(mode: str, bag_name: Optional[str] = None) -> Dict[str, Any]:
    global _bag_active_run
    # ENU→NED is done in-process by navigation_node (publishes /imu/data/ned).
    # Do not rely on a separate imu_enu_to_ned process (entry-point often missing
    # on vehicle installs; process probes were false-positive).
    if process_running("navigation_node"):
        try:
            nav_integrity_start()
        except Exception:
            pass
        return {
            "code": 0,
            "skipped": True,
            "mode": mode,
            "stdout": "navigation: already running (skipped start)\n",
            "via": "vehicle-agent",
        }
    if mode == "bag":
        bn = (bag_name or "").strip()
        if not re.fullmatch(r"run\d+", bn or ""):
            raise ValueError("bagName (e.g. run3) required for bag mode")
        bag_path = _path("rosbags", bn)
        start_detached(f"ros2 bag play {bag_path!r} --clock")
        _bag_active_run = bn
        start_detached(_nav_cmd(True))
    else:
        start_detached(_nav_cmd(False))
    if not wait_running("navigation_node"):
        raise RuntimeError(
            "navigation_node did not stay running after start "
            "(check container logs/terminal and vessel config path)."
        )
    # Import or startup crashes can appear for one probe and then exit.
    time.sleep(1.0)
    if not process_running("navigation_node"):
        raise RuntimeError(
            "navigation_node exited immediately after start "
            "(check container logs/terminal and vessel config path)."
        )
    # Integrity watchdog rides with navigation (GUI Start Nav / autonomy).
    try:
        nav_integrity_start()
    except Exception as e:
        # Nav is up; surface integrity failure without undoing nav start.
        return {
            "code": 0,
            "mode": mode,
            "via": "vehicle-agent",
            "navIntegrityWarning": str(e),
        }
    return {"code": 0, "mode": mode, "via": "vehicle-agent"}


def nav_stop() -> Dict[str, Any]:
    global _bag_active_run
    stop_pattern("ros2 bag play")
    stop_pattern("navigation_node")
    # Legacy separate converter (if an older agent left one running).
    stop_pattern("imu_enu_to_ned")
    nav_integrity_stop()
    _bag_active_run = None
    return {"code": 0, "stopped": True, "via": "vehicle-agent"}


# ── Perception (sonar/frontscan + camera proposals; YOLO optional for named classes) ─
# GUI/agent: yolo (needs model; also starts agnostic) | agnostic (no model, class_id=0).
PERCEPTION_API_DETECTORS = ("yolo", "agnostic")
PERCEPTION_PATTERN = "perception.launch.py|auv_perception/lib/auv_perception"
PERCEPTION_NODES = (
    "ping360_processor_node",
    "frontscan_processor_node",
    "agnostic_detector_node",
    "vision_detector_node",
    "yolo_detector_node",
    "world_tracker_node",
)
PERCEPTION_LOG = "/tmp/mav_perception.log"
YOLO_NODE = "/yolo_detector_node"
_MODEL_NAME_RE = re.compile(r"^[a-z][a-z0-9_]{0,31}$")


def perception_status() -> Dict[str, Any]:
    nodes = {n: process_running(f"auv_perception/lib/auv_perception/{n}") for n in PERCEPTION_NODES}
    return {
        "perceptionRunning": process_running(PERCEPTION_PATTERN),
        "nodes": nodes,
        "log": PERCEPTION_LOG,
        "via": "vehicle-agent",
    }


def perception_start(body: Dict[str, Any]) -> Dict[str, Any]:
    detector = str(body.get("cameraDetector") or "yolo").strip().lower()
    model = str(body.get("cameraModel") or "").strip()
    if detector not in PERCEPTION_API_DETECTORS:
        raise ValueError(
            f"cameraDetector must be one of {PERCEPTION_API_DETECTORS} "
            "(HSV/both/none are CLI-only; use ros2 launch for lab)"
        )
    if detector == "yolo":
        if not model:
            raise ValueError("cameraModel is required for yolo (registry name)")
        if not _MODEL_NAME_RE.match(model):
            raise ValueError("cameraModel must be a registry name (lower case letters, digits, '_')")
    else:
        # agnostic: ignore model; unknown-object proposals only
        model = ""
    if process_running(PERCEPTION_PATTERN):
        return {
            "code": 0,
            "skipped": True,
            "stdout": "perception: already running (skipped start; stop it first to change the model)\n",
            "via": "vehicle-agent",
        }
    if detector == "yolo":
        args = f"camera_detector:=yolo camera_model:={model}"
    else:
        args = "camera_detector:=agnostic"
    params_file = perception_params_path()
    if os.path.isfile(params_file):
        # The file the GUI edits, so saved geometry applies even if the package is not symlink-installed.
        args += f" params_file:={params_file}"
    start_detached(f"ros2 launch auv_perception perception.launch.py {args} > {PERCEPTION_LOG} 2>&1")
    if not wait_running(PERCEPTION_PATTERN):
        raise RuntimeError(f"perception did not start (see {PERCEPTION_LOG} in the container)")
    return {"code": 0, "cameraDetector": detector, "cameraModel": model or None, "via": "vehicle-agent"}


def perception_stop() -> Dict[str, Any]:
    stop_pattern(PERCEPTION_PATTERN)
    return {"code": 0, "stopped": True, "via": "vehicle-agent"}


# ── Safety (always-on keep-out; independent of YOLO / object tracking) ───────────────────────
SAFETY_PATTERN = "safety.launch.py|auv_safety/lib/auv_safety"
SAFETY_LOG = "/tmp/mav_safety.log"


def safety_params_path() -> str:
    return _path(
        "code_ws", "src", "auv_perception", "safety", "config", "safety_default.yaml"
    )


def safety_status() -> Dict[str, Any]:
    return {
        "safetyRunning": process_running(SAFETY_PATTERN),
        "log": SAFETY_LOG,
        "via": "vehicle-agent",
    }


def safety_start() -> Dict[str, Any]:
    if process_running(SAFETY_PATTERN):
        return {
            "code": 0,
            "skipped": True,
            "stdout": "safety: already running\n",
            "via": "vehicle-agent",
        }
    args = ""
    params_file = safety_params_path()
    if os.path.isfile(params_file):
        args = f"params_file:={params_file}"
    start_detached(
        f"ros2 launch auv_safety safety.launch.py {args} > {SAFETY_LOG} 2>&1".strip()
    )
    if not wait_running(SAFETY_PATTERN):
        raise RuntimeError(f"safety did not start (see {SAFETY_LOG} in the container)")
    return {"code": 0, "via": "vehicle-agent"}


def safety_stop() -> Dict[str, Any]:
    stop_pattern(SAFETY_PATTERN)
    return {"code": 0, "stopped": True, "via": "vehicle-agent"}


# ── Navigation integrity (odometry watchdog → /guidance/nav_ok) ────────────────
NAV_INTEGRITY_PATTERN = "nav_integrity.launch.py|auv_nav_integrity/lib/auv_nav_integrity|nav_integrity_node"
NAV_INTEGRITY_LOG = "/tmp/mav_nav_integrity.log"


def nav_integrity_params_path() -> str:
    return _path(
        "code_ws", "src", "auv_nav_integrity", "config", "nav_integrity_default.yaml"
    )


def nav_integrity_status() -> Dict[str, Any]:
    running = process_running(NAV_INTEGRITY_PATTERN)
    nav_ok: Optional[bool] = None
    reason = ""
    latched = False
    filter_ready: Optional[bool] = None
    state_path = _path("autonomy", "state", "nav_ok_live.json")
    if running and os.path.isfile(state_path):
        try:
            with open(state_path, encoding="utf-8") as f:
                j = json.load(f)
            if isinstance(j, dict) and "nav_ok" in j:
                nav_ok = bool(j.get("nav_ok"))
                reason = str(j.get("reason") or "")
                latched = bool(j.get("latched"))
                fr = j.get("filter_ready")
                if isinstance(fr, bool):
                    filter_ready = fr
        except Exception:
            pass
    return {
        "navIntegrityRunning": running,
        "navOk": nav_ok,
        "reason": reason,
        "latched": latched,
        "filterReady": filter_ready,
        "log": NAV_INTEGRITY_LOG,
        "via": "vehicle-agent",
    }


def nav_integrity_start() -> Dict[str, Any]:
    if process_running(NAV_INTEGRITY_PATTERN):
        return {
            "code": 0,
            "skipped": True,
            "stdout": "nav_integrity: already running\n",
            "via": "vehicle-agent",
        }
    args = ""
    params_file = nav_integrity_params_path()
    if os.path.isfile(params_file):
        args = f"params_file:={params_file}"
    start_detached(
        f"ros2 launch auv_nav_integrity nav_integrity.launch.py {args} > {NAV_INTEGRITY_LOG} 2>&1".strip()
    )
    if not wait_running(NAV_INTEGRITY_PATTERN):
        raise RuntimeError(
            f"nav_integrity did not start (see {NAV_INTEGRITY_LOG} in the container)"
        )
    # Syntax or import failures can match the launch command for one probe, then exit.
    time.sleep(1.0)
    if not process_running(NAV_INTEGRITY_PATTERN):
        raise RuntimeError(
            f"nav_integrity exited immediately after start (see {NAV_INTEGRITY_LOG})"
        )
    return {"code": 0, "via": "vehicle-agent"}


def nav_integrity_stop() -> Dict[str, Any]:
    stop_pattern(NAV_INTEGRITY_PATTERN)
    state_path = _path("autonomy", "state", "nav_ok_live.json")
    try:
        if os.path.isfile(state_path):
            os.remove(state_path)
    except OSError:
        pass
    return {"code": 0, "stopped": True, "via": "vehicle-agent"}


def perception_params_path() -> str:
    return _path(
        "code_ws", "src", "auv_perception", "object_tracking", "config", "perception_default.yaml"
    )


# GUI key -> (node section in perception_default.yaml, parameter, kind, lo, hi)
# kind: "f" float, "i" int, "sign" (-1 or 1). Values are body-frame metres / degrees / pixels.
_GEOM_POS = (-10.0, 10.0)
_GEOM_ANG = (-360.0, 360.0)
PERCEPTION_GEOMETRY: Dict[str, Tuple[str, str, str, float, float]] = {
    "ping360_dx": ("ping360_processor_node", "dx", "f", *_GEOM_POS),
    "ping360_dy": ("ping360_processor_node", "dy", "f", *_GEOM_POS),
    "ping360_dz": ("ping360_processor_node", "dz", "f", *_GEOM_POS),
    "ping360_yaw_deg": ("ping360_processor_node", "yaw_deg", "f", *_GEOM_ANG),
    "frontscan_dx": ("world_tracker_node", "frontscan_dx", "f", *_GEOM_POS),
    "frontscan_dy": ("world_tracker_node", "frontscan_dy", "f", *_GEOM_POS),
    "frontscan_dz": ("world_tracker_node", "frontscan_dz", "f", *_GEOM_POS),
    "frontscan_yaw_deg": ("world_tracker_node", "frontscan_yaw_deg", "f", *_GEOM_ANG),
    "camera_dx": ("world_tracker_node", "camera_dx", "f", *_GEOM_POS),
    "camera_dy": ("world_tracker_node", "camera_dy", "f", *_GEOM_POS),
    "camera_dz": ("world_tracker_node", "camera_dz", "f", *_GEOM_POS),
    "camera_pitch_deg": ("world_tracker_node", "camera_pitch_deg", "f", *_GEOM_ANG),
    "camera_yaw_deg": ("world_tracker_node", "camera_yaw_deg", "f", *_GEOM_ANG),
}


def _yaml_node_range(lines: List[str], node: str) -> Tuple[int, int]:
    """Line range [start, end) of a top-level `node:` section."""
    start = next((i for i, ln in enumerate(lines) if re.match(rf"^{re.escape(node)}:\s*(#.*)?$", ln)), -1)
    if start < 0:
        raise ValueError(f"section '{node}' not found in {perception_params_path()}")
    end = len(lines)
    for i in range(start + 1, len(lines)):
        if lines[i].strip() and not lines[i].startswith((" ", "\t", "#")):
            end = i
            break
    return start, end


def _geom_line_index(lines: List[str], node: str, key: str) -> int:
    a, b = _yaml_node_range(lines, node)
    for i in range(a, b):
        if re.match(rf"^\s+{re.escape(key)}:\s*[-+0-9.eE]+\s*(#.*)?$", lines[i]):
            return i
    raise ValueError(f"{node}.{key} not found as a plain number in {perception_params_path()}")


def perception_geometry_get() -> Dict[str, Any]:
    with open(perception_params_path(), "r", encoding="utf-8") as fh:
        lines = fh.read().splitlines()
    out: Dict[str, Any] = {"file": perception_params_path(), "via": "vehicle-agent"}
    for gui_key, (node, key, kind, _lo, _hi) in PERCEPTION_GEOMETRY.items():
        m = re.match(rf"^\s+{re.escape(key)}:\s*([-+0-9.eE]+)", lines[_geom_line_index(lines, node, key)])
        raw = float(m.group(1)) if m else 0.0
        out[gui_key] = int(round(raw)) if kind in ("i", "sign") else raw
    return out


def perception_geometry_set(body: Dict[str, Any]) -> Dict[str, Any]:
    updates: Dict[str, Any] = {}
    for gui_key, value in body.items():
        if gui_key not in PERCEPTION_GEOMETRY:
            raise ValueError(f"unknown geometry key '{gui_key}'")
        _node, _key, kind, lo, hi = PERCEPTION_GEOMETRY[gui_key]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)):
            raise ValueError(f"{gui_key} must be a finite number")
        v = float(value)
        if kind == "sign":
            if v not in (-1.0, 1.0):
                raise ValueError(f"{gui_key} must be -1 or 1")
        elif not lo <= v <= hi:
            raise ValueError(f"{gui_key} must be between {lo:g} and {hi:g}")
        if kind == "i" and v != int(v):
            raise ValueError(f"{gui_key} must be a whole number")
        updates[gui_key] = int(v) if kind in ("i", "sign") else v
    if not updates:
        raise ValueError("no geometry values given")
    path = perception_params_path()
    with open(path, "r", encoding="utf-8") as fh:
        text = fh.read()
    lines = text.splitlines()
    for gui_key, v in updates.items():
        node, key, kind, _lo, _hi = PERCEPTION_GEOMETRY[gui_key]
        i = _geom_line_index(lines, node, key)
        m = re.match(rf"^(\s+{re.escape(key)}:\s*)([-+0-9.eE]+)(\s*(?:#.*)?)$", lines[i])
        shown = str(v) if kind == "i" else repr(float(v))
        lines[i] = f"{m.group(1)}{shown}{m.group(3)}"
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        fh.write("\n".join(lines) + ("\n" if text.endswith("\n") else ""))
    os.replace(tmp, path)
    return {
        "code": 0,
        "saved": sorted(updates),
        "restartRequired": process_running(PERCEPTION_PATTERN),
        "via": "vehicle-agent",
    }


# Camera intrinsics: one file per camera AND image size, vehicle_data/calibration/<camera>/<W>x<H>.yaml, holding
# fx fy cx cy (the size is the file name). Same flat format and ranges as
# auv_perception/camera_calibration.py, which perception reads at start-up.
CALIBRATED_CAMERAS = ("frontcam", "bottomcam")
CALIB_KEYS: Dict[str, Tuple[float, float]] = {
    "fx": (1.0, 20000.0),
    "fy": (1.0, 20000.0),
    "cx": (0.0, 8192.0),
    "cy": (0.0, 8192.0),
}
CALIB_SIZE_RANGE = (16, 8192)


def camera_calibration_dir(cam: str) -> str:
    if cam not in CALIBRATED_CAMERAS:
        raise ValueError(f"unknown camera '{cam}'")
    return _path("vehicle_data", "calibration", cam)


def _check_calib_size(width: int, height: int) -> None:
    lo, hi = CALIB_SIZE_RANGE
    if not (lo <= width <= hi and lo <= height <= hi):
        raise ValueError(f"image size must be {lo}..{hi} px, got {width}x{height}")


def _calib_file(cam: str, width: int, height: int) -> str:
    _check_calib_size(width, height)
    return os.path.join(camera_calibration_dir(cam), f"{width}x{height}.yaml")


def _read_calib_file(path: str, width: int, height: int) -> Dict[str, float]:
    values: Dict[str, float] = {}
    with open(path, "r", encoding="utf-8") as fh:
        for lineno, raw in enumerate(fh, start=1):
            line = raw.split("#", 1)[0].strip()
            if not line:
                continue
            if ":" not in line:
                raise ValueError(f"{path}:{lineno}: expected 'key: value'")
            key, value = (x.strip() for x in line.split(":", 1))
            if key not in CALIB_KEYS:
                raise ValueError(f"{path}:{lineno}: unknown key '{key}'")
            v = float(value)
            lo, hi = CALIB_KEYS[key]
            if not math.isfinite(v) or not lo <= v <= hi:
                raise ValueError(f"{path}:{lineno}: {key} must be between {lo:g} and {hi:g}")
            values[key] = v
    missing = [k for k in CALIB_KEYS if k not in values]
    if missing:
        raise ValueError(f"{path}: missing keys: {', '.join(missing)}")
    return values


def _calib_sizes(cam: str) -> List[Tuple[int, int]]:
    d = camera_calibration_dir(cam)
    out: List[Tuple[int, int]] = []
    if os.path.isdir(d):
        for name in sorted(os.listdir(d)):
            m = re.match(r"^(\d+)x(\d+)\.yaml$", name)
            if m:
                w, h = int(m.group(1)), int(m.group(2))
                if CALIB_SIZE_RANGE[0] <= w <= CALIB_SIZE_RANGE[1] and CALIB_SIZE_RANGE[0] <= h <= CALIB_SIZE_RANGE[1]:
                    out.append((w, h))
    return out


def camera_calibration_get(cam: str, width: int, height: int) -> Dict[str, Any]:
    """Intrinsics saved for this exact image size; otherwise the closest saved size (same aspect
    ratio first) rescaled to it, flagged found=False so the GUI can say it is only an estimate."""
    path = _calib_file(cam, width, height)
    sizes = _calib_sizes(cam)
    base: Dict[str, Any] = {
        "code": 0,
        "via": "vehicle-agent",
        "width": width,
        "height": height,
        "savedSizes": [f"{w}x{h}" for w, h in sizes],
    }
    if os.path.isfile(path):
        return {**base, "found": True, "file": path, **_read_calib_file(path, width, height)}
    if not sizes:
        return {**base, "found": False, "scaledFrom": None}
    aspect = width / height
    same = [k for k in sizes if abs(k[0] / k[1] - aspect) < 0.01]
    ew, eh = min(same or sizes, key=lambda k: (abs(k[0] - width), abs(k[1] - height)))
    v = _read_calib_file(_calib_file(cam, ew, eh), ew, eh)
    sx, sy = width / ew, height / eh
    return {
        **base,
        "found": False,
        "scaledFrom": f"{ew}x{eh}",
        "fx": v["fx"] * sx,
        "fy": v["fy"] * sy,
        "cx": v["cx"] * sx,
        "cy": v["cy"] * sy,
    }


def camera_calibration_set(cam: str, width: int, height: int, body: Dict[str, Any]) -> Dict[str, Any]:
    path = _calib_file(cam, width, height)
    unknown = [k for k in body if k not in CALIB_KEYS]
    if unknown:
        raise ValueError(f"unknown calibration key '{unknown[0]}'")
    missing = [k for k in CALIB_KEYS if k not in body]
    if missing:
        raise ValueError(f"missing calibration keys: {', '.join(missing)}")
    values: Dict[str, float] = {}
    for key, (lo, hi) in CALIB_KEYS.items():
        raw = body[key]
        if isinstance(raw, bool) or not isinstance(raw, (int, float)) or not math.isfinite(float(raw)):
            raise ValueError(f"{key} must be a finite number")
        v = float(raw)
        if not lo <= v <= hi:
            raise ValueError(f"{key} must be between {lo:g} and {hi:g}")
        values[key] = v
    if values["cx"] > width or values["cy"] > height:
        raise ValueError(f"principal point cx/cy must lie inside the {width}x{height} image")
    used_by = (
        "Used by perception (world_tracker_node), which picks the file for the live image size."
        if cam == "frontcam"
        else "No perception node reads this camera yet."
    )
    text = (
        f"# {cam} intrinsics for a {width}x{height} image (the size comes from this file name).\n"
        f"# Edit in the GUI: Sensors tab -> {cam.upper()} -> camera intrinsics -> SAVE CALIBRATION.\n"
        f"# {used_by}\n"
        f"fx: {values['fx']!r}\n"
        f"fy: {values['fy']!r}\n"
        f"cx: {values['cx']!r}\n"
        f"cy: {values['cy']!r}\n"
    )
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        fh.write(text)
    os.replace(tmp, path)
    return {"code": 0, "saved": f"{width}x{height}", "file": path, "via": "vehicle-agent"}


def perception_registry_path() -> str:
    return os.environ.get("AUV_MODELS_REGISTRY") or _path("vehicle_data", "models", "registry.yaml")


def _ros_cli(cmd: str, timeout_s: float = 8.0) -> Tuple[int, str]:
    try:
        r = subprocess.run(
            ["bash", "-c", cmd],  # the agent env already has ROS sourced
            capture_output=True,
            text=True,
            timeout=timeout_s,
            env=os.environ.copy(),
        )
        return r.returncode, (r.stdout or "") + (r.stderr or "")
    except subprocess.TimeoutExpired:
        return 124, "timed out"


def perception_models() -> Dict[str, Any]:
    """Registry entries (names, classes, file present?) plus what the running YOLO node loaded."""
    import sys

    path = perception_registry_path()
    out: Dict[str, Any] = {
        "registryPath": path,
        "registryError": "",
        "models": [],
        "detectorRunning": False,
        "loaded": [],
        "active": "",
        "via": "vehicle-agent",
    }
    # Same validation as the nodes: use auv_perception's own registry parser from the source tree.
    src = _path("code_ws", "src", "auv_perception", "object_tracking")
    if src not in sys.path:
        sys.path.insert(0, src)
    try:
        from auv_perception.model_registry import load_registry

        reg = load_registry(path)
        out["models"] = [
            {
                "name": m.name,
                "file": os.path.relpath(m.file, reg.models_dir),
                "fileExists": os.path.isfile(m.file),
                "classes": dict(m.classes),
                "imgsz": m.imgsz,
                "confThreshold": m.conf_threshold,
                "notes": m.notes,
            }
            for m in sorted(reg.models.values(), key=lambda m: m.name)
        ]
    except Exception as e:  # missing/invalid registry: show the reason in the tab
        out["registryError"] = str(e)

    if process_running("yolo_detector_node"):
        code, text = _ros_cli(f"ros2 param dump {YOLO_NODE}", 8.0)
        if code == 0 and text.strip():
            try:
                import yaml

                params = (yaml.safe_load(text) or {}).get(YOLO_NODE, {}).get("ros__parameters", {})
                out["detectorRunning"] = True
                out["loaded"] = [str(x) for x in (params.get("loaded_models") or [])]
                out["active"] = str(params.get("active_model") or "")
            except Exception as e:
                out["detectorError"] = f"could not read {YOLO_NODE} parameters: {e}"
    return out


def perception_set_model(name: str) -> Dict[str, Any]:
    name = (name or "").strip()
    if name and not _MODEL_NAME_RE.match(name):
        raise ValueError("model must be a registry name (lower case letters, digits, '_') or empty")
    if not process_running("yolo_detector_node"):
        raise RuntimeError("yolo_detector_node is not running (start perception with detector yolo or both)")
    _code, text = _ros_cli(f"ros2 param set {YOLO_NODE} active_model '{name}'", 8.0)
    if "Set parameter successful" not in text:
        raise RuntimeError(text.strip() or "set active_model failed")
    return {"code": 0, "active": name, "via": "vehicle-agent"}


def vessel_yaml_path() -> str:
    path = resolve_vessel_yaml()
    if not path:
        raise RuntimeError("vessel_data.yml / vessel_data.example.yml not found")
    return path


EKF_TOP_NUM_KEYS = (
    "mahalanobis_gate",
    "dvl_dr_xy_snap_m",
    "attitude_snap_deg",
    "altitude_depth_snap_m",
    "altitude_max_step_m",
    "altitude_max_rate_mps",
    "dvl_velocity_r_floor",
    "dvl_dr_r_floor",
    "gyro_bias_samples",
    "altitude_tilt_gate_deg",
    "pool_depth",
    "dvl_depth_from_surface",
    "time_step",
)

EKF_TOP_BOOL_KEYS = (
    "ungate_dvl_velocity",
    "ungate_dvl_dr",
    "force_dvl_dr_xy",
    "ungate_imu",
    "force_imu_attitude",
    "ungate_altitude_depth",
    "force_altitude_depth",
    "dvl_dr_xy_only",
    "dvl_dr_position_only_h",
    "depth_from_altitude",
    "use_dvl_altitude",
    "altitude_cos_correction",
)

EKF_TOP_NUM_DEFAULTS: Dict[str, float] = {
    "mahalanobis_gate": 25.0,
    "dvl_dr_xy_snap_m": 0.35,
    "attitude_snap_deg": 20.0,
    "altitude_depth_snap_m": 0.5,
    "altitude_max_step_m": 0.35,
    "altitude_max_rate_mps": 0.80,
    "dvl_velocity_r_floor": 0.0001,
    "dvl_dr_r_floor": 0.001,
    "gyro_bias_samples": 25.0,
    "altitude_tilt_gate_deg": 12.0,
    "pool_depth": 3.0,
    "dvl_depth_from_surface": 0.45,
    "time_step": 0.1,
}

EKF_TOP_BOOL_DEFAULTS: Dict[str, bool] = {
    "ungate_dvl_velocity": True,
    "ungate_dvl_dr": True,
    "force_dvl_dr_xy": True,
    "ungate_imu": True,
    "force_imu_attitude": True,
    "ungate_altitude_depth": True,
    "force_altitude_depth": True,
    "dvl_dr_xy_only": True,
    "dvl_dr_position_only_h": True,
    "depth_from_altitude": True,
    "use_dvl_altitude": True,
    "altitude_cos_correction": True,
}


def ekf_params_get() -> Dict[str, Any]:
    path = vessel_yaml_path()
    with open(path, "r", encoding="utf-8") as f:
        lines = f.readlines()
    top: Dict[str, Any] = {}
    for line in lines:
        ln = line.rstrip("\n")
        m = NUM_RE.match(ln)
        if m and m.group(1) in EKF_TOP_NUM_KEYS:
            top[m.group(1)] = float(m.group(2))
            continue
        b = BOOL_RE.match(ln)
        if b and b.group(1) in EKF_TOP_BOOL_KEYS:
            top[b.group(1)] = b.group(2).lower() == "true"

    sensor_ranges: Dict[str, List[int]] = {}
    order: List[str] = []
    for i, line in enumerate(lines):
        m = SENSOR_RE.match(line.rstrip("\n"))
        if m:
            st = m.group(1)
            sensor_ranges[st] = [i, len(lines)]
            order.append(st)
    for i in range(len(order) - 1):
        sensor_ranges[order[i]][1] = sensor_ranges[order[i + 1]][0]

    def read_sensor(st: str) -> Dict[str, Any]:
        if st not in sensor_ranges:
            return {}
        s, e = sensor_ranges[st]
        out: Dict[str, Any] = {}
        for i in range(s + 1, e):
            ln = lines[i].rstrip("\n")
            m = NUM_RE.match(ln)
            if m:
                out[m.group(1)] = float(m.group(2))
                continue
            a = ARR_RE.match(ln)
            if a and a.group(1) in ("sensor_location", "sensor_orientation"):
                raw = a.group(2).strip()
                out[a.group(1)] = (
                    [] if raw == "" else [float(x.strip()) for x in raw.split(",") if x.strip()]
                )
        return out

    imu = read_sensor("IMU") or read_sensor("IMU_SBG")
    depth = read_sensor("ARDUINO_DEPTH")
    dvl = read_sensor("DVL")
    dvl_dr = read_sensor("DVL_DR")
    ping = read_sensor("PING_RANGE")
    z3 = [0.0, 0.0, 0.0]
    out: Dict[str, Any] = {
        k: float(top.get(k, EKF_TOP_NUM_DEFAULTS[k])) for k in EKF_TOP_NUM_KEYS
    }
    out.update({k: bool(top.get(k, EKF_TOP_BOOL_DEFAULTS[k])) for k in EKF_TOP_BOOL_KEYS})
    out.update(
        {
            "imu_default_gyro_variance": float(imu.get("default_gyro_variance", 0.001)),
            "imu_default_accel_variance": float(imu.get("default_accel_variance", 0.005)),
            "arduino_depth_default_variance": float(depth.get("default_variance", 0.005)),
            "arduino_depth_present": bool(depth),
            "dvl_default_velocity_variance": float(dvl.get("default_velocity_variance", 0.0005)),
            "dvl_default_altitude_variance": float(dvl.get("default_altitude_variance", 0.002)),
            "dvl_dr_min_position_variance": float(dvl_dr.get("min_position_variance", 0.0005)),
            "dvl_dr_position_variance_scale": float(dvl_dr.get("position_variance_scale", 1.0)),
            "dvl_dr_drift_rate": float(dvl_dr.get("dr_drift_rate", 0.0)),
            "ping_range_default_variance": float(ping.get("default_variance", 0.001)),
            "imu_sbg_sensor_location": [float(x) for x in (imu.get("sensor_location") or [0.0, 0.0, -0.3591])],
            "imu_sbg_sensor_orientation": [float(x) for x in (imu.get("sensor_orientation") or z3)],
            "arduino_depth_sensor_location": [float(x) for x in (depth.get("sensor_location") or z3)],
            "arduino_depth_sensor_orientation": [
                float(x) for x in (depth.get("sensor_orientation") or z3)
            ],
            "dvl_sensor_location": [float(x) for x in (dvl.get("sensor_location") or z3)],
            "dvl_sensor_orientation": [float(x) for x in (dvl.get("sensor_orientation") or z3)],
            "dvl_dr_sensor_location": [float(x) for x in (dvl_dr.get("sensor_location") or z3)],
            "dvl_dr_sensor_orientation": [float(x) for x in (dvl_dr.get("sensor_orientation") or z3)],
            "ping_range_sensor_location": [
                float(x) for x in (ping.get("sensor_location") or [-0.307062, 0.0, -0.11])
            ],
            "ping_range_sensor_orientation": [float(x) for x in (ping.get("sensor_orientation") or z3)],
        }
    )
    return out


def ekf_params_set(updates: Dict[str, Any]) -> Dict[str, Any]:
    path = vessel_yaml_path()
    with open(path, "r", encoding="utf-8") as f:
        lines = f.readlines()

    def fmt(v: Any) -> str:
        return f"{float(v):.6f}"

    def update_top(key: str, value: Any) -> bool:
        for i, line in enumerate(lines):
            m = NUM_RE.match(line.rstrip("\n"))
            if m and m.group(1) == key:
                indent = line[: len(line) - len(line.lstrip())]
                lines[i] = f"{indent}{key}: {fmt(value)}\n"
                return True
        return False

    def update_top_bool(key: str, value: Any) -> bool:
        want = "true" if bool(value) else "false"
        for i, line in enumerate(lines):
            m = BOOL_RE.match(line.rstrip("\n"))
            if m and m.group(1) == key:
                indent = line[: len(line) - len(line.lstrip())]
                lines[i] = f"{indent}{key}: {want}\n"
                return True
        return False

    def sensor_block(sensor_type: str) -> Tuple[Optional[int], Optional[int]]:
        start = None
        for i, line in enumerate(lines):
            m = SENSOR_RE.match(line.rstrip("\n"))
            if m and m.group(1) == sensor_type:
                start = i
                break
        if start is None:
            return None, None
        end = len(lines)
        for j in range(start + 1, len(lines)):
            if SENSOR_RE.match(lines[j].rstrip("\n")):
                end = j
                break
        return start, end

    def update_sensor(sensor_type: str, key: str, value: Any) -> bool:
        s, e = sensor_block(sensor_type)
        if s is None or e is None:
            return False
        for i in range(s + 1, e):
            m = NUM_RE.match(lines[i].rstrip("\n"))
            if m and m.group(1) == key:
                indent = lines[i][: len(lines[i]) - len(lines[i].lstrip())]
                lines[i] = f"{indent}{key}: {fmt(value)}\n"
                return True
        return False

    def update_sensor_array(sensor_type: str, key: str, arr: Sequence[Any]) -> bool:
        s, e = sensor_block(sensor_type)
        if s is None or e is None:
            return False
        arr_txt = ", ".join(fmt(v) for v in arr)
        for i in range(s + 1, e):
            ls = lines[i].rstrip("\n")
            if re.match(r"^\s*" + re.escape(key) + r":\s*\[.*\]\s*$", ls):
                indent = lines[i][: len(lines[i]) - len(lines[i].lstrip())]
                lines[i] = f"{indent}{key}: [{arr_txt}]\n"
                return True
        return False

    def update_imu(key: str, value: Any) -> bool:
        return update_sensor("IMU", key, value) or update_sensor("IMU_SBG", key, value)

    def update_imu_array(key: str, values: Any) -> bool:
        return update_sensor_array("IMU", key, values) or update_sensor_array("IMU_SBG", key, values)

    ok = True
    for key in EKF_TOP_NUM_KEYS:
        if key in updates:
            ok = update_top(key, updates[key]) and ok
    for key in EKF_TOP_BOOL_KEYS:
        if key in updates:
            ok = update_top_bool(key, updates[key]) and ok
    ok = update_imu("default_gyro_variance", updates["imu_default_gyro_variance"]) and ok
    ok = update_imu("default_accel_variance", updates["imu_default_accel_variance"]) and ok
    # ARDUINO_DEPTH is optional in current vessel YAML (depth often from altitude).
    if sensor_block("ARDUINO_DEPTH")[0] is not None:
        if "arduino_depth_default_variance" in updates:
            ok = (
                update_sensor(
                    "ARDUINO_DEPTH", "default_variance", updates["arduino_depth_default_variance"]
                )
                and ok
            )
        if "arduino_depth_sensor_location" in updates:
            ok = (
                update_sensor_array(
                    "ARDUINO_DEPTH", "sensor_location", updates["arduino_depth_sensor_location"]
                )
                and ok
            )
        if "arduino_depth_sensor_orientation" in updates:
            ok = (
                update_sensor_array(
                    "ARDUINO_DEPTH",
                    "sensor_orientation",
                    updates["arduino_depth_sensor_orientation"],
                )
                and ok
            )
    ok = update_sensor("DVL", "default_velocity_variance", updates["dvl_default_velocity_variance"]) and ok
    if "dvl_default_altitude_variance" in updates:
        ok = (
            update_sensor("DVL", "default_altitude_variance", updates["dvl_default_altitude_variance"])
            and ok
        )
    ok = (
        update_sensor("DVL_DR", "min_position_variance", updates["dvl_dr_min_position_variance"]) and ok
    )
    ok = (
        update_sensor("DVL_DR", "position_variance_scale", updates["dvl_dr_position_variance_scale"])
        and ok
    )
    ok = update_sensor("DVL_DR", "dr_drift_rate", updates["dvl_dr_drift_rate"]) and ok
    ok = update_sensor("PING_RANGE", "default_variance", updates["ping_range_default_variance"]) and ok
    ok = update_imu_array("sensor_location", updates["imu_sbg_sensor_location"]) and ok
    ok = update_imu_array("sensor_orientation", updates["imu_sbg_sensor_orientation"]) and ok
    ok = update_sensor_array("DVL", "sensor_location", updates["dvl_sensor_location"]) and ok
    ok = update_sensor_array("DVL", "sensor_orientation", updates["dvl_sensor_orientation"]) and ok
    ok = update_sensor_array("DVL_DR", "sensor_location", updates["dvl_dr_sensor_location"]) and ok
    ok = update_sensor_array("DVL_DR", "sensor_orientation", updates["dvl_dr_sensor_orientation"]) and ok
    ok = (
        update_sensor_array("PING_RANGE", "sensor_location", updates["ping_range_sensor_location"])
        and ok
    )
    ok = (
        update_sensor_array(
            "PING_RANGE", "sensor_orientation", updates["ping_range_sensor_orientation"]
        )
        and ok
    )
    if not ok:
        raise RuntimeError("Failed to update one or more EKF keys in vessel_data.example.yml")
    with open(path, "w", encoding="utf-8") as f:
        f.writelines(lines)
    return {"code": 0, "saved": True, "via": "vehicle-agent"}


def _rosbags_dir() -> str:
    return _path("rosbags")


def _safe_run_name(name: str) -> Optional[str]:
    cleaned = re.sub(r"[^a-zA-Z0-9_-]", "", str(name or ""))
    if cleaned and re.fullmatch(r"run\d+", cleaned):
        return cleaned
    return None


def _next_rosbag_run_name() -> str:
    root = _rosbags_dir()
    os.makedirs(root, exist_ok=True)
    max_n = 0
    try:
        for name in os.listdir(root):
            m = re.fullmatch(r"run(\d+)", name)
            if m:
                max_n = max(max_n, int(m.group(1)))
    except FileNotFoundError:
        pass
    return f"run{max_n + 1}"


def _record_pid_file(bag_name: str) -> str:
    # Keep outside the bag folder — writing into the output dir races rosbag2
    # (non-empty existing dir → recorder exits immediately).
    return os.path.join(_rosbags_dir(), f".mav_gui_record.{bag_name}.pids")


def _find_record_pids(bag_name: str) -> List[int]:
    """PIDs for ros2 bag record that write this run (not every recorder on the vehicle)."""
    markers = (f"/rosbags/{bag_name}", f"rosbags/{bag_name}")
    try:
        # Do not filter by -u here: vehicle_agent shares host PID ns; keep it simple.
        out = subprocess.check_output(
            ["bash", "-lc", "ps -eo pid=,args= 2>/dev/null || true"],
            text=True,
            stderr=subprocess.DEVNULL,
        )
    except Exception:
        return []
    pids: List[int] = []
    for ln in out.splitlines():
        if NOISE_RE.search(ln):
            continue
        low = ln.lower()
        # Real recorder looks like: python3 .../ros2 bag record ... -o .../rosbags/runN
        if "bag" not in low or "record" not in low:
            continue
        if "play" in low and "record" not in low.split():
            continue
        if not any(m in ln for m in markers):
            continue
        try:
            pids.append(int(ln.split(None, 1)[0]))
        except ValueError:
            continue
    return sorted(set(pids))


def _write_record_pids(bag_name: str, pids: List[int]) -> None:
    path = _record_pid_file(bag_name)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(str(p) for p in pids))
        if pids:
            f.write("\n")


def _read_record_pids(bag_name: str) -> List[int]:
    path = _record_pid_file(bag_name)
    try:
        with open(path, "r", encoding="utf-8") as f:
            return [int(x) for x in f.read().split() if x.isdigit()]
    except Exception:
        return []


def _pid_alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    except Exception:
        return False


def _stop_record_run(bag_name: str) -> List[int]:
    """
    Force-stop the recorder for this run only.
    Kill by exact PID only — never pkill -f (that matches the kill shell itself and
    can suicide before the real ros2 bag record process receives a signal).
    """
    for attempt in range(10):
        pids = _find_record_pids(bag_name)
        if not pids:
            return []
        if attempt == 0:
            sig = signal.SIGINT
        elif attempt < 4:
            sig = signal.SIGTERM
        else:
            sig = signal.SIGKILL
        for pid in pids:
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                pass
            except PermissionError:
                # Fall back to kill(1) in case of capability quirks.
                subprocess.run(
                    ["bash", "-lc", f"kill -{int(sig)} {pid} >/dev/null 2>&1 || true"],
                    check=False,
                )
            except Exception:
                subprocess.run(
                    ["bash", "-lc", f"kill -{int(sig)} {pid} >/dev/null 2>&1 || true"],
                    check=False,
                )
        time.sleep(0.45 if attempt < 4 else 0.25)
    return _find_record_pids(bag_name)


def _recording_running_for(bag_name: Optional[str] = None) -> bool:
    if bag_name:
        return bool(_find_record_pids(bag_name))
    return False


def _discover_active_gui_recording() -> Tuple[Optional[str], List[int]]:
    """Find a GUI-started recorder via live cmdlines (not every bag record, never grep)."""
    root = _rosbags_dir()
    try:
        names = sorted(
            (n for n in os.listdir(root) if re.fullmatch(r"run\d+", n)),
            key=lambda n: int(n.replace("run", "")),
            reverse=True,
        )
    except FileNotFoundError:
        return None, []
    # Prefer newest runs. Only live `ros2 bag record …/rosbags/runN` counts —
    # ignore stale pid files and never treat `ps|grep` as a recorder.
    for name in names[:8]:
        pids = _find_record_pids(name)
        if pids:
            return name, pids
    return None, []


def rosbag_status() -> Dict[str, Any]:
    global _rosbag_active_name, _rosbag_active_pids
    name = _rosbag_active_name
    pids = list(_rosbag_active_pids)

    if name:
        live = _find_record_pids(name)
        if live:
            _rosbag_active_pids = live
            return {
                "recording": True,
                "bagName": name,
                "pids": live,
                "via": "vehicle-agent",
            }
        # Tracked run finished / was stopped.
        _rosbag_active_name = None
        _rosbag_active_pids = []
        return {
            "recording": False,
            "bagName": None,
            "pids": [],
            "via": "vehicle-agent",
        }

    # No in-memory track (agent restart) — only recover GUI recorders, never "any ros2 bag record".
    found_name, found_pids = _discover_active_gui_recording()
    if found_name:
        _rosbag_active_name = found_name
        _rosbag_active_pids = found_pids
        return {
            "recording": True,
            "bagName": found_name,
            "pids": found_pids,
            "via": "vehicle-agent",
        }

    return {
        "recording": False,
        "bagName": None,
        "pids": [],
        "via": "vehicle-agent",
    }


def _wait_for_dir(path: str, timeout: float) -> bool:
    deadline = time.time() + timeout
    while time.time() < deadline:
        if os.path.isdir(path):
            return True
        time.sleep(0.1)
    return os.path.isdir(path)


def rosbag_start(topics: List[str]) -> Dict[str, Any]:
    global _rosbag_active_name, _rosbag_active_pids
    if not topics:
        raise ValueError("topics required")
    # Refresh status first so a finished run doesn't block a new start.
    st = rosbag_status()
    if st.get("recording"):
        raise RuntimeError(
            f"rosbag recording already running ({st.get('bagName')}) — stop it first"
        )

    os.makedirs(_rosbags_dir(), exist_ok=True)
    bag_name = _next_rosbag_run_name()
    topic_list = " ".join(f"{t!r}" for t in topics)
    out = os.path.join(_rosbags_dir(), bag_name)
    start_detached(f"ros2 bag record {topic_list} -o {out!r}")

    pids: List[int] = []
    for _ in range(12):
        time.sleep(0.35)
        pids = _find_record_pids(bag_name)
        if pids:
            break

    # `ros2 bag record` refuses an existing output folder, so wait until it has created its own
    # (a label written first would make it abort and leave a bag with no data).
    _wait_for_dir(out, 6.0)

    _rosbag_active_name = bag_name
    _rosbag_active_pids = pids
    _write_record_pids(bag_name, pids)
    return {
        "code": 0,
        "stdout": f"recording started → rosbags/{bag_name}",
        "bagName": bag_name,
        "pids": pids,
        "via": "vehicle-agent",
    }


def rosbag_stop() -> Dict[str, Any]:
    global _rosbag_active_name, _rosbag_active_pids
    # Re-discover if memory was lost but a GUI recorder is still up.
    if not _rosbag_active_name:
        found_name, found_pids = _discover_active_gui_recording()
        if found_name:
            _rosbag_active_name = found_name
            _rosbag_active_pids = found_pids

    stopped = _rosbag_active_name
    pids_before = list(_rosbag_active_pids)
    if stopped:
        pids_before = pids_before or _read_record_pids(stopped) or _find_record_pids(stopped)

    still: List[int] = []
    if stopped:
        still = _stop_record_run(stopped)
        try:
            os.remove(_record_pid_file(stopped))
        except FileNotFoundError:
            pass
        except Exception:
            pass

    _rosbag_active_name = None
    _rosbag_active_pids = []
    return {
        "code": 0 if not still else 1,
        "stdout": (
            "recording stopped"
            if not still
            else f"recording stop incomplete — still running PIDs {still}"
        ),
        "bagName": stopped,
        "pids": pids_before,
        "recording": bool(still),
        "via": "vehicle-agent",
    }


def rosbag_runs() -> Dict[str, Any]:
    root = _rosbags_dir()
    runs: List[str] = []
    try:
        for name in os.listdir(root):
            if re.fullmatch(r"run\d+", name):
                runs.append(name)
    except FileNotFoundError:
        pass
    runs.sort(key=lambda n: int(n.replace("run", "")), reverse=True)
    notes: Dict[str, str] = {}
    mission_runs: List[str] = []
    for run_name in runs:
        note_path = os.path.join(root, run_name, "mav_gui_note.txt")
        try:
            with open(note_path, "r", encoding="utf-8", errors="replace") as f:
                notes[run_name] = f.read().replace("\r\n", "\n").rstrip("\n")
        except FileNotFoundError:
            notes[run_name] = ""
        except Exception:
            notes[run_name] = ""
        # Recorded by a mission (marker written with the label). Kept on the vehicle so
        # every GUI system sees it; a renamed note no longer matches and drops out.
        try:
            with open(os.path.join(root, run_name, "mav_gui_mission.txt"), "r", encoding="utf-8", errors="replace") as f:
                if f.read().strip() == notes[run_name].strip():
                    mission_runs.append(run_name)
        except Exception:
            pass
    return {"runs": runs, "notes": notes, "missionRuns": mission_runs, "via": "vehicle-agent"}


def rosbag_label(run_name: str, note: str, mission: bool = False) -> Dict[str, Any]:
    rn = _safe_run_name(run_name)
    if not rn:
        raise ValueError("invalid run name")
    out_path = os.path.join(_rosbags_dir(), rn, "mav_gui_note.txt")
    if rn == _rosbag_active_name:
        # Never create the folder of a bag that is still starting: ros2 bag would abort.
        _wait_for_dir(os.path.dirname(out_path), 6.0)
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "w", encoding="utf-8") as f:
        f.write(note)
    if mission:
        with open(os.path.join(os.path.dirname(out_path), "mav_gui_mission.txt"), "w", encoding="utf-8") as f:
            f.write(note.strip())
    return {"code": 0, "note": note, "via": "vehicle-agent"}


def rosbag_metadata(run_name: str) -> Dict[str, Any]:
    rn = _safe_run_name(run_name)
    if not rn:
        raise ValueError("invalid run name")
    meta_path = os.path.join(_rosbags_dir(), rn, "metadata.yaml")
    with open(meta_path, "r", encoding="utf-8", errors="replace") as f:
        return {"metadata": f.read(), "via": "vehicle-agent"}


def rosbag_delete(run_name: str) -> Dict[str, Any]:
    rn = _safe_run_name(run_name)
    if not rn:
        raise ValueError("invalid run name")
    target = os.path.join(_rosbags_dir(), rn)
    if not os.path.isdir(target):
        raise FileNotFoundError(f"missing {rn}")
    shutil.rmtree(target)
    return {"code": 0, "stdout": f"deleted {rn}", "via": "vehicle-agent"}


# Mission replay publishes the recorded odometry on a separate topic so it never
# collides with the live /navigation/odometry (the GUI draws it as a second arrow).
REPLAY_ODOM_TOPIC = "/replay/odometry"
_REPLAY_PATTERN = "ros2 bag play .*replay/odometry"


def _stop_replay() -> None:
    subprocess.run(
        ["bash", "-lc", f"pkill -INT -f {_REPLAY_PATTERN!r} >/dev/null 2>&1 || true"],
        check=False,
    )
    stop_pattern(_REPLAY_PATTERN)


def rosbag_play(run_name: str) -> Dict[str, Any]:
    global _bag_active_run
    rn = _safe_run_name(run_name)
    if not rn:
        raise ValueError("invalid run name")
    bag_path = os.path.join(_rosbags_dir(), rn)
    if not os.path.isdir(bag_path):
        raise FileNotFoundError(f"missing {rn}")
    _stop_replay()
    # Only odometry, remapped; no --clock so live nodes keep wall time.
    start_detached(
        f"ros2 bag play {bag_path!r} --topics /navigation/odometry "
        f"--remap /navigation/odometry:={REPLAY_ODOM_TOPIC}"
    )
    _bag_active_run = rn
    return {"code": 0, "run": rn, "topic": REPLAY_ODOM_TOPIC, "via": "vehicle-agent"}


def rosbag_playback_stop() -> Dict[str, Any]:
    global _bag_active_run
    _stop_replay()
    stopped = _bag_active_run
    _bag_active_run = None
    return {"code": 0, "stopped": True, "run": stopped, "via": "vehicle-agent"}


def read_json_body(handler: Any) -> Dict[str, Any]:
    length = int(handler.headers.get("Content-Length", "0") or "0")
    raw = handler.rfile.read(length) if length > 0 else b"{}"
    if not raw:
        return {}
    return json.loads(raw.decode("utf-8"))


def handle_get(path: str) -> Optional[Tuple[int, Dict[str, Any]]]:
    if path == "/nav/status":
        return 200, nav_status()
    if path == "/nav/ekf-params":
        return 200, ekf_params_get()
    if path == "/perception/status":
        return 200, perception_status()
    if path == "/perception/models":
        return 200, perception_models()
    if path == "/perception/geometry":
        return 200, perception_geometry_get()
    if path == "/safety/status":
        return 200, safety_status()
    if path == "/nav_integrity/status":
        return 200, nav_integrity_status()
    m_cal = re.match(r"^/sensors/calibration/(frontcam|bottomcam)/(\d+)x(\d+)$", path)
    if m_cal:
        try:
            return 200, camera_calibration_get(m_cal.group(1), int(m_cal.group(2)), int(m_cal.group(3)))
        except ValueError as e:
            return 400, {"code": 1, "stderr": str(e), "via": "vehicle-agent"}
    if path == "/control2d/status":
        return 200, control_status(False)
    if path == "/control2d/pid":
        return 200, control_pid_get(False)
    if path == "/control3d/status":
        return 200, control_status(True)
    if path == "/control3d/pid":
        return 200, control_pid_get(True)
    if path == "/rosbag/status":
        return 200, rosbag_status()
    if path == "/rosbag/runs":
        return 200, rosbag_runs()
    m_meta = re.match(r"^/rosbag/runs/([^/]+)/metadata$", path)
    if m_meta:
        try:
            return 200, rosbag_metadata(m_meta.group(1))
        except FileNotFoundError as e:
            return 404, {"code": 1, "stderr": str(e), "via": "vehicle-agent"}
        except ValueError as e:
            return 400, {"code": 1, "stderr": str(e), "via": "vehicle-agent"}

    m = re.match(
        r"^/(missions|missions3d)/(point-tracking|point-tracking-los|depth-control|station-keeping|dwell|circle)/(params|status)$",
        path,
    )
    if m:
        prefix, mode, action = m.group(1), m.group(2), m.group(3)
        kind = _mission_kind(prefix, mode)
        if action == "status":
            return 200, mission_status(kind)
        return 200, mission_params_get(kind)
    return None


def handle_post(path: str, body: Dict[str, Any]) -> Optional[Tuple[int, Dict[str, Any]]]:
    try:
        if path == "/nav/start":
            mode = str(body.get("mode") or "live")
            return 200, nav_start(mode, body.get("bagName"))
        if path == "/nav/stop":
            return 200, nav_stop()
        if path == "/nav/ekf-params":
            return 200, ekf_params_set(body)
        if path == "/perception/start":
            return 200, perception_start(body)
        if path == "/perception/stop":
            return 200, perception_stop()
        if path == "/perception/model":
            return 200, perception_set_model(str(body.get("name") or ""))
        if path == "/perception/geometry":
            return 200, perception_geometry_set(body)
        if path == "/safety/start":
            return 200, safety_start()
        if path == "/safety/stop":
            return 200, safety_stop()
        if path == "/nav_integrity/start":
            return 200, nav_integrity_start()
        if path == "/nav_integrity/stop":
            return 200, nav_integrity_stop()
        m_cal = re.match(r"^/sensors/calibration/(frontcam|bottomcam)/(\d+)x(\d+)$", path)
        if m_cal:
            return 200, camera_calibration_set(m_cal.group(1), int(m_cal.group(2)), int(m_cal.group(3)), body)
        if path == "/control2d/start":
            return 200, control_start(False)
        if path == "/control2d/stop":
            return 200, control_stop(False)
        if path == "/control2d/pid":
            return 200, control_pid_set(False, body)
        if path == "/control3d/start":
            return 200, control_start(True)
        if path == "/control3d/stop":
            return 200, control_stop(True)
        if path == "/control3d/pid":
            return 200, control_pid_set(True, body)
        if path == "/rosbag/start":
            topics = body.get("topics") or []
            if not isinstance(topics, list) or not topics:
                return 400, {"code": 1, "stderr": "topics required", "via": "vehicle-agent"}
            try:
                return 200, rosbag_start([str(t) for t in topics])
            except RuntimeError as e:
                return 409, {"code": 1, "stderr": str(e), "via": "vehicle-agent"}
        if path == "/rosbag/stop":
            return 200, rosbag_stop()
        if path == "/rosbag/playback/stop":
            return 200, rosbag_playback_stop()
        m_play = re.match(r"^/rosbag/runs/([^/]+)/play$", path)
        if m_play:
            return 200, rosbag_play(m_play.group(1))

        m = re.match(
            r"^/(missions|missions3d)/(point-tracking|point-tracking-los|depth-control|station-keeping|dwell|circle)/(params|start|stop)$",
            path,
        )
        if m:
            prefix, mode, action = m.group(1), m.group(2), m.group(3)
            kind = _mission_kind(prefix, mode)
            if action == "stop":
                return 200, mission_stop(kind)
            if action == "params":
                return 200, mission_params_set(kind, body)
            return 200, mission_start(kind, body if isinstance(body, dict) else {})
    except ValueError as e:
        return 400, {"code": 1, "stderr": str(e), "via": "vehicle-agent"}
    except FileNotFoundError as e:
        return 404, {"code": 1, "stderr": str(e), "via": "vehicle-agent"}
    except Exception as e:
        return 500, {"code": 1, "stderr": str(e), "error": str(e), "via": "vehicle-agent"}
    return None


def handle_put(path: str, body: Dict[str, Any]) -> Optional[Tuple[int, Dict[str, Any]]]:
    try:
        m = re.match(r"^/rosbag/runs/([^/]+)/label$", path)
        if m:
            note = str(body.get("note") or "")
            if len(note) > 4000:
                return 400, {"code": 1, "stderr": "note too long", "via": "vehicle-agent"}
            return 200, rosbag_label(m.group(1), note, bool(body.get("mission")))
    except ValueError as e:
        return 400, {"code": 1, "stderr": str(e), "via": "vehicle-agent"}
    except Exception as e:
        return 500, {"code": 1, "stderr": str(e), "via": "vehicle-agent"}
    return None


def handle_delete(path: str) -> Optional[Tuple[int, Dict[str, Any]]]:
    try:
        m = re.match(r"^/rosbag/runs/([^/]+)$", path)
        if m:
            return 200, rosbag_delete(m.group(1))
    except ValueError as e:
        return 400, {"code": 1, "stderr": str(e), "via": "vehicle-agent"}
    except FileNotFoundError as e:
        return 404, {"code": 1, "stderr": str(e), "via": "vehicle-agent"}
    except Exception as e:
        return 500, {"code": 1, "stderr": str(e), "via": "vehicle-agent"}
    return None


def _mission_kind(prefix: str, mode: str) -> str:
    if mode == "depth-control":
        if prefix != "missions3d":
            raise ValueError("depth-control is 3D only")
        return "3d_depth"
    if mode == "station-keeping":
        if prefix == "missions":
            return "2d_station"
        if prefix == "missions3d":
            return "3d_station"
        raise ValueError("station-keeping requires missions or missions3d")
    if mode == "dwell":
        if prefix != "missions3d":
            raise ValueError("dwell is 3D only")
        return "3d_dwell"
    if mode == "circle":
        if prefix != "missions3d":
            raise ValueError("circle is 3D only")
        return "3d_circle"
    dim = "3d" if prefix == "missions3d" else "2d"
    guidance = "los" if mode.endswith("-los") else "ilos"
    return f"{dim}_{guidance}"
