#!/usr/bin/env python3
"""MAV vehicle agent — runs on the vehicle (host network) for fast GUI ops.

ROS is sourced once at process start. MAV-GUI calls http://<jetson>:9123 instead of
SSH+docker-exec for sensors, devices, nav/control/missions.
"""
from __future__ import annotations

import base64
import json
import os
import re
import signal
import subprocess
import sys
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Dict, List, Optional, Tuple
from urllib.parse import urlparse

# Same directory as this file (mounted at /workspaces/mavlab/.devcontainer/).
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mav_vehicle_agent_stacks as stacks  # noqa: E402

PORT = int(os.environ.get("MAV_AGENT_PORT", "9123"))
AUV_DIR = os.environ.get("MAV_AUV_DIR", "/workspaces/mavlab")
stacks.AUV_DIR = AUV_DIR

SENSOR_IDS = [
    "dvl",
    "sbg",
    "ping2",
    "ping360",
    "frontcam",
    "bottomcam",
    "modem",
    "bar30_ps",
    "uno_light",
    "sidescan",
    "frontscan",
]

# Match MAV-GUI backend sensorStartCommand (no redundant sros2 — env already loaded).
START_CMDS: Dict[str, str] = {
    "dvl": "ros2 launch dvl_a50 dvl_a50.launch.py ip_address:=192.168.194.95",
    "sbg": "ros2 launch sbg_driver sbg_device_launch.py",
    "ping2": "ros2 run ping_sonar_ros ping1d_node --ros-args -p port:=/dev/ping2",
    "ping360": "ros2 run ping360_sonar ping360.py --ros-args -p device:=/dev/ping360",
    "frontcam": (
        "ros2 run v4l2_camera v4l2_camera_node --ros-args "
        "-r __ns:=/front -p video_device:=/dev/frontcam -p image_size:=[640,480] "
        "-p framerate:=20.0 -p pixel_format:=YUYV -p output_encoding:=rgb8"
    ),
    "bottomcam": (
        "ros2 run v4l2_camera v4l2_camera_node --ros-args "
        "-r __ns:=/bottom -p video_device:=/dev/bottomcam -p image_size:=[640,480] "
        "-p framerate:=20.0 -p pixel_format:=YUYV -p output_encoding:=rgb8"
    ),
    "modem": "ros2 run modem_m64 modem_node --ros-args -r __ns:=/auv -p role:=b -p port:=/dev/modem",
    "bar30_ps": "ros2 run arduino_ps arduino_ps --ros-args -p port:=/dev/arduino_mega",
    "uno_light": "ros2 run arduino_ps uno_light --ros-args -p port:=/dev/arduino_uno",
    "sidescan": "ros2 launch sidescan_ros2 sidescan.launch.py",
    "frontscan": "ros2 launch frontscan_ros2 frontscan.launch.py",
}


def _clamp_int(v: object, default: int, lo: int, hi: int) -> int:
    try:
        n = int(v)  # type: ignore[arg-type]
    except (TypeError, ValueError):
        return default
    return max(lo, min(hi, n))


def _clamp_float(v: object, default: float, lo: float, hi: float) -> float:
    try:
        n = float(v)  # type: ignore[arg-type]
    except (TypeError, ValueError):
        return default
    return max(lo, min(hi, n))


def ping360_start_cmd(params: Optional[dict] = None) -> str:
    p = params or {}
    sector = _clamp_int(p.get("angle_sector"), 360, 60, 360)
    # Partial sectors are centred on this head angle (deg). Our Ping360 cable (head angle 0) points
    # aft, so 180 centres the sweep on the vehicle's front. Matches auv_perception yaw_deg=180.
    center = _clamp_int(p.get("angle_center"), 180, 0, 359)
    step = _clamp_int(p.get("angle_step"), 1, 1, 20)
    range_max = _clamp_int(p.get("range_max"), 2, 1, 50)
    # Driver: gain 0=low, 1=medium, 2=high
    gain = _clamp_int(p.get("gain"), 1, 0, 2)
    return (
        "ros2 run ping360_sonar ping360.py --ros-args "
        f"-p device:=/dev/ping360 -p angle_sector:={sector} -p angle_center:={center} "
        f"-p angle_step:={step} -p range_max:={range_max} -p gain:={gain}"
    )


def ping2_start_cmd(params: Optional[dict] = None) -> str:
    p = params or {}
    speed = _clamp_int(p.get("speed"), 1450000, 1400000, 1600000)
    gain_num = _clamp_int(p.get("gain_num"), 1, 0, 6)
    scan_start = _clamp_int(p.get("scan_start"), 100, 30, 200)
    # Package param is misspelled `scan_lenght`; accept GUI `scan_length` too.
    scan_length = _clamp_int(
        p.get("scan_length", p.get("scan_lenght")), 3000, 2000, 10000
    )
    return (
        "ros2 run ping_sonar_ros ping1d_node --ros-args "
        f"-p port:=/dev/ping2 -p speed:={speed} -p gain_num:={gain_num} "
        f"-p scan_start:={scan_start} -p scan_lenght:={scan_length}"
    )


def cam_start_cmd(sensor_id: str, params: Optional[dict] = None) -> str:
    p = params or {}
    width = 640
    height = 480
    size = p.get("image_size")
    if isinstance(size, (list, tuple)) and len(size) >= 2:
        width = _clamp_int(size[0], 640, 160, 1920)
        height = _clamp_int(size[1], 480, 120, 1080)
    elif isinstance(size, str) and "x" in size.lower():
        parts = size.lower().split("x", 1)
        width = _clamp_int(parts[0].strip(), 640, 160, 1920)
        height = _clamp_int(parts[1].strip(), 480, 120, 1080)
    else:
        width = _clamp_int(p.get("image_width"), 640, 160, 1920)
        height = _clamp_int(p.get("image_height"), 480, 120, 1080)
    framerate = _clamp_float(p.get("framerate"), 20.0, 1.0, 60.0)
    ns = "/front" if sensor_id == "frontcam" else "/bottom"
    dev = "/dev/frontcam" if sensor_id == "frontcam" else "/dev/bottomcam"
    return (
        "ros2 run v4l2_camera v4l2_camera_node --ros-args "
        f"-r __ns:={ns} -p video_device:={dev} -p image_size:=[{width},{height}] "
        f"-p framerate:={framerate} -p pixel_format:=YUYV -p output_encoding:=rgb8"
    )


def sidescan_start_cmd(params: Optional[dict] = None) -> str:
    """Start SS450 via ros2 run so params work without rebuilding launch share."""
    p = params or {}
    speed = _clamp_int(p.get("speed_of_sound_mm"), 1482000, 1482000, 1500000)
    start_mm = _clamp_int(p.get("start_mm"), 0, 0, 5000)
    length_mm = _clamp_int(p.get("length_mm"), 5000, 0, 300000)
    msec = _clamp_int(p.get("msec_per_ping"), 0, 0, 10)
    pulse = _clamp_float(p.get("pulse_len_percent"), 0.002, 0.002, 0.004)
    filt = _clamp_float(p.get("filter_duration_percent"), 0.0015, 0.0015, 0.0016)
    gain = _clamp_int(p.get("gain_index"), -1, -1, 7)
    num_results = _clamp_int(p.get("num_results"), 600, 200, 1200)
    return (
        "ros2 run sidescan_ros2 sidescan_node --ros-args "
        "-p sensor_number:=450 "
        "-p port_ip_address:=192.168.194.92 -p port_port:=51200 "
        "-p starboard_ip_address:=192.168.194.93 -p starboard_port:=51200 "
        f"-p speed_of_sound_mm:={speed} -p start_mm:={start_mm} "
        f"-p length_mm:={length_mm} -p msec_per_ping:={msec} "
        f"-p pulse_len_percent:={pulse} -p filter_duration_percent:={filt} "
        f"-p gain_index:={gain} -p num_results:={num_results}"
    )


def frontscan_start_cmd(params: Optional[dict] = None) -> str:
    """Start FS450 via ros2 run so params work without rebuilding launch share."""
    p = params or {}
    speed = _clamp_int(p.get("speed_of_sound_mm"), 1482000, 1482000, 1500000)
    start_mm = _clamp_int(p.get("start_mm"), 0, 0, 5000)
    length_mm = _clamp_int(p.get("length_mm"), 5000, 0, 300000)
    msec = _clamp_int(p.get("msec_per_ping"), 0, 0, 10)
    pulse = _clamp_float(p.get("pulse_len_percent"), 0.002, 0.002, 0.004)
    filt = _clamp_float(p.get("filter_duration_percent"), 0.0015, 0.0015, 0.0016)
    gain = _clamp_int(p.get("gain_index"), -1, -1, 7)
    num_results = _clamp_int(p.get("num_results"), 600, 200, 1200)
    return (
        "ros2 run frontscan_ros2 frontscan_node --ros-args "
        "-p sensor_number:=450 "
        "-p ip_address:=192.168.194.90 -p sonar_port:=51200 "
        f"-p speed_of_sound_mm:={speed} -p start_mm:={start_mm} "
        f"-p length_mm:={length_mm} -p msec_per_ping:={msec} "
        f"-p pulse_len_percent:={pulse} -p filter_duration_percent:={filt} "
        f"-p gain_index:={gain} -p num_results:={num_results}"
    )


# Real process markers. Do not use the sensor id alone: start/status URLs and
# curl command lines contain that id and used to look like a running node.
STOP_PATTERNS: Dict[str, str] = {
    "dvl": "dvl_a50",
    # Match driver processes only — bare "sbg" also kills curl/HTTP paths containing /sbg/.
    "sbg": "sbg_device|sbg_driver|sbg_device_launch|sbg_device_mag|mag_calibration",
    "ping2": "ping1d_node",
    "ping360": "ping360.py",
    "frontcam": "video_device:=/dev/frontcam",
    "bottomcam": "video_device:=/dev/bottomcam",
    "modem": "modem_node",
    # Match the Mega bridge binary or `ros2 run arduino_ps arduino_ps`.
    # The installed child path is .../arduino_ps/arduino_ps, with a slash.
    "bar30_ps": "arduino_ps/arduino_ps|arduino_ps arduino_ps",
    "uno_light": "arduino_ps/uno_light|arduino_ps uno_light|uno_light.py",
    "sidescan": "sidescan_ros2|sidescan_node|sidescan.launch",
    "frontscan": "frontscan_node|frontscan_ros2",
}

# Udev symlink basenames required before On. None = no USB symlink gate
# (sidescan / frontscan / dvl require ethernet peers — see sensor_device_ready).
SENSOR_DEV_SYMLINKS: Dict[str, Optional[List[str]]] = {
    "dvl": None,
    "sbg": ["sbg"],
    "ping2": ["ping2"],
    "ping360": ["ping360"],
    "frontcam": ["frontcam"],
    "bottomcam": ["bottomcam"],
    "modem": ["modem"],
    "bar30_ps": ["arduino", "arduino_mega", "arduino_uno", "portenta"],
    "sidescan": None,
    "uno_light": ["arduino_uno"],
    "frontscan": None,
}

NOISE_RE = re.compile(
    r"pgrep|\bgrep\b|\bcurl\b|\bwget\b|bash -lc|bash -ic|bash -c|docker exec|"
    r"mav_sensor_agent|mav_vehicle_agent|/sensors/status/|/sensors/start/|sleep "
)

SYMLINK_RE = re.compile(r'SYMLINK\+="([^"]+)"')


def source_ros() -> None:
    cmd = (
        "bash -lc 'source /opt/ros/humble/setup.bash; "
        "source /home/mavlab/ros2_ws/install/setup.bash 2>/dev/null; "
        "source /workspaces/mavlab/code_ws/install/setup.bash 2>/dev/null; "
        "env -0'"
    )
    out = subprocess.check_output(cmd, shell=True)
    for entry in out.split(b"\0"):
        if not entry or b"=" not in entry:
            continue
        k, _, v = entry.partition(b"=")
        os.environ[k.decode("utf-8", "replace")] = v.decode("utf-8", "replace")


def _user_cmdlines() -> List[str]:
    """Live mavlab command lines, excluding probes and the agent itself."""
    try:
        out = subprocess.check_output(
            ["bash", "-lc", "pgrep -u mavlab -af . 2>/dev/null || true"],
            text=True,
            stderr=subprocess.DEVNULL,
        )
    except Exception:
        return []
    return [
        ln
        for ln in out.splitlines()
        if ln.strip() and not NOISE_RE.search(ln)
    ]


def _pgrep_lines(pattern: str) -> List[str]:
    return [ln for ln in _user_cmdlines() if re.search(pattern, ln)]


def _is_sbg_mag_cmdline(ln: str) -> bool:
    return "sbg_device_mag" in ln or "mag_calibration" in ln


def _is_sbg_normal_cmdline(ln: str) -> bool:
    """Normal Sensors-tab SBG driver — exclude mag-calib node."""
    if _is_sbg_mag_cmdline(ln):
        return False
    return (
        "sbg_device_launch" in ln
        or "sbg_device " in ln
        or "/sbg_device" in ln
        or "sbg_driver" in ln
    )


def _line_matches_sensor(sensor_id: str, ln: str) -> bool:
    if sensor_id in ("frontcam", "bottomcam"):
        # Only count a live v4l2_camera_node — not a shell wrapper whose cmdline
        # embeds the same strings (that caused green → red flicker after On).
        if "v4l2_camera_node" not in ln and "v4l2_camera " not in ln:
            return False
        device = STOP_PATTERNS[sensor_id]
        ns = "__ns:=/front" if sensor_id == "frontcam" else "__ns:=/bottom"
        return device in ln or ns in ln

    # Sensors SBG light = normal driver only. Mag-calib must not turn it green.
    if sensor_id == "sbg":
        return _is_sbg_normal_cmdline(ln)

    if sensor_id == "bar30_ps":
        if "uno_light" in ln:
            return False
        return "arduino_ps/arduino_ps" in ln or "arduino_ps arduino_ps" in ln

    pat = STOP_PATTERNS.get(sensor_id, sensor_id)
    return re.search(pat, ln) is not None


def running(sensor_id: str, cmdlines: Optional[List[str]] = None) -> bool:
    lines = _user_cmdlines() if cmdlines is None else cmdlines
    return any(_line_matches_sensor(sensor_id, ln) for ln in lines)


def sensor_status_map() -> Dict[str, bool]:
    """One process scan for the whole Sensors tab. Per-sensor scans made this poll miss the GUI timeout."""
    cmdlines = _user_cmdlines()
    return {sid: running(sid, cmdlines) for sid in SENSOR_IDS}


def sbg_mag_running() -> bool:
    return any(_is_sbg_mag_cmdline(ln) for ln in _pgrep_lines("sbg"))


def sensor_device_ready(sensor_id: str) -> bool:
    if sensor_id == "sidescan":
        # SS450 package needs both static sonar IPs reachable.
        return _ping_host("192.168.194.92") and _ping_host("192.168.194.93")
    if sensor_id == "frontscan":
        return _ping_host("192.168.194.90")
    if sensor_id == "dvl":
        return _ping_host("192.168.194.95")
    names = SENSOR_DEV_SYMLINKS.get(sensor_id)
    if names is None:
        return True
    return any(os.path.exists(f"/dev/{n}") for n in names)


def start_sensor(sensor_id: str, params: Optional[dict] = None) -> None:
    # Mag-calib holds /dev/sbg — stop it before starting the normal Sensors-tab driver.
    if sensor_id == "sbg" and sbg_mag_running():
        stop_sensor("sbg")
        time.sleep(1.0)
    already = running(sensor_id)
    if already:
        # Idempotent: never spawn a second process (cams used to double-start when
        # status briefly showed red / Activate All raced with On).
        if sensor_id == "dvl":
            # Still reset DR on On so in-water start gets a fresh power-on frame.
            result = dvl_command("reset")
            if not result.get("ok"):
                raise RuntimeError(result.get("stderr") or "dvl reset failed")
        return
    if not sensor_device_ready(sensor_id):
        if sensor_id == "sidescan":
            raise RuntimeError(
                "sidescan: SS450 inactive — both 192.168.194.92 and 192.168.194.93 must be up"
            )
        if sensor_id == "frontscan":
            raise RuntimeError("frontscan: FS450 inactive — 192.168.194.90 must be up")
        if sensor_id == "dvl":
            raise RuntimeError("dvl: DVL inactive — 192.168.194.95 must be up")
        names = SENSOR_DEV_SYMLINKS.get(sensor_id) or []
        need = ", ".join(f"/dev/{n}" for n in names)
        raise RuntimeError(f"{sensor_id}: device symlink not active ({need})")
    if sensor_id == "ping360":
        cmd = ping360_start_cmd(params)
    elif sensor_id == "ping2":
        cmd = ping2_start_cmd(params)
    elif sensor_id in ("frontcam", "bottomcam"):
        cmd = cam_start_cmd(sensor_id, params)
    elif sensor_id == "sidescan":
        cmd = sidescan_start_cmd(params)
    elif sensor_id == "frontscan":
        cmd = frontscan_start_cmd(params)
    else:
        cmd = START_CMDS[sensor_id]

    def _spawn() -> None:
        # Brief settle for USB cams without embedding `sleep` in the process cmdline
        # (that used to trip status probes and make the GUI flip On→Off).
        if sensor_id in ("frontcam", "bottomcam"):
            time.sleep(0.4)
        log_path = f"/tmp/mav_{sensor_id}.log"
        try:
            log_f = open(log_path, "ab", buffering=0)
        except Exception:
            log_f = subprocess.DEVNULL
        subprocess.Popen(
            cmd,
            shell=True,
            executable="/bin/bash",
            stdout=log_f,
            stderr=log_f,
            start_new_session=True,
            env=os.environ.copy(),
        )

    if sensor_id in ("frontcam", "bottomcam"):
        import threading

        threading.Thread(target=_spawn, daemon=True).start()
    else:
        _spawn()

    if sensor_id == "dvl":
        _dvl_reset_after_start()


def _dvl_reset_after_start() -> None:
    """Wait for the DVL ROS node, then reset dead reckoning (fresh local frame)."""
    for _ in range(30):
        if running("dvl"):
            break
        time.sleep(0.2)
    # TCP/JSON + subscriber settle before the reset command.
    time.sleep(1.5)
    result = dvl_command("reset")
    if not result.get("ok"):
        raise RuntimeError(result.get("stderr") or "dvl reset failed")


def _stop_match(sensor_id: str, ln: str) -> bool:
    # Stop may also clear a stuck camera wrapper or the mag-calib SBG node.
    if sensor_id in ("frontcam", "bottomcam"):
        return STOP_PATTERNS[sensor_id] in ln
    if sensor_id == "sbg":
        return _is_sbg_normal_cmdline(ln) or _is_sbg_mag_cmdline(ln)
    return _line_matches_sensor(sensor_id, ln)


def stop_sensor(sensor_id: str) -> None:
    pids: List[str] = []
    for ln in _user_cmdlines():
        if not _stop_match(sensor_id, ln):
            continue
        pid = ln.split(None, 1)[0]
        if pid.isdigit():
            pids.append(pid)
    if not pids:
        return
    subprocess.run(["kill", "-9", *pids], check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def run_ros_cmd(cmd: str, timeout_s: float = 30.0) -> Tuple[int, str, str]:
    """Run a one-shot ros2 command with the agent-sourced ROS env."""
    try:
        r = subprocess.run(
            cmd,
            shell=True,
            executable="/bin/bash",
            capture_output=True,
            text=True,
            timeout=timeout_s,
            env=os.environ.copy(),
        )
        return r.returncode, r.stdout or "", r.stderr or ""
    except subprocess.TimeoutExpired as e:
        out = (e.stdout or "") if isinstance(e.stdout, str) else ""
        err = (e.stderr or "") if isinstance(e.stderr, str) else f"timeout after {timeout_s}s"
        return 1, out, err


def _dvl_payload(command: str, parameter_name: str = "", parameter_value: str = "") -> str:
    n = parameter_name.replace("'", "")
    v = parameter_value.replace("'", "")
    return (
        f"{{command: {command}, parameter_name: '{n}', parameter_value: '{v}'}}"
    )


def dvl_command(kind: str) -> dict:
    if kind == "calibrate":
        command = "calibrate_gyro"
        timeout_s = 10.0
        expect_zero = False
    elif kind == "reset":
        command = "reset_dead_reckoning"
        timeout_s = 6.0
        expect_zero = True
    else:
        return {"ok": False, "code": 1, "stdout": "", "stderr": f"unknown dvl command: {kind}"}

    script = r'''
import json, math, sys, time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from dvl_msgs.msg import CommandResponse, ConfigCommand, DVLDR

command = sys.argv[1]
timeout_s = float(sys.argv[2])
expect_zero = sys.argv[3] == "1"
rclpy.init()
node = rclpy.create_node("mav_dvl_command")
state = {"resp": None, "pos": None}

def on_resp(msg):
    if state["resp"] is None and str(msg.response_to) == command:
        state["resp"] = msg

def on_pos(msg):
    state["pos"] = msg

node.create_subscription(CommandResponse, "/dvl/command/response", on_resp, qos_profile_sensor_data)
node.create_subscription(DVLDR, "/dvl/position", on_pos, qos_profile_sensor_data)
pub = node.create_publisher(ConfigCommand, "/dvl/config/command", qos_profile_sensor_data)

match_deadline = time.time() + 2.5
while time.time() < match_deadline and pub.get_subscription_count() < 1:
    rclpy.spin_once(node, timeout_sec=0.05)
if pub.get_subscription_count() < 1:
    print(json.dumps({"ok": False, "error": "DVL driver is not subscribed to /dvl/config/command"}))
    raise SystemExit(1)

msg = ConfigCommand()
msg.command = command
msg.parameter_name = ""
msg.parameter_value = ""
pub.publish(msg)
sent_at = time.time()
resent = False
end = sent_at + timeout_s
while time.time() < end and state["resp"] is None:
    rclpy.spin_once(node, timeout_sec=0.05)
    if not resent and time.time() - sent_at > 1.0:
        pub.publish(msg)
        resent = True

if state["resp"] is None:
    print(json.dumps({"ok": False, "error": "no /dvl/command/response for " + command}))
    raise SystemExit(1)

resp = state["resp"]
result = {
    "ok": bool(resp.success),
    "response_to": str(resp.response_to),
    "success": bool(resp.success),
}
if not resp.success:
    result["error"] = "DVL rejected " + command
    print(json.dumps(result))
    raise SystemExit(1)

if expect_zero:
    # Ignore the sample already in hand. Only a report published after the
    # reset response shows that dead reckoning actually restarted.
    state["pos"] = None
    best = None
    zero_deadline = time.time() + 1.5
    while time.time() < zero_deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if state["pos"] is None:
            continue
        p = state["pos"].position
        sample = (float(p.x), float(p.y), float(p.z))
        if best is None or (abs(sample[0]) + abs(sample[1]) + abs(sample[2])) < (abs(best[0]) + abs(best[1]) + abs(best[2])):
            best = sample
        if abs(sample[0]) < 0.30 and abs(sample[1]) < 0.30 and abs(sample[2]) < 0.30:
            best = sample
            break
    result["position"] = None if best is None else {"x": best[0], "y": best[1], "z": best[2]}
    if best is None or abs(best[0]) >= 0.30 or abs(best[1]) >= 0.30 or abs(best[2]) >= 0.30:
        result["ok"] = False
        result["error"] = "DVL position did not return near zero after reset"
        print(json.dumps(result))
        raise SystemExit(1)

print(json.dumps(result))
'''
    try:
        proc = subprocess.run(
            ["python3", "-c", script, command, str(timeout_s), "1" if expect_zero else "0"],
            capture_output=True,
            text=True,
            timeout=timeout_s + 6.0,
            env=os.environ.copy(),
        )
    except subprocess.TimeoutExpired:
        return {
            "ok": False,
            "code": 1,
            "stdout": "",
            "stderr": f"DVL {command} timed out",
            "via": "vehicle-agent",
        }
    out = (proc.stdout or "").strip()
    err = (proc.stderr or "").strip()
    parsed = {}
    if out:
        try:
            parsed = json.loads(out.splitlines()[-1])
        except Exception:
            parsed = {}
    ok = proc.returncode == 0 and bool(parsed.get("ok"))
    detail = parsed.get("error") or err or out or f"DVL {command} failed"
    return {
        "ok": ok,
        "code": 0 if ok else 1,
        "stdout": out,
        "stderr": "" if ok else detail,
        "response": parsed,
        "via": "vehicle-agent",
    }


def dvl_config(body: dict) -> dict:
    entries: List[Tuple[str, str]] = []
    if "speed_of_sound" in body and body["speed_of_sound"] is not None:
        entries.append(("speed_of_sound", str(int(body["speed_of_sound"]))))
    if "acoustic_enabled" in body and body["acoustic_enabled"] is not None:
        entries.append(("acoustic_enabled", "true" if body["acoustic_enabled"] else "false"))
    if "dark_mode_enabled" in body and body["dark_mode_enabled"] is not None:
        entries.append(("dark_mode_enabled", "true" if body["dark_mode_enabled"] else "false"))
    if "mounting_rotation_offset" in body and body["mounting_rotation_offset"] is not None:
        entries.append(("mounting_rotation_offset", str(body["mounting_rotation_offset"])))
    if "range_mode" in body and body["range_mode"] is not None:
        entries.append(("range_mode", str(body["range_mode"]).strip() or "auto"))
    if not entries:
        return {
            "ok": False,
            "code": 1,
            "stdout": "",
            "stderr": "no config fields provided",
            "applied": [],
            "via": "vehicle-agent",
        }
    outs: List[str] = []
    errs: List[str] = []
    applied: List[str] = []
    for name, value in entries:
        payload = _dvl_payload("set_config", name, value).replace('"', '\\"')
        code, out, err = run_ros_cmd(
            f'ros2 topic pub --once /dvl/config/command dvl_msgs/msg/ConfigCommand "{payload}"',
            timeout_s=15.0,
        )
        outs.append(out)
        if err:
            errs.append(err)
        if code != 0:
            return {
                "ok": False,
                "code": code,
                "stdout": "\n".join(outs),
                "stderr": "\n".join(errs) or f"failed on {name}",
                "applied": applied,
                "via": "vehicle-agent",
            }
        applied.append(name)
        time.sleep(0.15)
    return {
        "ok": True,
        "code": 0,
        "stdout": "\n".join(outs),
        "stderr": "\n".join(errs),
        "applied": applied,
        "via": "vehicle-agent",
    }


def _parse_trigger(stdout: str, stderr: str) -> Tuple[bool, str]:
    text = f"{stdout}\n{stderr}"
    m_ok = re.search(r"success\s*=\s*(True|False|true|false)", text, re.I)
    m_msg = re.search(r"message\s*=\s*'([^']*)'", text)
    success = bool(m_ok and m_ok.group(1).lower() == "true") if m_ok else ("success=True" in text)
    message = m_msg.group(1) if m_msg else text.strip()[:500]
    return success, message


def sbg_mag_prepare() -> dict:
    # Same status as Sensors tab — normal SBG driver only (mag node excluded).
    if running("sbg"):
        msg = (
            "SBG ROS2 driver is On (Sensors tab). "
            "Turn SBG Off first, then press PREPARE again."
        )
        return {
            "ok": False,
            "code": 1,
            "stdout": "",
            "stderr": msg,
            "success": False,
            "message": msg,
            "magRunning": sbg_mag_running(),
            "via": "vehicle-agent",
        }
    if sbg_mag_running():
        return {
            "ok": True,
            "code": 0,
            "stdout": "",
            "stderr": "",
            "success": True,
            "message": "Mag-calib node already running. Proceed with START CALIBRATION.",
            "magRunning": True,
            "via": "vehicle-agent",
        }
    log_path = "/tmp/mav_sbg_mag.log"
    try:
        open(log_path, "wb").close()
        log_f = open(log_path, "ab", buffering=0)
    except Exception:
        log_f = subprocess.DEVNULL
    # CWD = AUV_DIR so mag_calib_*.txt from the driver lands in a known place.
    subprocess.Popen(
        "ros2 launch sbg_driver sbg_device_mag_calibration_launch.py",
        shell=True,
        executable="/bin/bash",
        stdout=log_f,
        stderr=log_f,
        start_new_session=True,
        cwd=AUV_DIR,
        env=os.environ.copy(),
    )
    time.sleep(2.5)
    mag_ok = sbg_mag_running()
    return {
        "ok": mag_ok,
        "code": 0 if mag_ok else 1,
        "stdout": "",
        "stderr": "" if mag_ok else "sbg_device_mag did not stay running",
        "success": mag_ok,
        "message": (
            "Started sbg_device_mag (2D calib, /dev/sbg). Proceed with START CALIBRATION."
            if mag_ok
            else "Failed to start sbg_device_mag — check /tmp/mav_sbg_mag.log on the vehicle."
        ),
        "magRunning": mag_ok,
        "via": "vehicle-agent",
    }


def _sbg_mag_log_tail(max_chars: int = 6000) -> str:
    path = "/tmp/mav_sbg_mag.log"
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            text = f.read()
    except OSError:
        return ""
    if len(text) > max_chars:
        text = text[-max_chars:]
    lines = [
        ln
        for ln in text.splitlines()
        if "Mag Calib" in ln
        or "Quality" in ln
        or "Confidence" in ln
        or "=======" in ln
        or "Used points" in ln
        or "[Before]" in ln
        or "[After]" in ln
        or "[Accuracy]" in ln
    ]
    if lines:
        return "\n".join(lines[-60:])
    return text.strip()


def _latest_mag_calib_report() -> str:
    """Read newest mag_calib_*.txt written by sbg_device_mag on FINISH."""
    candidates: List[Tuple[float, str]] = []
    roots = [AUV_DIR, "/tmp", os.getcwd(), "/workspaces/mavlab"]
    seen = set()
    for root in roots:
        if not root or root in seen:
            continue
        seen.add(root)
        try:
            for name in os.listdir(root):
                if not (name.startswith("mag_calib_") and name.endswith(".txt")):
                    continue
                path = os.path.join(root, name)
                try:
                    candidates.append((os.path.getmtime(path), path))
                except OSError:
                    continue
        except OSError:
            continue
    if not candidates:
        return _sbg_mag_log_tail()
    candidates.sort()
    path = candidates[-1][1]
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            body = f.read().strip()
        return f"{body}\n\n(report file: {path})" if body else _sbg_mag_log_tail()
    except OSError:
        return _sbg_mag_log_tail()


def sbg_mag_service(which: str) -> dict:
    if which not in ("mag_calibration", "mag_calibration_save"):
        return {
            "ok": False,
            "code": 1,
            "stdout": "",
            "stderr": f"unknown sbg service: {which}",
            "success": False,
            "message": f"unknown sbg service: {which}",
            "via": "vehicle-agent",
        }
    code, out, err = run_ros_cmd(
        f"ros2 service call /sbg/{which} std_srvs/srv/Trigger",
        timeout_s=40.0,
    )
    success, message = _parse_trigger(out, err)
    report = ""
    # FINISH computes results and writes mag_calib_*.txt — surface that as the on-tab report.
    if which == "mag_calibration" and success and "finished" in message.lower():
        time.sleep(0.4)  # allow file flush
        report = _latest_mag_calib_report()
    elif which == "mag_calibration_save" and success:
        report = _latest_mag_calib_report()
    ok = code == 0 and success
    return {
        "ok": ok,
        "code": 0 if ok else (code if code != 0 else 1),
        "stdout": out,
        "stderr": err,
        "success": success,
        "message": message,
        "report": report,
        "via": "vehicle-agent",
    }


def sbg_mag_restore() -> dict:
    stop_sensor("sbg")  # kills normal + mag (pkill -f sbg)
    time.sleep(1.0)
    start_sensor("sbg")
    return {
        "ok": True,
        "code": 0,
        "stdout": "",
        "stderr": "",
        "success": True,
        "message": "Mag node stopped; normal SBG driver started via vehicle agent.",
        "magRunning": False,
        "via": "vehicle-agent",
    }


def sbg_mag_status() -> dict:
    return {
        "ok": True,
        "code": 0,
        "normalSbgRunning": running("sbg"),
        "magRunning": sbg_mag_running(),
        "via": "vehicle-agent",
    }


def activate_all() -> None:
    for sid in SENSOR_IDS:
        if running(sid) or not sensor_device_ready(sid):
            continue
        try:
            start_sensor(sid)
        except RuntimeError:
            continue


def deactivate_all() -> None:
    for sid in SENSOR_IDS:
        if running(sid):
            stop_sensor(sid)


def list_usb_devices() -> List[str]:
    """Same output as repo usb_devices.sh — prefer host udev via nsenter.

    Inside the privileged agent container, `udevadm` often lacks ID_SERIAL. mavlab can
    `sudo -n nsenter` into PID 1 (same view as SSH → ./usb_devices.sh).
    """
    script = os.path.join(AUV_DIR, "usb_devices.sh")
    if not os.path.isfile(script):
        raise FileNotFoundError(f"missing {script}")
    with open(script, "r", encoding="utf-8", errors="replace") as f:
        script_body = f.read()

    attempts: List[tuple] = []
    nsenter = "/usr/bin/nsenter" if os.path.exists("/usr/bin/nsenter") else "/nsenter"
    if os.path.exists(nsenter):
        attempts.append(
            (
                ["sudo", "-n", nsenter, "-t", "1", "-m", "-u", "-i", "-n", "--", "bash", "-s"],
                script_body,
            )
        )
        attempts.append(
            (
                [nsenter, "-t", "1", "-m", "-u", "-i", "-n", "--", "bash", "-s"],
                script_body,
            )
        )
    attempts.append((["bash", script], None))

    last_err = "usb_devices.sh failed"
    for cmd, stdin in attempts:
        try:
            r = subprocess.run(
                cmd,
                input=stdin,
                cwd=AUV_DIR if stdin is None else None,
                capture_output=True,
                text=True,
                timeout=12,
                check=False,
            )
        except FileNotFoundError:
            continue
        except Exception as e:
            last_err = str(e)
            continue
        lines = [ln.strip() for ln in r.stdout.splitlines() if ln.strip()]
        if r.returncode == 0 and lines:
            return lines
        if r.returncode == 0 and stdin is None:
            # Local script can succeed with empty ID_SERIAL filter — keep trying better paths.
            last_err = "no devices (local udev incomplete?)"
            continue
        if r.returncode == 0:
            return lines
        last_err = (r.stderr or r.stdout or last_err).strip()
    # Last resort: local empty list is still a valid answer if nothing is plugged in.
    try:
        r = subprocess.run(
            ["bash", script],
            cwd=AUV_DIR,
            capture_output=True,
            text=True,
            timeout=12,
            check=False,
        )
        if r.returncode == 0:
            return [ln.strip() for ln in r.stdout.splitlines() if ln.strip()]
    except Exception as e:
        last_err = str(e)
    raise RuntimeError(last_err)


def udev_mappings() -> List[dict]:
    """Match MAV-GUI backend udevMapRemoteScript output shape."""
    rules_file = os.path.join(AUV_DIR, "99-usb-serial.rules")
    names: List[str] = []
    if os.path.isfile(rules_file):
        with open(rules_file, "r", encoding="utf-8", errors="replace") as f:
            for line in f:
                m = SYMLINK_RE.search(line)
                if m:
                    names.append(m.group(1))
    mappings: List[dict] = []
    for name in names:
        path = f"/dev/{name}"
        if os.path.exists(path):
            real: Optional[str] = None
            try:
                real = os.path.realpath(path)
            except OSError:
                real = None
            mappings.append(
                {
                    "symlink": path,
                    "realDevice": real,
                    "status": "active",
                }
            )
        else:
            mappings.append(
                {
                    "symlink": path,
                    "realDevice": None,
                    "status": "not_found",
                }
            )
    return mappings


# Static LAN peers for Sensors that are not USB/udev (ping from vehicle).
ETHERNET_DEVICES = [
    {
        "id": "ss450",
        "label": "SS450",
        "endpoints": [
            {"name": "sonar_a", "host": "192.168.194.92"},
            {"name": "sonar_b", "host": "192.168.194.93"},
        ],
    },
    {
        "id": "dvl",
        "label": "DVL",
        "endpoints": [
            {"name": "dvl", "host": "192.168.194.95"},
        ],
    },
    {
        "id": "fs450",
        "label": "FS450",
        "endpoints": [
            {"name": "fs450", "host": "192.168.194.90"},
        ],
    },
    {
        "id": "ugps",
        "label": "UGPS",
        "endpoints": [
            {"name": "ugps", "host": "192.168.194.94"},
        ],
    },
]


def _ping_host(host: str, timeout_s: float = 1.5) -> bool:
    """ICMP reachability from the vehicle.

    The agent image has no `ping` — enter the host mount+net namespaces to use
    /usr/bin/ping (same trick as USB listing).
    """
    wait = str(max(1, int(timeout_s)))
    ping_args = ["-c", "1", "-W", wait, host]
    attempts: List[List[str]] = [
        ["ping", *ping_args],
        ["/usr/bin/ping", *ping_args],
    ]
    nsenter = "/usr/bin/nsenter" if os.path.exists("/usr/bin/nsenter") else "/nsenter"
    if os.path.exists(nsenter):
        host_ping = [nsenter, "-t", "1", "-m", "-n", "--", "/usr/bin/ping", *ping_args]
        attempts.append(["sudo", "-n", *host_ping])
        attempts.append(host_ping)
    for cmd in attempts:
        try:
            r = subprocess.run(
                cmd,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=timeout_s + 1.0,
                check=False,
            )
            if r.returncode == 0:
                return True
        except Exception:
            continue
    return False


def ethernet_devices() -> List[dict]:
    """ACTIVE/INACTIVE for DVL + SS450 + FS450 + UGPS static IPs."""
    import concurrent.futures

    hosts: List[str] = []
    for dev in ETHERNET_DEVICES:
        for ep in dev["endpoints"]:
            hosts.append(ep["host"])
    reach: Dict[str, bool] = {}
    with concurrent.futures.ThreadPoolExecutor(max_workers=len(hosts) or 1) as pool:
        futs = {pool.submit(_ping_host, h): h for h in hosts}
        for fut in concurrent.futures.as_completed(futs):
            reach[futs[fut]] = bool(fut.result())

    out: List[dict] = []
    for dev in ETHERNET_DEVICES:
        endpoints = []
        for ep in dev["endpoints"]:
            ok = reach.get(ep["host"], False)
            endpoints.append(
                {
                    "name": ep["name"],
                    "host": ep["host"],
                    "status": "active" if ok else "inactive",
                }
            )
        ups = sum(1 for e in endpoints if e["status"] == "active")
        if ups == len(endpoints) and ups > 0:
            status = "active"
        elif ups == 0:
            status = "inactive"
        else:
            status = "partial"
        out.append(
            {
                "id": dev["id"],
                "label": dev["label"],
                "status": status,
                "endpoints": endpoints,
            }
        )
    return out


def _nsenter_bash_cmds() -> List[List[str]]:
    nsenter = "/usr/bin/nsenter" if os.path.exists("/usr/bin/nsenter") else "/nsenter"
    if not os.path.exists(nsenter):
        return []
    return [
        ["sudo", "-n", nsenter, "-t", "1", "-m", "-u", "-i", "-n", "--", "bash", "-s"],
        [nsenter, "-t", "1", "-m", "-u", "-i", "-n", "--", "bash", "-s"],
    ]


def run_on_host(script: str, timeout: float = 30) -> Tuple[int, str, str]:
    """Run a bash script in the host namespaces (must affect host /etc/udev, not the container)."""
    last_err = "nsenter unavailable"
    for cmd in _nsenter_bash_cmds():
        try:
            r = subprocess.run(
                cmd,
                input=script,
                capture_output=True,
                text=True,
                timeout=timeout,
                check=False,
            )
        except FileNotFoundError:
            continue
        except Exception as e:
            last_err = str(e)
            continue
        if r.returncode == 0:
            return 0, r.stdout or "", r.stderr or ""
        last_err = (r.stderr or r.stdout or f"exit {r.returncode}").strip()
    raise RuntimeError(last_err)


def apply_udev_rules() -> str:
    """Install repo 99-usb-serial.rules on the Jetson host and reload udev."""

    rules_path = os.path.join(AUV_DIR, "99-usb-serial.rules")
    if not os.path.isfile(rules_path):
        raise FileNotFoundError(f"missing {rules_path}")
    raw = open(rules_path, "rb").read()
    b64 = base64.b64encode(raw).decode("ascii")
    host_script = (
        "set -euo pipefail\n"
        f"printf '%s' '{b64}' | base64 -d > /etc/udev/rules.d/99-usb-serial.rules\n"
        "udevadm control --reload-rules\n"
        "udevadm trigger\n"
        "echo 'udev rules applied'\n"
    )
    code, stdout, stderr = run_on_host(host_script, timeout=25)
    if code != 0:
        raise RuntimeError(stderr or stdout or "udev apply failed")
    # Symlinks can appear a moment after trigger; wait so the returned map is settled.
    time.sleep(0.9)
    return (stdout or "").strip() or "udev rules applied"


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt: str, *args) -> None:
        pass

    def _json(self, code: int, obj: dict) -> None:
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def do_OPTIONS(self) -> None:
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET,POST,PUT,DELETE,OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "*")
        self.end_headers()

    def do_GET(self) -> None:
        path = urlparse(self.path).path
        if path == "/health":
            self._json(200, {"ok": True, "service": "mav_vehicle_agent"})
            return
        if path == "/sensors/status":
            self._json(200, {"status": sensor_status_map()})
            return
        m = re.match(r"^/sensors/status/([a-z0-9_]+)$", path)
        if m:
            sid = m.group(1)
            if sid not in START_CMDS:
                self._json(400, {"error": "unknown sensor id"})
                return
            self._json(200, {"id": sid, "running": running(sid)})
            return
        if path == "/devices/usb":
            try:
                devices = list_usb_devices()
                self._json(200, {"ok": True, "code": 0, "devices": devices, "via": "vehicle-agent"})
            except Exception as e:
                self._json(500, {"ok": False, "code": 1, "error": str(e), "devices": []})
            return
        if path == "/devices/udev-map":
            try:
                mappings = udev_mappings()
                self._json(
                    200,
                    {"ok": True, "code": 0, "mappings": mappings, "via": "vehicle-agent"},
                )
            except Exception as e:
                self._json(500, {"ok": False, "code": 1, "error": str(e), "mappings": []})
            return
        if path == "/devices/ethernet":
            try:
                devices = ethernet_devices()
                self._json(
                    200,
                    {"ok": True, "code": 0, "devices": devices, "via": "vehicle-agent"},
                )
            except Exception as e:
                self._json(500, {"ok": False, "code": 1, "error": str(e), "devices": []})
            return
        if path == "/sbg/mag/status":
            self._json(200, sbg_mag_status())
            return
        handled = stacks.handle_get(path)
        if handled is not None:
            code, obj = handled
            self._json(code, obj)
            return
        self._json(404, {"error": "not found"})

    def do_POST(self) -> None:
        path = urlparse(self.path).path
        if path == "/sensors/activate":
            activate_all()
            self._json(200, {"ok": True, "action": "activate"})
            return
        if path == "/sensors/deactivate":
            deactivate_all()
            self._json(200, {"ok": True, "action": "deactivate"})
            return
        if path == "/devices/udev":
            try:
                stdout = apply_udev_rules()
                self._json(
                    200,
                    {
                        "ok": True,
                        "code": 0,
                        "stdout": stdout,
                        "stderr": "",
                        "mappings": udev_mappings(),
                        "via": "vehicle-agent",
                    },
                )
            except Exception as e:
                self._json(
                    500,
                    {
                        "ok": False,
                        "code": 1,
                        "error": str(e),
                        "stdout": "",
                        "stderr": str(e),
                        "mappings": [],
                    },
                )
            return
        m = re.match(r"^/sensors/(start|stop)/([a-z0-9_]+)$", path)
        if m:
            action, sid = m.group(1), m.group(2)
            if sid not in START_CMDS:
                self._json(400, {"error": "unknown sensor id"})
                return
            body: dict = {}
            if action == "start":
                length = int(self.headers.get("Content-Length", "0") or "0")
                raw = self.rfile.read(length) if length > 0 else b"{}"
                try:
                    parsed = json.loads(raw.decode("utf-8") or "{}")
                    if isinstance(parsed, dict):
                        body = parsed
                except Exception:
                    body = {}
            try:
                if action == "start":
                    start_sensor(sid, body)
                else:
                    stop_sensor(sid)
                self._json(200, {"ok": True, "code": 0, "id": sid, "action": action, "via": "agent"})
            except RuntimeError as e:
                self._json(
                    409,
                    {
                        "ok": False,
                        "code": 1,
                        "id": sid,
                        "action": action,
                        "error": str(e),
                        "stdout": "",
                        "stderr": str(e),
                        "via": "agent",
                    },
                )
            except Exception as e:
                self._json(500, {"ok": False, "code": 1, "error": str(e)})
            return

        length = int(self.headers.get("Content-Length", "0") or "0")
        raw = self.rfile.read(length) if length > 0 else b"{}"
        try:
            body = json.loads(raw.decode("utf-8") or "{}")
        except Exception:
            body = {}
        if not isinstance(body, dict):
            body = {}

        if path == "/dvl/calibrate":
            result = dvl_command("calibrate")
            self._json(200 if result.get("ok") else 500, result)
            return
        if path == "/dvl/reset":
            result = dvl_command("reset")
            self._json(200 if result.get("ok") else 500, result)
            return
        if path == "/dvl/config":
            result = dvl_config(body)
            self._json(200 if result.get("ok") else 400, result)
            return
        if path == "/sbg/mag/prepare":
            try:
                result = sbg_mag_prepare()
                self._json(200, result)
            except Exception as e:
                self._json(500, {"ok": False, "code": 1, "success": False, "message": str(e), "stderr": str(e)})
            return
        if path == "/sbg/mag/start":
            result = sbg_mag_service("mag_calibration")
            self._json(200 if result.get("ok") else 500, result)
            return
        if path == "/sbg/mag/finish":
            result = sbg_mag_service("mag_calibration")
            self._json(200 if result.get("ok") else 500, result)
            return
        if path == "/sbg/mag/save":
            result = sbg_mag_service("mag_calibration_save")
            self._json(200 if result.get("ok") else 500, result)
            return
        if path == "/sbg/mag/restore":
            try:
                result = sbg_mag_restore()
                self._json(200, result)
            except Exception as e:
                self._json(500, {"ok": False, "code": 1, "success": False, "message": str(e), "stderr": str(e)})
            return

        handled = stacks.handle_post(path, body)
        if handled is not None:
            code, obj = handled
            self._json(code, obj)
            return
        self._json(404, {"error": "not found"})

    def do_PUT(self) -> None:
        path = urlparse(self.path).path
        length = int(self.headers.get("Content-Length", "0") or "0")
        raw = self.rfile.read(length) if length > 0 else b"{}"
        try:
            body = json.loads(raw.decode("utf-8") or "{}")
        except Exception:
            body = {}
        handled = stacks.handle_put(path, body if isinstance(body, dict) else {})
        if handled is not None:
            code, obj = handled
            self._json(code, obj)
            return
        self._json(404, {"error": "not found"})

    def do_DELETE(self) -> None:
        path = urlparse(self.path).path
        handled = stacks.handle_delete(path)
        if handled is not None:
            code, obj = handled
            self._json(code, obj)
            return
        self._json(404, {"error": "not found"})


def main() -> None:
    print("[mav-vehicle-agent] sourcing ROS once…", flush=True)
    source_ros()
    print(f"[mav-vehicle-agent] listening on 0.0.0.0:{PORT} (auv={AUV_DIR})", flush=True)
    ThreadingHTTPServer.allow_reuse_address = True
    httpd = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)

    def _shutdown(*_args: object) -> None:
        threading_shutdown = getattr(httpd, "shutdown", None)
        if callable(threading_shutdown):
            import threading

            threading.Thread(target=httpd.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, _shutdown)
    signal.signal(signal.SIGINT, _shutdown)
    httpd.serve_forever()


if __name__ == "__main__":
    main()
