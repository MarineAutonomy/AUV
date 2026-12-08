#!/usr/bin/env python3
"""Minimal in-container sensor agent for A/B timing vs SSH+docker exec.

Run INSIDE auv (host network): python3 /tmp/mav_sensor_agent.py
"""
from __future__ import annotations

import json
import os
import re
import signal
import subprocess
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PORT = int(os.environ.get("MAV_AGENT_PORT", "9123"))

# Same commands MAV-GUI uses (no sros2 — env sourced once at agent start).
START_CMDS = {
    "sbg": "ros2 launch sbg_driver sbg_device_launch.py",
    "dvl": "ros2 launch dvl_a50 dvl_a50.launch.py ip_address:=192.168.194.95",
}

STOP_PATTERNS = {
    "sbg": "sbg",
    "dvl": "dvl",
}

DETECT_PATTERNS = STOP_PATTERNS


def source_ros() -> None:
    # Load env into this process so children inherit it (one-time cost).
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


def running(sensor_id: str) -> bool:
    pat = DETECT_PATTERNS.get(sensor_id, sensor_id)
    try:
        out = subprocess.check_output(
            ["bash", "-lc", f"pgrep -u mavlab -af {pat!r} || true"],
            text=True,
            stderr=subprocess.DEVNULL,
        )
    except Exception:
        return False
    lines = [
        ln
        for ln in out.splitlines()
        if ln.strip()
        and not re.search(r"pgrep|bash -lc|bash -ic|docker exec|mav_sensor_agent", ln)
    ]
    return len(lines) > 0


def start_sensor(sensor_id: str) -> None:
    cmd = START_CMDS.get(sensor_id)
    if not cmd:
        raise KeyError(sensor_id)
    # Detached; same idea as docker exec -d.
    subprocess.Popen(
        ["bash", "-lc", cmd],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
    )


def stop_sensor(sensor_id: str) -> None:
    pat = STOP_PATTERNS.get(sensor_id, sensor_id)
    subprocess.run(
        ["bash", "-lc", f"pkill -u mavlab -9 -f {pat!r} >/dev/null 2>&1 || true"],
        check=False,
    )


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt: str, *args) -> None:  # quieter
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
        self.send_header("Access-Control-Allow-Methods", "GET,POST,OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "*")
        self.end_headers()

    def do_GET(self) -> None:
        if self.path == "/health":
            self._json(200, {"ok": True})
            return
        if self.path == "/sensors/status":
            status = {sid: running(sid) for sid in DETECT_PATTERNS}
            self._json(200, {"status": status})
            return
        m = re.match(r"^/sensors/status/([a-z0-9_]+)$", self.path)
        if m:
            sid = m.group(1)
            self._json(200, {"id": sid, "running": running(sid)})
            return
        self._json(404, {"error": "not found"})

    def do_POST(self) -> None:
        m = re.match(r"^/sensors/(start|stop)/([a-z0-9_]+)$", self.path)
        if not m:
            self._json(404, {"error": "not found"})
            return
        action, sid = m.group(1), m.group(2)
        if sid not in START_CMDS:
            self._json(400, {"error": "unknown sensor"})
            return
        try:
            if action == "start":
                start_sensor(sid)
            else:
                stop_sensor(sid)
            self._json(200, {"ok": True, "id": sid, "action": action})
        except Exception as e:
            self._json(500, {"ok": False, "error": str(e)})


def main() -> None:
    print(f"[mav-agent] sourcing ROS once…", flush=True)
    source_ros()
    print(f"[mav-agent] listening on 0.0.0.0:{PORT}", flush=True)
    httpd = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    signal.signal(signal.SIGTERM, lambda *_: httpd.shutdown())
    httpd.serve_forever()


if __name__ == "__main__":
    main()
