#!/usr/bin/env python3
"""Compare teleop transport RTT: rosbridge (browser-like) vs DDS (current joy path).

Starts a ping→pong relay on the Jetson, then measures RTT from this PC:
  1) WebSocket → Jetson :9090 (same path keyboard / proposed browser gamepad would use)
  2) CycloneDDS from auv_gs container (same path Xbox joy uses today)

Usage:
  cd MAV-GUI/backend && python3 scripts/bench_joy_transport.py
"""
from __future__ import annotations

import json
import os
import statistics
import subprocess
import sys
import time
from typing import List, Optional, Tuple

try:
    import websocket  # websocket-client
except ImportError:
    print("Installing websocket-client…")
    subprocess.check_call([sys.executable, "-m", "pip", "install", "-q", "websocket-client"])
    import websocket

JETSON = os.environ.get("JETSON_HOST", "192.168.194.10")
SSH_USER = os.environ.get("JETSON_USER", "timi")
SSH_PASS = os.environ.get("JETSON_PASSWORD", "password")
ROSBRIDGE_URL = os.environ.get("ROSBRIDGE_URL", f"ws://{JETSON}:9090")
N = int(os.environ.get("BENCH_N", "40"))
WARMUP = int(os.environ.get("BENCH_WARMUP", "5"))
DOCKER_GS = os.environ.get("AUV_GS_NAME", "auv_gs")


def ssh(cmd: str, timeout: int = 30) -> Tuple[int, str, str]:
    full = [
        "sshpass",
        "-p",
        SSH_PASS,
        "ssh",
        "-o",
        "StrictHostKeyChecking=no",
        "-o",
        "ConnectTimeout=8",
        f"{SSH_USER}@{JETSON}",
        cmd,
    ]
    p = subprocess.run(full, capture_output=True, text=True, timeout=timeout)
    return p.returncode, p.stdout, p.stderr


def start_relay() -> None:
    # Copy + run relay inside auv (ROS already in bashrc / image)
    script = open(
        os.path.join(os.path.dirname(__file__), "latency_relay.py"), "r", encoding="utf-8"
    ).read()
    b64 = subprocess.check_output(["base64", "-w0"], input=script.encode()).decode()
    ssh(
        "docker exec -u mavlab auv bash -lc "
        f"'pkill -f mav_gui_latency_relay >/dev/null 2>&1 || true; "
        f"echo {b64} | base64 -d > /tmp/mav_gui_latency_relay.py'"
    )
    # Detached
    ssh(
        "docker exec -d -u mavlab auv bash -ic "
        "'python3 /tmp/mav_gui_latency_relay.py > /tmp/mav_gui_latency_relay.log 2>&1'"
    )
    time.sleep(2.5)
    code, out, err = ssh(
        "docker exec -u mavlab auv bash -lc "
        "'pgrep -af mav_gui_latency_relay | grep -v pgrep || true; "
        "tail -5 /tmp/mav_gui_latency_relay.log 2>/dev/null || true'"
    )
    print("--- relay on Jetson ---")
    print(out or err)
    if "mav_gui_latency_relay" not in (out or ""):
        raise RuntimeError("latency relay failed to start on Jetson")


def stop_relay() -> None:
    ssh(
        "docker exec -u mavlab auv bash -lc "
        "'pkill -f mav_gui_latency_relay >/dev/null 2>&1 || true'"
    )


def summarize(name: str, samples_ms: List[float]) -> None:
    if not samples_ms:
        print(f"{name}: NO SAMPLES")
        return
    samples_ms = sorted(samples_ms)
    p50 = statistics.median(samples_ms)
    p95 = samples_ms[min(len(samples_ms) - 1, int(len(samples_ms) * 0.95))]
    print(
        f"{name}: n={len(samples_ms)}  "
        f"avg={statistics.mean(samples_ms):.2f} ms  "
        f"p50={p50:.2f} ms  p95={p95:.2f} ms  "
        f"min={min(samples_ms):.2f}  max={max(samples_ms):.2f}"
    )


def bench_rosbridge() -> List[float]:
    """Browser-like path: WS publish ping, WS receive pong."""
    ws = websocket.create_connection(ROSBRIDGE_URL, timeout=5)
    ws.settimeout(2.0)
    ws.send(
        json.dumps(
            {
                "op": "subscribe",
                "topic": "/mav_gui/latency_pong",
                "type": "std_msgs/msg/Int32",
            }
        )
    )
    ws.send(
        json.dumps(
            {
                "op": "advertise",
                "topic": "/mav_gui/latency_ping",
                "type": "std_msgs/msg/Int32",
            }
        )
    )
    time.sleep(0.4)

    pending: dict[int, float] = {}
    samples: List[float] = []
    seq = 0
    deadline_all = time.time() + 30

    def pump(timeout: float) -> None:
        nonlocal samples
        end = time.time() + timeout
        while time.time() < end:
            try:
                ws.settimeout(max(0.05, end - time.time()))
                raw = ws.recv()
            except Exception:
                break
            try:
                msg = json.loads(raw)
            except Exception:
                continue
            if msg.get("op") != "publish" or msg.get("topic") != "/mav_gui/latency_pong":
                continue
            data = msg.get("msg", {}).get("data")
            if data is None:
                continue
            t0 = pending.pop(int(data), None)
            if t0 is None:
                continue
            samples.append((time.perf_counter() - t0) * 1000.0)

    # warmup + measure
    total = WARMUP + N
    while seq < total and time.time() < deadline_all:
        seq += 1
        pending[seq] = time.perf_counter()
        ws.send(
            json.dumps(
                {
                    "op": "publish",
                    "topic": "/mav_gui/latency_ping",
                    "type": "std_msgs/msg/Int32",
                    "msg": {"data": seq},
                }
            )
        )
        pump(0.35)
        # drop stale
        if len(pending) > 5:
            oldest = min(pending.keys())
            pending.pop(oldest, None)

    pump(1.0)
    ws.close()
    # drop warmup
    return samples[WARMUP:] if len(samples) > WARMUP else samples


def bench_dds() -> List[float]:
    """Current joy path: publish/subscribe from auv_gs over CycloneDDS."""
    py = r'''
import time, statistics
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32

N=40
WARMUP=5

class Bench(Node):
    def __init__(self):
        super().__init__('mav_gui_latency_dds_bench')
        self.pub = self.create_publisher(Int32, '/mav_gui/latency_ping', 10)
        self.sub = self.create_subscription(Int32, '/mav_gui/latency_pong', self.on_pong, 10)
        self.pending = {}
        self.samples = []
        self.done = False

    def on_pong(self, msg: Int32):
        t0 = self.pending.pop(int(msg.data), None)
        if t0 is None:
            return
        self.samples.append((time.perf_counter() - t0) * 1000.0)

rclpy.init()
node = Bench()
# discovery settle
t_end = time.time() + 2.0
while time.time() < t_end:
    rclpy.spin_once(node, timeout_sec=0.05)

seq = 0
total = WARMUP + N
deadline = time.time() + 25
while seq < total and time.time() < deadline:
    seq += 1
    node.pending[seq] = time.perf_counter()
    m = Int32(); m.data = seq
    node.pub.publish(m)
    # wait up to 300ms for this reply
    t_wait = time.time() + 0.35
    while seq in node.pending and time.time() < t_wait:
        rclpy.spin_once(node, timeout_sec=0.02)

samples = node.samples[WARMUP:] if len(node.samples) > WARMUP else node.samples
print('SAMPLES', ','.join(f'{x:.3f}' for x in samples))
print('COUNT', len(samples))
node.destroy_node()
rclpy.shutdown()
'''
    # Write into container and run with ROS env
    b64 = subprocess.check_output(["base64", "-w0"], input=py.encode()).decode()
    cmd = (
        f"docker exec -u mavlab {DOCKER_GS} bash -lc "
        f"\"echo {b64} | base64 -d > /tmp/bench_dds_rtt.py && "
        f"source /opt/ros/humble/setup.bash && "
        f"source /gs/ros2_ws/install/setup.bash 2>/dev/null; "
        f"export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp "
        f"CYCLONEDDS_URI=file:///gs/cyclonedds.xml ROS_DOMAIN_ID=0 && "
        f"python3 /tmp/bench_dds_rtt.py\""
    )
    p = subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=60)
    out = (p.stdout or "") + "\n" + (p.stderr or "")
    print("--- dds bench raw (tail) ---")
    print("\n".join(out.strip().splitlines()[-15:]))
    samples: List[float] = []
    for line in out.splitlines():
        if line.startswith("SAMPLES "):
            part = line[len("SAMPLES ") :].strip()
            if part:
                samples = [float(x) for x in part.split(",") if x]
    return samples


def main() -> int:
    print(f"Jetson={JETSON}  rosbridge={ROSBRIDGE_URL}  gs={DOCKER_GS}  n={N}")
    print("ICMP note: LAN ping is not teleop latency; this measures ROS ping→pong RTT.\n")
    try:
        start_relay()
    except Exception as e:
        print("Failed to start relay:", e)
        return 1

    try:
        print("\n=== 1) Rosbridge (browser-like) ===")
        rb = bench_rosbridge()
        summarize("rosbridge RTT", rb)

        print("\n=== 2) DDS via auv_gs (current Xbox joy path) ===")
        dd = bench_dds()
        summarize("DDS RTT     ", dd)

        print("\n=== Verdict (lower RTT is better for this probe) ===")
        if rb and dd:
            rb_a = statistics.mean(rb)
            dd_a = statistics.mean(dd)
            if rb_a < dd_a * 0.9:
                print(f"Rosbridge faster on avg ({rb_a:.1f} vs {dd_a:.1f} ms RTT).")
            elif dd_a < rb_a * 0.9:
                print(f"DDS faster on avg ({dd_a:.1f} vs {rb_a:.1f} ms RTT) — matches typical expectation.")
            else:
                print(f"Similar ({rb_a:.1f} vs {dd_a:.1f} ms RTT).")
            print(
                "Note: RTT ≈ 2× one-way command latency. Real teleop also depends on "
                "publish rate (GUI ~25 Hz) and controller loop — not just transport."
            )
        elif rb and not dd:
            print("Rosbridge works; DDS bench got no samples (discovery/peers?).")
        elif dd and not rb:
            print("DDS works; rosbridge bench got no samples.")
        else:
            print("No usable samples — check relay / rosbridge / cyclone peers.")
    finally:
        stop_relay()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
