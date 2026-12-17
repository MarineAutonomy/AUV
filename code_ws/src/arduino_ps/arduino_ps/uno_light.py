#!/usr/bin/env python3
"""Arbitrate Uno indication lights (orange pin3, white pin4, red pin5).

  SUBSCRIBES:
    /auv/pilot_mode       [std_msgs/String]  AUTO | MANUAL | KILL
    /guidance/nav_ok      [std_msgs/Bool]
    /guidance/safety_ok   [std_msgs/Bool]
    /mission/status       [std_msgs/String]  (fresh ⇒ mission running)

  Red (pin 5) — emergency:
    KILL                         → FAST blink
    nav_ok dropped after True    → MED blink
    else                         → OFF

  Orange (pin 3) — caution (off while red is alerting):
    AUTO + nav good + safety hold → MED blink
    AUTO + waiting on nav/safety  → FAST blink
    else                          → OFF

  White (pin 4) — operate (AUTO only; off while red is alerting):
    MANUAL                       → OFF
    AUTO + waiting               → OFF (orange shows the wait)
    AUTO + nav_ok + safety_ok + no mission → ON (armed / ready)
    AUTO + mission running       → SLOW pulse

  SERIAL → /dev/arduino_uno:
    L,<red>,<orange>,<white>\\n   each ∈ OFF|ON|FAST|MED|SLOW

Usage:
  ros2 run arduino_ps uno_light --ros-args -p port:=/dev/arduino_uno
"""

from __future__ import annotations

import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String

import serial


class UnoLightNode(Node):
    def __init__(self) -> None:
        super().__init__("uno_light")

        self.declare_parameter("port", "/dev/arduino_uno")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("boot_settle_sec", 2.0)
        self.declare_parameter("mission_stale_sec", 2.0)

        port = self.get_parameter("port").get_parameter_value().string_value
        baud = self.get_parameter("baud").get_parameter_value().integer_value
        settle = self.get_parameter("boot_settle_sec").get_parameter_value().double_value
        self._mission_stale = float(
            self.get_parameter("mission_stale_sec").get_parameter_value().double_value
        )

        self._ser_lock = threading.Lock()
        self._last_cmd: bytes | None = None

        self._pilot = "MANUAL"
        self._nav_ok: bool | None = None
        self._safety_ok: bool | None = None
        self._nav_ok_seen_true = False
        self._mission_last_mono: float | None = None
        self._mission_text = ""

        try:
            self.ser = serial.Serial(port, baud, timeout=0.5, write_timeout=2.0)
            self.get_logger().info(f"Opened {port} @ {baud}")
            time.sleep(max(0.0, settle))
            self.ser.reset_input_buffer()
        except serial.SerialException as e:
            self.get_logger().error(f"Failed to open {port}: {e}")
            raise SystemExit(1)

        self.create_subscription(String, "/auv/pilot_mode", self._on_pilot, 10)
        self.create_subscription(Bool, "/guidance/nav_ok", self._on_nav_ok, 10)
        self.create_subscription(Bool, "/guidance/safety_ok", self._on_safety_ok, 10)
        self.create_subscription(String, "/mission/status", self._on_mission, 10)
        self.create_timer(0.2, self._tick)

        self.get_logger().info(
            "uno_light: red=KILL/nav-fault; orange=AUTO wait/safety hold; "
            "white=AUTO ready ON / mission SLOW"
        )
        self._apply(force=True)

    def _on_pilot(self, msg: String) -> None:
        mode = str(msg.data).strip().upper()
        if mode in ("AUTO", "MANUAL", "KILL") and mode != self._pilot:
            self._pilot = mode
            self.get_logger().info(f"pilot_mode={mode}")
            self._apply()

    def _on_nav_ok(self, msg: Bool) -> None:
        v = bool(msg.data)
        if v:
            self._nav_ok_seen_true = True
        if self._nav_ok is v:
            return
        self._nav_ok = v
        self._apply()

    def _on_safety_ok(self, msg: Bool) -> None:
        v = bool(msg.data)
        if self._safety_ok is v:
            return
        self._safety_ok = v
        self._apply()

    def _on_mission(self, msg: String) -> None:
        self._mission_last_mono = time.monotonic()
        self._mission_text = str(msg.data).strip()
        self._apply()

    def _mission_running(self) -> bool:
        if self._mission_last_mono is None:
            return False
        return (time.monotonic() - self._mission_last_mono) <= self._mission_stale

    def _tick(self) -> None:
        # Re-evaluate mission staleness even without new messages.
        self._apply()

    def _patterns(self) -> tuple[str, str, str]:
        # --- red: emergency ---
        if self._pilot == "KILL":
            red = "FAST"
        elif self._nav_ok_seen_true and self._nav_ok is False:
            red = "MED"
        else:
            red = "OFF"

        ready = self._nav_ok is True and self._safety_ok is True

        # --- orange: caution ---
        if red != "OFF":
            orange = "OFF"
        elif self._pilot == "AUTO" and self._nav_ok is True and self._safety_ok is False:
            orange = "MED"  # nav is good, safety is holding
        elif self._pilot == "AUTO" and not ready:
            orange = "FAST"  # waiting on nav and/or safety
        else:
            orange = "OFF"

        # --- white: operate ---
        if red != "OFF":
            white = "OFF"
        elif self._pilot != "AUTO":
            white = "OFF"
        elif ready:
            white = "SLOW" if self._mission_running() else "ON"
        else:
            white = "OFF"

        return red, orange, white

    def _apply(self, *, force: bool = False) -> None:
        red, orange, white = self._patterns()
        cmd = f"L,{red},{orange},{white}\n".encode("ascii")
        if not force and cmd == self._last_cmd:
            return
        with self._ser_lock:
            try:
                self.ser.write(cmd)
                self.ser.flush()
                self._last_cmd = cmd
                self.get_logger().info(
                    f"sent L,{red},{orange},{white} "
                    f"(pilot={self._pilot} nav={self._nav_ok} "
                    f"safety={self._safety_ok} mission={self._mission_running()})"
                )
            except serial.SerialException as e:
                self.get_logger().error(f"Uno serial write failed: {e}")

    def destroy_node(self) -> None:
        self.get_logger().info("Shutting down — lights OFF")
        try:
            with self._ser_lock:
                self.ser.write(b"L,OFF,OFF,OFF\n")
                self.ser.flush()
                time.sleep(0.1)
                self.ser.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = UnoLightNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
