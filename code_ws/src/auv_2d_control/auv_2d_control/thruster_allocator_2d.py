"""Planar cmd_vel → 8-thruster PWM. Verticals stay neutral (surface 2D)."""

from __future__ import annotations

from typing import List

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray


def clamp(v: int, lo: int, hi: int) -> int:
    return max(lo, min(hi, v))


class ThrusterAllocator2D(Node):
    """
    Maps /control/cmd_vel → /auv/thruster_cmd.

    Channel order (Arduino):
      0 psfr, 1 sbfr, 2 psaf, 3 sbaf, 4–7 verticals (held at neutral)

    Horizontal X-drive (same sign pattern as proven 3D allocation):
      surge [+ + + +], sway [+ - - +], yaw [+ - + -]
    """

    def __init__(self) -> None:
        super().__init__("thruster_allocator_2d")

        self.declare_parameter("cmd_topic", "/control/cmd_vel")
        self.declare_parameter("thruster_topic", "/auv/thruster_cmd")

        self.declare_parameter("pwm_neutral", 1500)
        self.declare_parameter("pwm_min", 1200)
        self.declare_parameter("pwm_max", 1800)

        self.declare_parameter("k_surge_pwm", 280.0)
        self.declare_parameter("k_sway_pwm", 280.0)
        self.declare_parameter("k_yaw_pwm", 200.0)

        self.declare_parameter("publish_rate_hz", 20.0)
        self.declare_parameter("command_timeout_sec", 0.5)

        self._last_cmd = Twist()
        self._last_cmd_time = self.get_clock().now()

        cmd_topic = str(self.get_parameter("cmd_topic").value)
        thruster_topic = str(self.get_parameter("thruster_topic").value)
        rate_hz = float(self.get_parameter("publish_rate_hz").value)
        period = 1.0 / max(1e-3, rate_hz)

        self.create_subscription(Twist, cmd_topic, self._on_cmd, 10)
        self._pub = self.create_publisher(Int32MultiArray, thruster_topic, 10)
        self.create_timer(period, self._on_timer)

        self.get_logger().info(
            f"thruster_allocator_2d | cmd={cmd_topic} thrusters={thruster_topic} "
            f"(verticals fixed neutral)"
        )

    def _on_cmd(self, msg: Twist) -> None:
        self._last_cmd = msg
        self._last_cmd_time = self.get_clock().now()

    def _neutral_command(self) -> List[int]:
        neutral = int(self.get_parameter("pwm_neutral").value)
        return [neutral] * 8

    def _on_timer(self) -> None:
        timeout_sec = float(self.get_parameter("command_timeout_sec").value)
        dt = (self.get_clock().now() - self._last_cmd_time).nanoseconds * 1e-9
        if dt > timeout_sec:
            self._publish(self._neutral_command())
            return

        neutral = int(self.get_parameter("pwm_neutral").value)
        pwm_min = int(self.get_parameter("pwm_min").value)
        pwm_max = int(self.get_parameter("pwm_max").value)
        k_surge = float(self.get_parameter("k_surge_pwm").value)
        k_sway = float(self.get_parameter("k_sway_pwm").value)
        k_yaw = float(self.get_parameter("k_yaw_pwm").value)

        du = k_surge * float(self._last_cmd.linear.x)
        dv = k_sway * float(self._last_cmd.linear.y)
        dr = k_yaw * float(self._last_cmd.angular.z)

        raw = [
            du + dv + dr,  # 0 FL
            du - dv - dr,  # 1 FR
            du - dv + dr,  # 2 RL
            du + dv - dr,  # 3 RR
        ]
        # Soft saturate horizontals together so yaw isn't eaten unevenly.
        peak = max(abs(v) for v in raw) if raw else 0.0
        span = float(pwm_max - neutral)
        if peak > span > 1e-6:
            scale = span / peak
            raw = [v * scale for v in raw]

        cmd = [
            clamp(int(round(neutral + raw[0])), pwm_min, pwm_max),
            clamp(int(round(neutral + raw[1])), pwm_min, pwm_max),
            clamp(int(round(neutral + raw[2])), pwm_min, pwm_max),
            clamp(int(round(neutral + raw[3])), pwm_min, pwm_max),
            neutral,
            neutral,
            neutral,
            neutral,
        ]
        self._publish(cmd)

    def _publish(self, values: List[int]) -> None:
        m = Int32MultiArray()
        m.data = values
        self._pub.publish(m)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ThrusterAllocator2D()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
