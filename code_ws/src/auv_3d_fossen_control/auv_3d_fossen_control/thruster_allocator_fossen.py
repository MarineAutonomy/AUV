#!/usr/bin/env python3
"""Allocate /control/wrench_3d → /auv/thruster_cmd with full 6×8 Fossen B + QP."""

from __future__ import annotations

from typing import List, Optional

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, Int32MultiArray

from auv_3d_fossen_control.allocation import allocate_6dof


def clamp(v: int, lo: int, hi: int) -> int:
    return max(lo, min(hi, v))


class ThrusterAllocatorFossen(Node):
    def __init__(self) -> None:
        super().__init__("thruster_allocator_fossen")
        self.declare_parameter("wrench_topic", "/control/wrench_3d")
        self.declare_parameter("thruster_topic", "/auv/thruster_cmd")
        self.declare_parameter("pwm_neutral", 1500)
        self.declare_parameter("pwm_min", 1250)
        self.declare_parameter("pwm_max", 1750)
        self.declare_parameter("publish_rate_hz", 20.0)
        self.declare_parameter("command_timeout_sec", 0.5)
        self.declare_parameter("alloc_method", "qp")  # qp | pinv_scale
        # Weights: Fx Fy Fz(up→ned) Mx My Mz
        self.declare_parameter("w_fx", 1.0)
        self.declare_parameter("w_fy", 1.0)
        self.declare_parameter("w_fz", 2.0)
        self.declare_parameter("w_roll", 6.0)
        self.declare_parameter("w_pitch", 6.0)
        self.declare_parameter("w_yaw", 3.0)

        self._wrench: Optional[List[float]] = None
        self._last_t = self.get_clock().now()

        self.create_subscription(
            Float64MultiArray, str(self.get_parameter("wrench_topic").value), self._on_wrench, 10
        )
        self._pub = self.create_publisher(
            Int32MultiArray, str(self.get_parameter("thruster_topic").value), 10
        )
        period = 1.0 / max(1e-3, float(self.get_parameter("publish_rate_hz").value))
        self.create_timer(period, self._on_timer)
        self.get_logger().info(
            f"Fossen 6×8 allocator up (method={self.get_parameter('alloc_method').value})"
        )

    def _on_wrench(self, msg: Float64MultiArray) -> None:
        if len(msg.data) < 6:
            return
        self._wrench = [float(v) for v in msg.data[:6]]
        self._last_t = self.get_clock().now()

    def _neutral(self) -> List[int]:
        return [int(self.get_parameter("pwm_neutral").value)] * 8

    def _on_timer(self) -> None:
        n = int(self.get_parameter("pwm_neutral").value)
        lo = int(self.get_parameter("pwm_min").value)
        hi = int(self.get_parameter("pwm_max").value)
        timeout = float(self.get_parameter("command_timeout_sec").value)
        dt = (self.get_clock().now() - self._last_t).nanoseconds * 1e-9
        if self._wrench is None or dt > timeout:
            self._publish(self._neutral())
            return

        umin = float(lo - n)
        umax = float(hi - n)
        w = np.array(
            [
                float(self.get_parameter("w_fx").value),
                float(self.get_parameter("w_fy").value),
                float(self.get_parameter("w_fz").value),
                float(self.get_parameter("w_roll").value),
                float(self.get_parameter("w_pitch").value),
                float(self.get_parameter("w_yaw").value),
            ]
        )
        res = allocate_6dof(
            np.asarray(self._wrench, dtype=float),
            umin=umin,
            umax=umax,
            w=w,
            method=str(self.get_parameter("alloc_method").value),
        )
        pwms = [clamp(int(round(n + ui)), lo, hi) for ui in res.u]
        self._publish(pwms)

    def _publish(self, values: List[int]) -> None:
        m = Int32MultiArray()
        m.data = values
        self._pub.publish(m)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ThrusterAllocatorFossen()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
