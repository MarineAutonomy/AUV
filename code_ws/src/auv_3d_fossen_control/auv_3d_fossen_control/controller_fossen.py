#!/usr/bin/env python3
"""Cascaded vertical Fossen controller → /control/wrench_3d (and optional Twist bridge)."""

from __future__ import annotations

import math
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

from auv_3d_fossen_control.cascade import PidGains, VerticalCascade


def euler_from_quat(x: float, y: float, z: float, w: float) -> tuple[float, float, float]:
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


class ControllerFossen(Node):
    """
    Inputs:
      - navigation/odometry
      - /guidance/reference_3d  [u,v,w,phi,theta,psi]  (w used if depth_mode=false)
      - /guidance/depth_reference  [z_d, phi_d, theta_d, psi_d] optional when depth_mode=true

    Outputs:
      - /control/wrench_3d  [Fx,Fy,Fz,Mx,My,Mz]  (vertical Fz,Mx,My filled; horiz from Twist PIDs light)
      - /control/cmd_vel_3d  Twist bridge for legacy tooling (rates / heave cmd)
    """

    def __init__(self) -> None:
        super().__init__("controller_fossen")
        self.declare_parameter("odom_topic", "navigation/odometry")
        self.declare_parameter("reference_topic", "/guidance/reference_3d")
        self.declare_parameter("depth_reference_topic", "/guidance/depth_reference")
        self.declare_parameter("wrench_topic", "/control/wrench_3d")
        self.declare_parameter("cmd_topic", "/control/cmd_vel_3d")
        self.declare_parameter("depth_mode", True)
        self.declare_parameter("rate_hz", 20.0)

        def _g(prefix: str, kp: float, ki: float, kd: float, lim: float) -> PidGains:
            self.declare_parameter(f"kp_{prefix}", kp)
            self.declare_parameter(f"ki_{prefix}", ki)
            self.declare_parameter(f"kd_{prefix}", kd)
            self.declare_parameter(f"{prefix}_integral_limit", lim)
            return PidGains(kp, ki, kd, lim)

        self._cascade = VerticalCascade(
            depth=_g("depth", 0.55, 0.02, 0.04, 0.4),
            heave=_g("heave", 0.70, 0.03, 0.06, 0.6),
            roll=_g("roll", 1.10, 0.02, 0.55, 0.5),
            pitch=_g("pitch", 1.10, 0.02, 0.55, 0.5),
        )
        self.declare_parameter("max_w", 0.10)
        self.declare_parameter("max_Fz", 480.0)
        self.declare_parameter("max_Mx", 320.0)
        self.declare_parameter("max_My", 320.0)
        self.declare_parameter("k_surge", 200.0)
        self.declare_parameter("k_sway", 180.0)
        self.declare_parameter("k_yaw", 200.0)

        self._z = 0.0
        self._w = 0.0
        self._u = self._v = 0.0
        self._p = self._q = self._r = 0.0
        self._phi: Optional[float] = None
        self._theta: Optional[float] = None
        self._psi: Optional[float] = None

        self._u_d = self._v_d = self._w_d = 0.0
        self._phi_d = self._theta_d = self._psi_d = 0.0
        self._z_d = 0.0
        self._have_ref = False
        self._have_depth_ref = False
        self._last_t = self.get_clock().now()

        self._wrench_pub = self.create_publisher(
            Float64MultiArray, str(self.get_parameter("wrench_topic").value), 10
        )
        self._cmd_pub = self.create_publisher(Twist, str(self.get_parameter("cmd_topic").value), 10)
        self.create_subscription(Odometry, str(self.get_parameter("odom_topic").value), self._on_odom, 10)
        self.create_subscription(
            Float64MultiArray, str(self.get_parameter("reference_topic").value), self._on_ref, 10
        )
        self.create_subscription(
            Float64MultiArray,
            str(self.get_parameter("depth_reference_topic").value),
            self._on_depth_ref,
            10,
        )
        period = 1.0 / max(1e-3, float(self.get_parameter("rate_hz").value))
        self.create_timer(period, self._on_timer)
        self.get_logger().info(
            f"Fossen cascade controller up (depth_mode={bool(self.get_parameter('depth_mode').value)})"
        )

    def _reload_limits(self) -> None:
        self._cascade.max_w = float(self.get_parameter("max_w").value)
        self._cascade.max_Fz = float(self.get_parameter("max_Fz").value)
        self._cascade.max_Mx = float(self.get_parameter("max_Mx").value)
        self._cascade.max_My = float(self.get_parameter("max_My").value)
        for name, attr in (
            ("depth", "depth"),
            ("heave", "heave"),
            ("roll", "roll"),
            ("pitch", "pitch"),
        ):
            g = getattr(self._cascade, attr)
            g.kp = float(self.get_parameter(f"kp_{name}").value)
            g.ki = float(self.get_parameter(f"ki_{name}").value)
            g.kd = float(self.get_parameter(f"kd_{name}").value)
            g.i_limit = float(self.get_parameter(f"{name}_integral_limit").value)

    def _on_odom(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        self._phi, self._theta, self._psi = euler_from_quat(q.x, q.y, q.z, q.w)
        self._z = float(msg.pose.pose.position.z)
        self._u = float(msg.twist.twist.linear.x)
        self._v = float(msg.twist.twist.linear.y)
        self._w = float(msg.twist.twist.linear.z)
        self._p = float(msg.twist.twist.angular.x)
        self._q = float(msg.twist.twist.angular.y)
        self._r = float(msg.twist.twist.angular.z)

    def _on_ref(self, msg: Float64MultiArray) -> None:
        if len(msg.data) < 6:
            return
        self._u_d, self._v_d, self._w_d, self._phi_d, self._theta_d, self._psi_d = [
            float(v) for v in msg.data[:6]
        ]
        self._have_ref = True

    def _on_depth_ref(self, msg: Float64MultiArray) -> None:
        if len(msg.data) < 1:
            return
        self._z_d = float(msg.data[0])
        if len(msg.data) >= 4:
            self._phi_d = float(msg.data[1])
            self._theta_d = float(msg.data[2])
            self._psi_d = float(msg.data[3])
        self._have_depth_ref = True

    def _on_timer(self) -> None:
        if self._phi is None or self._theta is None or self._psi is None:
            return
        depth_mode = bool(self.get_parameter("depth_mode").value)
        if depth_mode and not self._have_depth_ref and not self._have_ref:
            return
        if not depth_mode and not self._have_ref:
            return

        self._reload_limits()
        now = self.get_clock().now()
        dt = (now - self._last_t).nanoseconds * 1e-9
        self._last_t = now
        if dt <= 0.0 or dt > 0.5:
            dt = 0.05

        if depth_mode and self._have_depth_ref:
            Fz, Mx, My, w_d = self._cascade.step(
                z=self._z,
                z_d=self._z_d,
                w=self._w,
                roll=self._phi,
                pitch=self._theta,
                p=self._p,
                q=self._q,
                roll_d=self._phi_d,
                pitch_d=self._theta_d,
                dt=dt,
            )
        else:
            Fz, Mx, My, w_d = self._cascade.step(
                z=self._z,
                z_d=self._z,
                w=self._w,
                roll=self._phi,
                pitch=self._theta,
                p=self._p,
                q=self._q,
                roll_d=self._phi_d,
                pitch_d=self._theta_d,
                dt=dt,
                use_external_w_d=self._w_d,
            )

        # Light horizontal wrench from velocity / yaw refs (scaled in allocator).
        Fx = float(self.get_parameter("k_surge").value) * (self._u_d - self._u)
        Fy = float(self.get_parameter("k_sway").value) * (self._v_d - self._v)
        Mz = float(self.get_parameter("k_yaw").value) * math.atan2(
            math.sin(self._psi_d - self._psi), math.cos(self._psi_d - self._psi)
        )

        wrench = Float64MultiArray()
        wrench.data = [Fx, Fy, float(Fz), float(Mx), float(My), float(Mz)]
        self._wrench_pub.publish(wrench)

        cmd = Twist()
        cmd.linear.x = self._u_d
        cmd.linear.y = self._v_d
        cmd.linear.z = float(w_d)
        cmd.angular.x = float(Mx) / max(1.0, float(self.get_parameter("max_Mx").value))
        cmd.angular.y = float(My) / max(1.0, float(self.get_parameter("max_My").value))
        cmd.angular.z = float(Mz) / max(1.0, float(self.get_parameter("k_yaw").value))
        self._cmd_pub.publish(cmd)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ControllerFossen()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
