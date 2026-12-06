"""3D ILOS point tracking for auv_3d_pid_control.

Publishes moving pose/depth references (lookahead on the path). All regulation
is in the PID controller — missions no longer send body u/v/w on reference_3d.
"""

from __future__ import annotations

import math
from typing import List, Optional, Tuple

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Float64MultiArray, String


def normalize_waypoints(
    xs: List[float], ys: List[float], zs: List[float]
) -> List[Tuple[float, float, float]]:
    n = min(len(xs), len(ys), len(zs))
    return [(float(xs[i]), float(ys[i]), float(zs[i])) for i in range(n)]


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


class PointTrackingMission3dIlos(Node):
    """3D point tracking using LOS + integral correction → pose references."""

    def __init__(self) -> None:
        super().__init__("point_tracking_mission_3d_ilos")

        self.declare_parameter("odom_topic", "navigation/odometry")
        self.declare_parameter("pose_reference_topic", "/guidance/pose_reference")
        self.declare_parameter("depth_reference_topic", "/guidance/depth_reference")
        self.declare_parameter("xy_enable_topic", "/guidance/xy_enable")
        self.declare_parameter("status_topic", "/mission/status")

        self.declare_parameter("waypoints_x", [0.0, 1.0, 1.0, 0.0])
        self.declare_parameter("waypoints_y", [0.0, 0.0, 1.0, 1.0])
        self.declare_parameter("waypoints_z", [0.0, 0.2, 0.2, 0.0])

        self.declare_parameter("acceptance_radius", 0.45)
        self.declare_parameter("switch_alongtrack_margin", 0.15)
        self.declare_parameter("u_cruise", 0.25)  # kept for GUI/YAML; speed is in controller
        self.declare_parameter("u_min", 0.05)
        self.declare_parameter("u_max", 0.40)
        self.declare_parameter("lookahead_xy", 0.9)
        self.declare_parameter("lookahead_z", 0.7)
        self.declare_parameter("ilos_ki_xy", 0.05)
        self.declare_parameter("ilos_ki_z", 0.05)
        self.declare_parameter("ilos_int_limit_xy", 2.0)
        self.declare_parameter("ilos_int_limit_z", 1.5)
        self.declare_parameter("w_gain", 0.7)  # unused with pose-depth contract
        self.declare_parameter("w_max", 0.25)
        self.declare_parameter("depth_gate", 0.25)
        self.declare_parameter("depth_lost_gate", 0.50)

        odom_topic = str(self.get_parameter("odom_topic").value)
        pose_topic = str(self.get_parameter("pose_reference_topic").value)
        depth_topic = str(self.get_parameter("depth_reference_topic").value)
        xy_topic = str(self.get_parameter("xy_enable_topic").value)
        status_topic = str(self.get_parameter("status_topic").value)

        self._waypoints = normalize_waypoints(
            list(self.get_parameter("waypoints_x").value),
            list(self.get_parameter("waypoints_y").value),
            list(self.get_parameter("waypoints_z").value),
        )
        self._idx = 0
        self._done = len(self._waypoints) < 2
        self._x: Optional[float] = None
        self._y: Optional[float] = None
        self._z: Optional[float] = None
        self._z_int_xy = 0.0
        self._z_int_z = 0.0
        self._xy_enable = False
        self._last_t = self.get_clock().now()
        self._hold_pose: Optional[Tuple[float, float, float, float]] = None

        self._pose_ref_pub = self.create_publisher(Float64MultiArray, pose_topic, 10)
        self._depth_ref_pub = self.create_publisher(Float64MultiArray, depth_topic, 10)
        self._xy_enable_pub = self.create_publisher(Bool, xy_topic, 10)
        self._status_pub = self.create_publisher(String, status_topic, 10)
        self.create_subscription(Odometry, odom_topic, self._on_odom, 10)
        self.create_timer(0.1, self._on_timer)

        self.get_logger().info(
            "point_tracking_mission_3d_ilos ready — pose/depth/xy_enable for auv_3d_pid_control"
        )

    def _on_odom(self, msg: Odometry) -> None:
        self._x = float(msg.pose.pose.position.x)
        self._y = float(msg.pose.pose.position.y)
        self._z = float(msg.pose.pose.position.z)

    def _publish_status(self, text: str) -> None:
        m = String()
        m.data = text
        self._status_pub.publish(m)

    def _publish_guidance(
        self, x_d: float, y_d: float, z_d: float, psi_d: float, theta_d: float = 0.0
    ) -> None:
        self._update_xy_enable(z_d)
        pose = Float64MultiArray()
        pose.data = [x_d, y_d, z_d, 0.0, theta_d, psi_d]
        self._pose_ref_pub.publish(pose)
        depth = Float64MultiArray()
        depth.data = [z_d, 0.0, theta_d, psi_d]
        self._depth_ref_pub.publish(depth)
        en = Bool()
        en.data = bool(self._xy_enable)
        self._xy_enable_pub.publish(en)

    def _update_xy_enable(self, z_d: float) -> None:
        if self._z is None:
            return
        ez = abs(float(self._z) - z_d)
        depth_gate = float(self.get_parameter("depth_gate").value)
        lost = float(self.get_parameter("depth_lost_gate").value)
        if not self._xy_enable:
            if ez <= depth_gate:
                self._xy_enable = True
        elif ez > lost:
            self._xy_enable = False

    def _on_timer(self) -> None:
        if self._x is None or self._y is None or self._z is None:
            return

        if self._done:
            if self._hold_pose is not None:
                x_d, y_d, z_d, psi_d = self._hold_pose
                self._publish_guidance(x_d, y_d, z_d, psi_d)
            self._publish_status("point_tracking_3d_ilos: completed")
            return

        now = self.get_clock().now()
        dt = (now - self._last_t).nanoseconds * 1e-9
        self._last_t = now
        if dt <= 0.0 or dt > 0.5:
            dt = 0.1

        acceptance = float(self.get_parameter("acceptance_radius").value)
        switch_margin = float(self.get_parameter("switch_alongtrack_margin").value)
        look_xy = float(self.get_parameter("lookahead_xy").value)
        look_z = float(self.get_parameter("lookahead_z").value)
        ki_xy = float(self.get_parameter("ilos_ki_xy").value)
        ki_z = float(self.get_parameter("ilos_ki_z").value)
        lim_xy = float(self.get_parameter("ilos_int_limit_xy").value)
        lim_z = float(self.get_parameter("ilos_int_limit_z").value)

        i0 = self._idx
        i1 = i0 + 1
        if i1 >= len(self._waypoints):
            self._done = True
            return

        x0, y0, z0 = self._waypoints[i0]
        x1, y1, z1 = self._waypoints[i1]
        sx, sy, sz = x1 - x0, y1 - y0, z1 - z0
        sl = math.sqrt(sx * sx + sy * sy + sz * sz)
        if sl < 1e-6:
            self._idx += 1
            return

        tx, ty, tz = sx / sl, sy / sl, sz / sl
        rx, ry, rz = self._x - x0, self._y - y0, self._z - z0
        along = tx * rx + ty * ry + tz * rz
        ex, ey, ez = rx - along * tx, ry - along * ty, rz - along * tz

        hlen = math.hypot(sx, sy)
        if hlen > 1e-6:
            hx, hy = sx / hlen, sy / hlen
            e_xy_signed = -hy * rx + hx * ry
        else:
            e_xy_signed = 0.0
        e_xy_abs = math.hypot(ex, ey)

        if along >= sl - switch_margin:
            self._idx += 1
            if self._idx >= len(self._waypoints) - 1:
                xf, yf, zf = self._waypoints[-1]
                dist = math.sqrt(
                    (xf - self._x) ** 2 + (yf - self._y) ** 2 + (zf - self._z) ** 2
                )
                if dist <= acceptance:
                    chi = math.atan2(sy, sx) if hlen > 1e-6 else 0.0
                    self._hold_pose = (xf, yf, zf, chi)
                    self._done = True
                    self._publish_guidance(xf, yf, zf, chi)
                    self._publish_status("point_tracking_3d_ilos: completed")
                return
            self._z_int_xy *= 0.5
            self._z_int_z *= 0.5
            return

        self._z_int_xy = clamp(self._z_int_xy + e_xy_signed * dt, -lim_xy, lim_xy)
        self._z_int_z = clamp(self._z_int_z + ez * dt, -lim_z, lim_z)

        # Lookahead pose on the path (controller slides toward it).
        s_la = clamp(along + look_xy, 0.0, sl)
        x_d = x0 + s_la * tx
        y_d = y0 + s_la * ty
        z_d = z0 + s_la * tz

        chi = math.atan2(sy, sx) if hlen > 1e-6 else 0.0
        psi_d = chi - math.atan2(e_xy_signed + ki_xy * self._z_int_xy, max(1e-3, look_xy))
        theta_d = math.atan2(-(ez + ki_z * self._z_int_z), max(1e-3, look_z))

        self._hold_pose = (x1, y1, z1, chi)
        self._publish_guidance(x_d, y_d, z_d, psi_d, theta_d)
        self._publish_status(
            f"point_tracking_3d_ilos: leg={i0 + 1}->{i1 + 1}/{len(self._waypoints)} "
            f"xy_en={int(self._xy_enable)} cross_xy={e_xy_signed:.2f}m "
            f"|abs|={e_xy_abs:.2f}m cross_z={ez:.2f}m"
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PointTrackingMission3dIlos()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
