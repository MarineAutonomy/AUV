"""2D station-keeping: publish absolute NED pose; controller holds it.

Thin guidance (same split as 3D depth / pose SK):
  - publish constant /guidance/pose_reference [x, y, psi]
  - status only

All XY/yaw regulation is in auv_2d_control (kp_xy / kd_xy + yaw PID).
"""

from __future__ import annotations

import math
from typing import Optional

import rclpy
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String


def yaw_from_quat(q: Quaternion) -> float:
    x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class StationKeepingMission2d(Node):
    """Hold a fixed absolute NED pose on the surface (no depth)."""

    def __init__(self) -> None:
        super().__init__("station_keeping_mission_2d")

        self.declare_parameter("odom_topic", "navigation/odometry")
        self.declare_parameter("pose_reference_topic", "/guidance/pose_reference")
        self.declare_parameter("status_topic", "/mission/status")

        self.declare_parameter("target_x", 0.0)  # North
        self.declare_parameter("target_y", 0.0)  # East
        self.declare_parameter("target_yaw_deg", 0.0)

        self.declare_parameter("pos_tolerance", 0.35)
        self.declare_parameter("yaw_tolerance_deg", 10.0)

        odom = str(self.get_parameter("odom_topic").value)
        pose_topic = str(self.get_parameter("pose_reference_topic").value)
        status_topic = str(self.get_parameter("status_topic").value)

        self._x: Optional[float] = None
        self._y: Optional[float] = None
        self._psi: Optional[float] = None

        self._pose_ref_pub = self.create_publisher(Float64MultiArray, pose_topic, 10)
        self._status_pub = self.create_publisher(String, status_topic, 10)
        self.create_subscription(Odometry, odom, self._on_odom, 10)
        self.create_timer(0.1, self._on_timer)

        tx = float(self.get_parameter("target_x").value)
        ty = float(self.get_parameter("target_y").value)
        yaw_d = float(self.get_parameter("target_yaw_deg").value)
        self.get_logger().info(
            f"station_keeping_mission_2d ready — absolute NED "
            f"North={tx:.3f} East={ty:.3f} yaw={yaw_d:.1f}°; "
            f"publishes {pose_topic} (controller closes with kp_xy)"
        )

    def _on_odom(self, msg: Odometry) -> None:
        self._x = float(msg.pose.pose.position.x)
        self._y = float(msg.pose.pose.position.y)
        self._psi = yaw_from_quat(msg.pose.pose.orientation)

    def _on_timer(self) -> None:
        if self._x is None or self._y is None or self._psi is None:
            return

        tx = float(self.get_parameter("target_x").value)
        ty = float(self.get_parameter("target_y").value)
        psi_d = wrap_pi(math.radians(float(self.get_parameter("target_yaw_deg").value)))
        pos_tol = float(self.get_parameter("pos_tolerance").value)
        yaw_tol = math.radians(float(self.get_parameter("yaw_tolerance_deg").value))

        pose = Float64MultiArray()
        pose.data = [tx, ty, psi_d]
        self._pose_ref_pub.publish(pose)

        dist = math.hypot(tx - self._x, ty - self._y)
        yaw_err = wrap_pi(psi_d - float(self._psi))
        holding = dist <= pos_tol and abs(yaw_err) <= yaw_tol
        phase = "HOLD" if holding else "GOTO"

        st = String()
        st.data = (
            f"station_keeping_2d: {phase} "
            f"NED=({self._x:.2f}N,{self._y:.2f}E,yaw={math.degrees(float(self._psi)):.1f}°) "
            f"tgt=({tx:.2f}N,{ty:.2f}E,yaw={math.degrees(psi_d):.1f}°) "
            f"dist={dist:.2f}m yaw_err={math.degrees(yaw_err):+.1f}°"
            + (" HOLDING" if holding else "")
        )
        self._status_pub.publish(st)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = StationKeepingMission2d()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
