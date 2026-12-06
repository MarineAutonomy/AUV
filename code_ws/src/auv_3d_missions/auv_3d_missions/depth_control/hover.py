"""Depth-hold / hover mission for 3D AUV guidance (auv_3d_pid_control)."""

from __future__ import annotations

import math
from typing import Optional

import rclpy
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String


def yaw_from_quat(q: Quaternion) -> float:
    """Extract yaw (psi) from orientation quaternion (NED-friendly ZYX)."""
    x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class DepthControlMission3d(Node):
    """
    Hover / depth-hold: regulate NED z to target_depth (positive down = depth).

    Publishes:
      - /guidance/depth_reference  [z_d, phi_d, theta_d, psi_d]
        → consumed by auv_3d_pid_control (depth closed in the controller)
      - /guidance/reference_3d     [u_d, v_d, w_d, phi_d, theta_d, psi_d]
        → u=v=w=0, level attitude, hold yaw (no mission-side heave-rate)
    """

    def __init__(self) -> None:
        super().__init__("depth_control_mission_3d")

        self.declare_parameter("odom_topic", "navigation/odometry")
        self.declare_parameter("reference_topic", "/guidance/reference_3d")
        self.declare_parameter("depth_reference_topic", "/guidance/depth_reference")
        self.declare_parameter("status_topic", "/mission/status")

        self.declare_parameter("target_depth", 1.0)
        self.declare_parameter("depth_tolerance", 0.08)

        odom_topic = str(self.get_parameter("odom_topic").value)
        reference_topic = str(self.get_parameter("reference_topic").value)
        depth_reference_topic = str(self.get_parameter("depth_reference_topic").value)
        status_topic = str(self.get_parameter("status_topic").value)

        self._z: Optional[float] = None
        self._psi_hold: Optional[float] = None

        self._ref_pub = self.create_publisher(Float64MultiArray, reference_topic, 10)
        self._depth_ref_pub = self.create_publisher(
            Float64MultiArray, depth_reference_topic, 10
        )
        self._status_pub = self.create_publisher(String, status_topic, 10)
        self._odom_sub = self.create_subscription(Odometry, odom_topic, self._on_odom, 10)
        self._timer = self.create_timer(0.1, self._on_timer)

        self.get_logger().info(
            f"depth_control_mission_3d ready — target_depth="
            f"{float(self.get_parameter('target_depth').value):.3f} m (NED z); "
            f"publishes {depth_reference_topic} + {reference_topic}"
        )

    def _on_odom(self, msg: Odometry) -> None:
        self._z = float(msg.pose.pose.position.z)
        if self._psi_hold is None:
            self._psi_hold = yaw_from_quat(msg.pose.pose.orientation)

    def _publish_status(self, text: str) -> None:
        m = String()
        m.data = text
        self._status_pub.publish(m)

    def _on_timer(self) -> None:
        if self._z is None or self._psi_hold is None:
            return

        target = float(self.get_parameter("target_depth").value)
        tol = float(self.get_parameter("depth_tolerance").value)
        psi_d = float(self._psi_hold)

        depth_msg = Float64MultiArray()
        depth_msg.data = [target, 0.0, 0.0, psi_d]
        self._depth_ref_pub.publish(depth_msg)

        ref = Float64MultiArray()
        # Level hover: depth closed in controller via depth_reference.
        ref.data = [0.0, 0.0, 0.0, 0.0, 0.0, psi_d]
        self._ref_pub.publish(ref)

        ez = self._z - target
        if abs(ez) <= tol:
            self._publish_status(
                f"depth_control_3d: holding depth={self._z:.2f}m target={target:.2f}m err={ez:.3f}m"
            )
        else:
            self._publish_status(
                f"depth_control_3d: approaching depth={self._z:.2f}m target={target:.2f}m "
                f"err={ez:.3f}m z_d={target:.2f}"
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DepthControlMission3d()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
