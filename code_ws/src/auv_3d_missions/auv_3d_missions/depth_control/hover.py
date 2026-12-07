"""Depth-hold / hover mission for 3D AUV guidance (auv_3d_pid_control)."""

from __future__ import annotations

import math
from typing import Optional

try:
    import rclpy
    from geometry_msgs.msg import Quaternion
    from nav_msgs.msg import Odometry
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.node import Node
    from std_msgs.msg import Float64MultiArray, String
except ImportError:  # unit tests without a sourced ROS workspace
    rclpy = None  # type: ignore[assignment]
    Quaternion = Odometry = ParameterDescriptor = None  # type: ignore[assignment,misc]
    Node = object  # type: ignore[assignment,misc]
    Float64MultiArray = String = None  # type: ignore[assignment,misc]


def yaw_from_quat(q: Quaternion) -> float:
    """Extract yaw (psi) from orientation quaternion (NED-friendly ZYX)."""
    x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


MAX_DEPTH_RAMP_LEAD = 0.30  # m; keeps z_ref from running far ahead if dive_speed > physical heave speed


def step_depth_ramp(
    current_z_ref: Optional[float],
    z: float,
    target_depth: float,
    dive_speed: float,
    dt: float,
) -> float:
    """Ramp depth setpoint z_ref from initial z toward target_depth at dive_speed (m/s).

    Also bounds how far z_ref can lead measured z so setting a very high dive_speed
    cannot dump a huge step error into the depth loop and cause overshoot.
    """
    z_f = float(z)
    tgt = float(target_depth)
    z_ref = z_f if current_z_ref is None else float(current_z_ref)
    dz = tgt - z_ref
    step = max(0.01, float(dive_speed)) * max(0.0, float(dt))
    if abs(dz) < 1e-6 or step <= 0.0:
        return z_ref
    if abs(dz) <= step:
        nxt = tgt
    else:
        nxt = z_ref + math.copysign(step, dz)
    # Bound lead relative to actual depth in the direction of motion.
    if tgt >= z_f:
        nxt = min(nxt, min(tgt, z_f + MAX_DEPTH_RAMP_LEAD))
    else:
        nxt = max(nxt, max(tgt, z_f - MAX_DEPTH_RAMP_LEAD))
    return float(nxt)


class DepthControlMission3d(Node):
    """
    Hover / depth-hold: regulate NED z to target_depth (positive down = depth).

    Publishes:
      - /guidance/depth_reference  [z_d, phi_d, theta_d, psi_d]
        ramped at mission dive_speed (m/s); controller closes depth and holds XY/yaw.
    """

    def __init__(self) -> None:
        super().__init__("depth_control_mission_3d")
        loose = ParameterDescriptor(dynamic_typing=True)

        self.declare_parameter("odom_topic", "navigation/odometry")
        self.declare_parameter("depth_reference_topic", "/guidance/depth_reference")
        self.declare_parameter("status_topic", "/mission/status")

        self.declare_parameter("target_depth", 1.0, loose)
        self.declare_parameter("dive_speed", 0.15, loose)
        self.declare_parameter("depth_tolerance", 0.08, loose)

        odom_topic = str(self.get_parameter("odom_topic").value)
        depth_reference_topic = str(self.get_parameter("depth_reference_topic").value)
        status_topic = str(self.get_parameter("status_topic").value)

        self._z: Optional[float] = None
        self._z_ref: Optional[float] = None
        self._psi_hold: Optional[float] = None
        self._last_t = self.get_clock().now()

        self._depth_ref_pub = self.create_publisher(
            Float64MultiArray, depth_reference_topic, 10
        )
        self._status_pub = self.create_publisher(String, status_topic, 10)
        self._odom_sub = self.create_subscription(Odometry, odom_topic, self._on_odom, 10)
        self._timer = self.create_timer(0.05, self._on_timer)

        self.get_logger().info(
            f"depth_control_mission_3d ready — target_depth="
            f"{float(self.get_parameter('target_depth').value):.3f} m "
            f"dive_speed={float(self.get_parameter('dive_speed').value):.2f} m/s; "
            f"publishes {depth_reference_topic}"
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

        now = self.get_clock().now()
        dt = (now - self._last_t).nanoseconds * 1e-9
        self._last_t = now
        if dt <= 0.0 or dt > 0.5:
            dt = 0.05

        target = float(self.get_parameter("target_depth").value)
        v_dive = float(self.get_parameter("dive_speed").value)
        tol = float(self.get_parameter("depth_tolerance").value)
        psi_d = float(self._psi_hold)

        self._z_ref = step_depth_ramp(self._z_ref, self._z, target, v_dive, dt)

        depth_msg = Float64MultiArray()
        depth_msg.data = [self._z_ref, 0.0, 0.0, psi_d]
        self._depth_ref_pub.publish(depth_msg)

        ez = self._z - target
        if abs(ez) <= tol and abs(self._z_ref - target) < 1e-6:
            self._publish_status(
                f"depth_control_3d: holding depth={self._z:.2f}m target={target:.2f}m err={ez:.3f}m"
            )
        else:
            self._publish_status(
                f"depth_control_3d: approaching depth={self._z:.2f}m target={target:.2f}m "
                f"err={ez:.3f}m z_d={self._z_ref:.2f}"
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DepthControlMission3d()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
