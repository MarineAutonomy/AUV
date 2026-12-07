"""2D station-keeping: ramp pose reference at mission approach_speed and hold target.

Guidance split:
  - ramp /guidance/pose_reference [x_ref, y_ref, psi] toward (target_x, target_y) at approach_speed
  - controller owns kp_xy / kd_xy regulation and the hard max_xy_speed safety cap
"""

from __future__ import annotations

import math
from typing import Optional, Tuple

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
    x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def step_xy_approach(
    current_ref: Optional[Tuple[float, float]],
    x: float,
    y: float,
    tx: float,
    ty: float,
    approach_speed: float,
    dt: float,
) -> Tuple[float, float]:
    """Ramp (x_ref, y_ref) from initial vehicle XY toward (tx, ty) at approach_speed (m/s)."""
    rx, ry = (float(x), float(y)) if current_ref is None else current_ref
    dx, dy = float(tx) - rx, float(ty) - ry
    dist = math.hypot(dx, dy)
    step = max(0.01, float(approach_speed)) * max(0.0, float(dt))
    if dist < 1e-6 or step <= 0.0:
        return rx, ry
    if dist <= step:
        return float(tx), float(ty)
    return float(rx + (step / dist) * dx), float(ry + (step / dist) * dy)


class StationKeepingMission2d(Node):
    """Hold a fixed absolute NED pose on the surface (no depth)."""

    def __init__(self) -> None:
        super().__init__("station_keeping_mission_2d")
        loose = ParameterDescriptor(dynamic_typing=True)

        self.declare_parameter("odom_topic", "navigation/odometry")
        self.declare_parameter("pose_reference_topic", "/guidance/pose_reference")
        self.declare_parameter("status_topic", "/mission/status")

        self.declare_parameter("target_x", 0.0, loose)  # North
        self.declare_parameter("target_y", 0.0, loose)  # East
        self.declare_parameter("target_yaw_deg", 0.0, loose)
        self.declare_parameter("approach_speed", 0.15, loose)  # m/s transit speed to hold point

        self.declare_parameter("pos_tolerance", 0.35, loose)
        self.declare_parameter("yaw_tolerance_deg", 10.0, loose)

        odom = str(self.get_parameter("odom_topic").value)
        pose_topic = str(self.get_parameter("pose_reference_topic").value)
        status_topic = str(self.get_parameter("status_topic").value)

        self._x: Optional[float] = None
        self._y: Optional[float] = None
        self._psi: Optional[float] = None
        self._xy_ref: Optional[Tuple[float, float]] = None
        self._last_t = self.get_clock().now()

        self._pose_ref_pub = self.create_publisher(Float64MultiArray, pose_topic, 10)
        self._status_pub = self.create_publisher(String, status_topic, 10)
        self.create_subscription(Odometry, odom, self._on_odom, 10)
        self.create_timer(0.05, self._on_timer)

        tx = float(self.get_parameter("target_x").value)
        ty = float(self.get_parameter("target_y").value)
        yaw_d = float(self.get_parameter("target_yaw_deg").value)
        v_app = float(self.get_parameter("approach_speed").value)
        self.get_logger().info(
            f"station_keeping_mission_2d ready — absolute NED "
            f"North={tx:.3f} East={ty:.3f} yaw={yaw_d:.1f}° approach={v_app:.2f}m/s; "
            f"publishes {pose_topic}"
        )

    def _on_odom(self, msg: Odometry) -> None:
        self._x = float(msg.pose.pose.position.x)
        self._y = float(msg.pose.pose.position.y)
        self._psi = yaw_from_quat(msg.pose.pose.orientation)

    def _on_timer(self) -> None:
        if self._x is None or self._y is None or self._psi is None:
            return

        now = self.get_clock().now()
        dt = (now - self._last_t).nanoseconds * 1e-9
        self._last_t = now
        if dt <= 0.0 or dt > 0.5:
            dt = 0.05

        tx = float(self.get_parameter("target_x").value)
        ty = float(self.get_parameter("target_y").value)
        psi_d = wrap_pi(math.radians(float(self.get_parameter("target_yaw_deg").value)))
        v_app = float(self.get_parameter("approach_speed").value)
        pos_tol = float(self.get_parameter("pos_tolerance").value)
        yaw_tol = math.radians(float(self.get_parameter("yaw_tolerance_deg").value))

        rx, ry = step_xy_approach(self._xy_ref, self._x, self._y, tx, ty, v_app, dt)
        self._xy_ref = (rx, ry)

        pose = Float64MultiArray()
        pose.data = [rx, ry, psi_d]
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
