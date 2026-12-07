"""Station-keeping mission: ramp to and hold a fixed absolute NED pose.

Guidance split:
  - dive to target_z with /guidance/xy_enable = false until |z - z*| <= depth_gate
  - once at depth, ramp /guidance/pose_reference [x_ref, y_ref, z*, φ*, θ*, ψ*] toward
    (target_x, target_y) at mission approach_speed (m/s)
  - controller owns regulation and the hard max_xy_speed safety cap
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
    from std_msgs.msg import Bool, Float64MultiArray, String
except ImportError:  # unit tests without a sourced ROS workspace
    rclpy = None  # type: ignore[assignment]
    Quaternion = Odometry = ParameterDescriptor = None  # type: ignore[assignment,misc]
    Node = object  # type: ignore[assignment,misc]
    Bool = Float64MultiArray = String = None  # type: ignore[assignment,misc]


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
    xy_enable: bool = True,
) -> Tuple[float, float]:
    """Ramp (x_ref, y_ref) toward (tx, ty) at approach_speed (m/s) while xy_enable is True.

    While xy_enable is False (diving / depth lost), anchors the reference at (x, y) so
    horizontal translation starts smoothly from the post-dive position once XY arms.
    """
    if not xy_enable:
        return float(x), float(y)
    rx, ry = (float(x), float(y)) if current_ref is None else current_ref
    dx, dy = float(tx) - rx, float(ty) - ry
    dist = math.hypot(dx, dy)
    step = max(0.01, float(approach_speed)) * max(0.0, float(dt))
    if dist < 1e-6 or step <= 0.0:
        return rx, ry
    if dist <= step:
        return float(tx), float(ty)
    return float(rx + (step / dist) * dx), float(ry + (step / dist) * dy)


class StationKeepingMission3d(Node):
    """
    Absolute pose in the KF magnetic NED frame (origin = your DVL/nav reset):
      x = North (m), y = East (m), z = Down / depth (m).

    Publishes:
      /guidance/pose_reference  [x_ref, y_ref, z*, phi*, theta*, psi*]
      /guidance/depth_reference [z*, phi*, theta*, psi*]
      /guidance/xy_enable       Bool — false until |z−z*| ≤ depth_gate
      /mission/status
    """

    def __init__(self) -> None:
        super().__init__("station_keeping_mission_3d")
        loose = ParameterDescriptor(dynamic_typing=True)

        self.declare_parameter("odom_topic", "navigation/odometry")
        self.declare_parameter("pose_reference_topic", "/guidance/pose_reference")
        self.declare_parameter("depth_reference_topic", "/guidance/depth_reference")
        self.declare_parameter("xy_enable_topic", "/guidance/xy_enable")
        self.declare_parameter("status_topic", "/mission/status")

        self.declare_parameter("target_x", 0.0, loose)  # North
        self.declare_parameter("target_y", 0.0, loose)  # East
        self.declare_parameter("target_z", 1.0, loose)  # Down
        self.declare_parameter("target_roll_deg", 0.0, loose)
        self.declare_parameter("target_pitch_deg", 0.0, loose)
        self.declare_parameter("target_yaw_deg", 0.0, loose)
        self.declare_parameter("approach_speed", 0.15, loose)  # m/s XY transit speed

        # Enable XY only after depth is close (surface translate fights dive).
        self.declare_parameter("depth_gate", 0.20, loose)
        self.declare_parameter("pos_tolerance", 0.30, loose)
        self.declare_parameter("yaw_tolerance_deg", 8.0, loose)
        # If depth is lost while translating, drop XY until depth recovers.
        self.declare_parameter("depth_lost_gate", 0.45, loose)

        odom_topic = str(self.get_parameter("odom_topic").value)
        pose_topic = str(self.get_parameter("pose_reference_topic").value)
        depth_topic = str(self.get_parameter("depth_reference_topic").value)
        xy_topic = str(self.get_parameter("xy_enable_topic").value)
        status_topic = str(self.get_parameter("status_topic").value)

        self._x: Optional[float] = None
        self._y: Optional[float] = None
        self._z: Optional[float] = None
        self._psi: Optional[float] = None
        self._xy_ref: Optional[Tuple[float, float]] = None
        self._xy_enable = False
        self._phase = "DIVE"  # status only: DIVE | GOTO | HOLD
        self._last_t = self.get_clock().now()

        self._pose_ref_pub = self.create_publisher(Float64MultiArray, pose_topic, 10)
        self._depth_ref_pub = self.create_publisher(Float64MultiArray, depth_topic, 10)
        self._xy_enable_pub = self.create_publisher(Bool, xy_topic, 10)
        self._status_pub = self.create_publisher(String, status_topic, 10)
        self.create_subscription(Odometry, odom_topic, self._on_odom, 10)
        self.create_timer(0.05, self._on_timer)

        tx = float(self.get_parameter("target_x").value)
        ty = float(self.get_parameter("target_y").value)
        tz = float(self.get_parameter("target_z").value)
        v_app = float(self.get_parameter("approach_speed").value)
        self.get_logger().info(
            f"station_keeping_mission_3d ready — absolute NED "
            f"North={tx:.3f} East={ty:.3f} depth={tz:.3f} approach={v_app:.2f}m/s; "
            f"xy_enable after depth_gate={float(self.get_parameter('depth_gate').value):.2f}m"
        )

    def _on_odom(self, msg: Odometry) -> None:
        self._x = float(msg.pose.pose.position.x)
        self._y = float(msg.pose.pose.position.y)
        self._z = float(msg.pose.pose.position.z)
        self._psi = yaw_from_quat(msg.pose.pose.orientation)

    def _desired_yaw(self) -> float:
        return wrap_pi(math.radians(float(self.get_parameter("target_yaw_deg").value)))

    def _update_xy_enable(self, tz: float) -> None:
        assert self._z is not None
        ez = abs(float(self._z) - tz)
        depth_gate = float(self.get_parameter("depth_gate").value)
        lost = float(self.get_parameter("depth_lost_gate").value)
        if not self._xy_enable:
            if ez <= depth_gate:
                self._xy_enable = True
                self.get_logger().info(
                    f"xy_enable=true (depth ok ez={ez:.3f}m) — translating to absolute target"
                )
        elif ez > lost:
            self._xy_enable = False
            self.get_logger().warn(
                f"xy_enable=false (depth lost ez={ez:.3f}m) — dive priority"
            )

    def _on_timer(self) -> None:
        if self._x is None or self._y is None or self._z is None or self._psi is None:
            return

        now = self.get_clock().now()
        dt = (now - self._last_t).nanoseconds * 1e-9
        self._last_t = now
        if dt <= 0.0 or dt > 0.5:
            dt = 0.05

        tx = float(self.get_parameter("target_x").value)
        ty = float(self.get_parameter("target_y").value)
        tz = float(self.get_parameter("target_z").value)
        phi_d = math.radians(float(self.get_parameter("target_roll_deg").value))
        theta_d = math.radians(float(self.get_parameter("target_pitch_deg").value))
        psi_d = self._desired_yaw()
        v_app = float(self.get_parameter("approach_speed").value)
        tol = float(self.get_parameter("pos_tolerance").value)
        yaw_tol = math.radians(float(self.get_parameter("yaw_tolerance_deg").value))
        depth_gate = float(self.get_parameter("depth_gate").value)

        self._update_xy_enable(tz)
        rx, ry = step_xy_approach(
            self._xy_ref if self._xy_enable else None,
            self._x,
            self._y,
            tx,
            ty,
            v_app,
            dt,
            xy_enable=self._xy_enable,
        )
        self._xy_ref = (rx, ry) if self._xy_enable else None

        pose = Float64MultiArray()
        pose.data = [rx, ry, tz, phi_d, theta_d, psi_d]
        self._pose_ref_pub.publish(pose)

        depth = Float64MultiArray()
        depth.data = [tz, phi_d, theta_d, psi_d]
        self._depth_ref_pub.publish(depth)

        en = Bool()
        en.data = bool(self._xy_enable)
        self._xy_enable_pub.publish(en)

        ex_n = tx - self._x
        ey_e = ty - self._y
        ez = float(self._z) - tz
        err_xy = math.hypot(ex_n, ey_e)
        yaw_err = abs(wrap_pi(psi_d - float(self._psi)))

        if not self._xy_enable:
            self._phase = "DIVE"
        elif err_xy <= tol and abs(ez) <= depth_gate and yaw_err <= yaw_tol:
            self._phase = "HOLD"
        else:
            self._phase = "GOTO"

        st = String()
        st.data = (
            f"station_keeping_3d: {self._phase} xy_en={int(self._xy_enable)} "
            f"NED=({self._x:.2f}N,{self._y:.2f}E,{self._z:.2f}D) "
            f"tgt=({tx:.2f}N,{ty:.2f}E,{tz:.2f}D) "
            f"err_xy={err_xy:.2f}m ez={ez:+.2f}m yaw_err={math.degrees(yaw_err):.1f}°"
            + (" HOLDING" if self._phase == "HOLD" else "")
        )
        self._status_pub.publish(st)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = StationKeepingMission3d()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
