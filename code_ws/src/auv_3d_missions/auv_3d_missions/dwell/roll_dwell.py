"""DWELL mission: initial hold, then N cycles of (hold + roll -45° → 0° → 45°).

Uses auv_3d_pid_control pose/depth/xy_enable contract (no mission-side u/v/w).
"""

from __future__ import annotations

import math
from enum import Enum, auto
from typing import Optional, Tuple

from auv_3d_missions.station_keeping.hold import step_xy_approach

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


class Phase(Enum):
    WAIT_ODOM = auto()
    INITIAL_HOLD = auto()
    CYCLE_HOLD = auto()
    ROLL_NEG45 = auto()
    ROLL_0 = auto()
    ROLL_POS45 = auto()
    DONE = auto()


_ROLL_SEQ_DEG = (-45.0, 0.0, 45.0)


class DwellMission3d(Node):
    """
    Hold NED (x, y, z) with pitch/yaw setpoints; cycle roll setpoints.

    Publishes:
      /guidance/pose_reference  [x, y, z, phi, theta, psi]
      /guidance/depth_reference [z, phi, theta, psi]
      /guidance/xy_enable
    """

    def __init__(self) -> None:
        super().__init__("dwell_mission_3d")
        loose = ParameterDescriptor(dynamic_typing=True)

        self.declare_parameter("odom_topic", "navigation/odometry")
        self.declare_parameter("pose_reference_topic", "/guidance/pose_reference")
        self.declare_parameter("depth_reference_topic", "/guidance/depth_reference")
        self.declare_parameter("xy_enable_topic", "/guidance/xy_enable")
        self.declare_parameter("status_topic", "/mission/status")

        self.declare_parameter("target_x", 0.0, loose)
        self.declare_parameter("target_y", 0.0, loose)
        self.declare_parameter("target_z", 1.0, loose)
        self.declare_parameter("target_pitch_deg", 0.0, loose)
        self.declare_parameter("target_yaw_deg", 0.0, loose)
        self.declare_parameter("approach_speed", 0.15, loose)

        self.declare_parameter("initial_hold_s", 10.0, loose)
        self.declare_parameter("cycles", 1, loose)
        self.declare_parameter("cycle_hold_s", 10.0, loose)
        self.declare_parameter("roll_hold_s", 4.0, loose)

        self.declare_parameter("depth_gate", 0.20, loose)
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
        self._last_t = self.get_clock().now()

        self._phase = Phase.WAIT_ODOM
        self._phase_t0: Optional[float] = None
        self._cycle_i = 0
        self._roll_cmd_deg = 0.0
        self._xy_enable = False

        self._pose_ref_pub = self.create_publisher(Float64MultiArray, pose_topic, 10)
        self._depth_ref_pub = self.create_publisher(Float64MultiArray, depth_topic, 10)
        self._xy_enable_pub = self.create_publisher(Bool, xy_topic, 10)
        self._status_pub = self.create_publisher(String, status_topic, 10)
        self.create_subscription(Odometry, odom_topic, self._on_odom, 10)
        self.create_timer(0.05, self._on_timer)

        tx = float(self.get_parameter("target_x").value)
        ty = float(self.get_parameter("target_y").value)
        tz = float(self.get_parameter("target_z").value)
        n = int(self.get_parameter("cycles").value)
        t0 = float(self.get_parameter("initial_hold_s").value)
        self.get_logger().info(
            f"dwell_mission_3d ready — target=({tx:.3f},{ty:.3f},{tz:.3f}) "
            f"initial_hold={t0:.1f}s cycles={n} "
            f"(pose/depth/xy_enable for auv_3d_pid_control)"
        )

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _enter(self, phase: Phase) -> None:
        self._phase = phase
        self._phase_t0 = self._now()

    def _elapsed(self) -> float:
        if self._phase_t0 is None:
            return 0.0
        return max(0.0, self._now() - self._phase_t0)

    def _on_odom(self, msg: Odometry) -> None:
        self._x = float(msg.pose.pose.position.x)
        self._y = float(msg.pose.pose.position.y)
        self._z = float(msg.pose.pose.position.z)
        self._psi = yaw_from_quat(msg.pose.pose.orientation)

    def _publish_status(self, text: str) -> None:
        m = String()
        m.data = text
        self._status_pub.publish(m)

    def _update_xy_enable(self, tz: float) -> None:
        if self._z is None:
            return
        ez = abs(float(self._z) - tz)
        depth_gate = float(self.get_parameter("depth_gate").value)
        lost = float(self.get_parameter("depth_lost_gate").value)
        if not self._xy_enable:
            if ez <= depth_gate:
                self._xy_enable = True
        elif ez > lost:
            self._xy_enable = False

    def _publish_guidance(self, dt: float) -> None:
        assert self._x is not None and self._y is not None
        tx = float(self.get_parameter("target_x").value)
        ty = float(self.get_parameter("target_y").value)
        tz = float(self.get_parameter("target_z").value)
        theta_d = math.radians(float(self.get_parameter("target_pitch_deg").value))
        psi_d = wrap_pi(math.radians(float(self.get_parameter("target_yaw_deg").value)))
        phi_d = math.radians(self._roll_cmd_deg)
        v_app = float(self.get_parameter("approach_speed").value)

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

    def _advance_fsm(self) -> None:
        cycles = max(0, int(self.get_parameter("cycles").value))
        initial_hold = max(0.0, float(self.get_parameter("initial_hold_s").value))
        cycle_hold = max(0.0, float(self.get_parameter("cycle_hold_s").value))
        roll_hold = max(0.5, float(self.get_parameter("roll_hold_s").value))
        t = self._elapsed()

        if self._phase == Phase.WAIT_ODOM:
            self._enter(Phase.INITIAL_HOLD)
            self._roll_cmd_deg = 0.0
            self._cycle_i = 0
            return

        if self._phase == Phase.INITIAL_HOLD:
            self._roll_cmd_deg = 0.0
            if t >= initial_hold:
                if cycles <= 0:
                    self._enter(Phase.DONE)
                else:
                    self._enter(Phase.CYCLE_HOLD)
            return

        if self._phase == Phase.CYCLE_HOLD:
            self._roll_cmd_deg = 0.0
            if t >= cycle_hold:
                self._enter(Phase.ROLL_NEG45)
                self._roll_cmd_deg = _ROLL_SEQ_DEG[0]
            return

        if self._phase == Phase.ROLL_NEG45:
            self._roll_cmd_deg = _ROLL_SEQ_DEG[0]
            if t >= roll_hold:
                self._enter(Phase.ROLL_0)
                self._roll_cmd_deg = _ROLL_SEQ_DEG[1]
            return

        if self._phase == Phase.ROLL_0:
            self._roll_cmd_deg = _ROLL_SEQ_DEG[1]
            if t >= roll_hold:
                self._enter(Phase.ROLL_POS45)
                self._roll_cmd_deg = _ROLL_SEQ_DEG[2]
            return

        if self._phase == Phase.ROLL_POS45:
            self._roll_cmd_deg = _ROLL_SEQ_DEG[2]
            if t >= roll_hold:
                self._cycle_i += 1
                if self._cycle_i >= cycles:
                    self._enter(Phase.DONE)
                else:
                    self._enter(Phase.CYCLE_HOLD)
                    self._roll_cmd_deg = 0.0
            return

    def _on_timer(self) -> None:
        if self._x is None or self._y is None or self._z is None or self._psi is None:
            self._publish_status("dwell_3d: waiting for odometry")
            return

        now = self.get_clock().now()
        dt = (now - self._last_t).nanoseconds * 1e-9
        self._last_t = now
        if dt <= 0.0 or dt > 0.5:
            dt = 0.05

        if self._phase == Phase.WAIT_ODOM:
            self._advance_fsm()

        self._advance_fsm()
        self._publish_guidance(dt)

        cycles = max(0, int(self.get_parameter("cycles").value))
        phase = self._phase.name
        self._publish_status(
            f"dwell_3d: {phase} cycle={min(self._cycle_i + 1, max(cycles, 1))}/{cycles} "
            f"roll={self._roll_cmd_deg:.0f}° xy_en={int(self._xy_enable)} "
            f"t={self._elapsed():.1f}s "
            f"pos=({self._x:.2f},{self._y:.2f},{self._z:.2f})"
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DwellMission3d()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
