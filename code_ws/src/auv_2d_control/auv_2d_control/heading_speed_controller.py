"""Planar 2D controller: velocity path (LOS/ILOS) + pose station-keeping."""

from __future__ import annotations

import math
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Float64MultiArray


def wrap_to_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def ned_error_to_body(ex_n: float, ey_e: float, psi: float) -> Tuple[float, float]:
    c, s = math.cos(psi), math.sin(psi)
    return c * ex_n + s * ey_e, -s * ex_n + c * ey_e


class HeadingSpeedController(Node):
    """
    Dual guidance contract:

      /guidance/reference       [u_d, v_d, psi_d]     — LOS / ILOS (velocity)
      /guidance/pose_reference  [x_d, y_d, psi_d]     — station keeping (pose)

    Pose mode (like 3D depth on z): mission sets absolute NED (x,y,yaw);
    controller closes with kp_xy / kd_xy (+ yaw PID).

    Publishes /control/cmd_vel (Twist).
    """

    def __init__(self) -> None:
        super().__init__("heading_speed_controller")

        self.declare_parameter("odom_topic", "navigation/odometry")
        self.declare_parameter("reference_topic", "/guidance/reference")
        self.declare_parameter("pose_reference_topic", "/guidance/pose_reference")
        self.declare_parameter("safety_ok_topic", "/guidance/safety_ok")
        self.declare_parameter("nav_ok_topic", "/guidance/nav_ok")
        self.declare_parameter("cmd_topic", "/control/cmd_vel")
        self.declare_parameter("command_timeout_sec", 1.0)

        # Velocity-mode gains (path tracking)
        self.declare_parameter("kp_yaw", 1.5)
        self.declare_parameter("kd_yaw", 0.25)
        self.declare_parameter("ki_yaw", 0.0)
        self.declare_parameter("kp_u", 1.0)
        self.declare_parameter("ki_u", 0.0)
        self.declare_parameter("kd_u", 0.0)
        self.declare_parameter("kp_v", 1.0)
        self.declare_parameter("ki_v", 0.0)
        self.declare_parameter("kd_v", 0.0)
        self.declare_parameter("max_yaw_rate", 0.6)
        self.declare_parameter("max_surge_speed", 0.30)
        self.declare_parameter("max_sway_speed", 0.20)
        self.declare_parameter("yaw_integral_limit", 0.8)
        self.declare_parameter("u_integral_limit", 0.5)
        self.declare_parameter("v_integral_limit", 0.5)

        # Pose-mode gains (station keeping) — same idea as 3D kp_z / kp_xy
        self.declare_parameter("kp_xy", 0.45)
        self.declare_parameter("kd_xy", 0.55)
        self.declare_parameter("max_xy_speed", 0.25)

        self._x: Optional[float] = None
        self._y: Optional[float] = None
        self._psi: Optional[float] = None
        self._u: float = 0.0
        self._v: float = 0.0
        self._r: float = 0.0

        self._u_d: float = 0.0
        self._v_d: float = 0.0
        self._psi_d: Optional[float] = None
        self._have_vel_ref = False
        self._last_vel_ref_t = self.get_clock().now()

        self._x_d: Optional[float] = None
        self._y_d: Optional[float] = None
        self._psi_pose_d: Optional[float] = None
        self._have_pose_ref = False
        self._last_pose_ref_t = self.get_clock().now()
        self._xy_cmd: Optional[Tuple[float, float]] = None

        self._int_yaw: float = 0.0
        self._int_u: float = 0.0
        self._int_v: float = 0.0
        self._prev_u_error: float = 0.0
        self._prev_v_error: float = 0.0
        self._last_t = self.get_clock().now()
        self._safety_ok = True
        self._safety_seen = False
        self._nav_ok = True
        self._nav_ok_seen = False
        self._safety_hold_xy: Optional[Tuple[float, float]] = None

        odom_topic = str(self.get_parameter("odom_topic").value)
        reference_topic = str(self.get_parameter("reference_topic").value)
        pose_topic = str(self.get_parameter("pose_reference_topic").value)
        safety_topic = str(self.get_parameter("safety_ok_topic").value)
        nav_ok_topic = str(self.get_parameter("nav_ok_topic").value)
        cmd_topic = str(self.get_parameter("cmd_topic").value)

        self._cmd_pub = self.create_publisher(Twist, cmd_topic, 10)
        self.create_subscription(Odometry, odom_topic, self._on_odom, 10)
        self.create_subscription(
            Float64MultiArray, reference_topic, self._on_velocity_reference, 10
        )
        self.create_subscription(
            Float64MultiArray, pose_topic, self._on_pose_reference, 10
        )
        self.create_subscription(Bool, safety_topic, self._on_safety_ok, 10)
        self.create_subscription(Bool, nav_ok_topic, self._on_nav_ok, 10)
        self.create_timer(0.05, self._on_timer)

        self.get_logger().info(
            f"heading_speed_controller (2D) | odom={odom_topic} "
            f"vel_ref={reference_topic} pose_ref={pose_topic} "
            f"safety={safety_topic} nav_ok={nav_ok_topic} cmd={cmd_topic}"
        )

    def _on_odom(self, msg: Odometry) -> None:
        self._x = float(msg.pose.pose.position.x)
        self._y = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        self._psi = yaw_from_quat(q.x, q.y, q.z, q.w)
        self._u = float(msg.twist.twist.linear.x)
        self._v = float(msg.twist.twist.linear.y)
        self._r = float(msg.twist.twist.angular.z)

    def _on_velocity_reference(self, msg: Float64MultiArray) -> None:
        if len(msg.data) < 3:
            self.get_logger().warn("Velocity reference must be [u_d, v_d, psi_d].")
            return
        self._u_d = float(msg.data[0])
        self._v_d = float(msg.data[1])
        self._psi_d = float(msg.data[2])
        self._have_vel_ref = True
        self._last_vel_ref_t = self.get_clock().now()

    def _on_pose_reference(self, msg: Float64MultiArray) -> None:
        # 2D mission: [x, y, psi]. 3D mission (same topic): [x, y, z, phi, theta, psi]
        # — using data[2] as yaw when len>=6 would treat depth as heading (wet-test bug).
        if len(msg.data) >= 6:
            self._x_d = float(msg.data[0])
            self._y_d = float(msg.data[1])
            self._psi_pose_d = float(msg.data[5])
        elif len(msg.data) >= 3:
            self._x_d = float(msg.data[0])
            self._y_d = float(msg.data[1])
            self._psi_pose_d = float(msg.data[2])
        else:
            self.get_logger().warn("Pose reference must be [x_d, y_d, psi_d] or 3D 6-vector.")
            return
        self._have_pose_ref = True
        self._last_pose_ref_t = self.get_clock().now()

    def _on_safety_ok(self, msg: Bool) -> None:
        self._safety_ok = bool(msg.data)
        self._safety_seen = True

    def _on_nav_ok(self, msg: Bool) -> None:
        self._nav_ok = bool(msg.data)
        self._nav_ok_seen = True

    def _publish_zero(self) -> None:
        self._cmd_pub.publish(Twist())

    def _yaw_rate_cmd(self, psi_d: float, dt: float) -> float:
        assert self._psi is not None
        kp = float(self.get_parameter("kp_yaw").value)
        kd = float(self.get_parameter("kd_yaw").value)
        ki_yaw = float(self.get_parameter("ki_yaw").value)
        max_yaw_rate = float(self.get_parameter("max_yaw_rate").value)
        lim_int_yaw = float(self.get_parameter("yaw_integral_limit").value)

        heading_error = wrap_to_pi(psi_d - self._psi)
        self._int_yaw += heading_error * dt
        self._int_yaw = max(-lim_int_yaw, min(lim_int_yaw, self._int_yaw))
        yaw_rate_cmd = kp * heading_error + ki_yaw * self._int_yaw - kd * self._r
        return max(-max_yaw_rate, min(max_yaw_rate, yaw_rate_cmd))

    def _slide_xy(self, x_goal: float, y_goal: float, dt: float) -> Tuple[float, float]:
        """Speed-limit the pose setpoint so large errors don't saturate."""
        assert self._x is not None and self._y is not None
        if self._xy_cmd is None:
            self._xy_cmd = (float(self._x), float(self._y))
        cx, cy = self._xy_cmd
        dx, dy = x_goal - cx, y_goal - cy
        dist = math.hypot(dx, dy)
        step = float(self.get_parameter("max_xy_speed").value) * max(dt, 0.0)
        if dist < 1e-6 or step <= 0.0:
            return cx, cy
        if dist <= step:
            self._xy_cmd = (x_goal, y_goal)
        else:
            self._xy_cmd = (cx + step * dx / dist, cy + step * dy / dist)
        return self._xy_cmd

    def _pose_mode_cmd(self, dt: float) -> Twist:
        assert (
            self._x is not None
            and self._y is not None
            and self._psi is not None
            and self._x_d is not None
            and self._y_d is not None
            and self._psi_pose_d is not None
        )
        kp_xy = float(self.get_parameter("kp_xy").value)
        kd_xy = float(self.get_parameter("kd_xy").value)
        max_xy = float(self.get_parameter("max_xy_speed").value)

        x_cmd, y_cmd = self._slide_xy(self._x_d, self._y_d, dt)
        ex_n = x_cmd - self._x
        ey_e = y_cmd - self._y
        ex_b, ey_b = ned_error_to_body(ex_n, ey_e, self._psi)

        surge = kp_xy * ex_b - kd_xy * self._u
        sway = kp_xy * ey_b - kd_xy * self._v
        surge = max(-max_xy, min(max_xy, surge))
        sway = max(-max_xy, min(max_xy, sway))

        cmd = Twist()
        cmd.linear.x = surge
        cmd.linear.y = sway
        cmd.angular.z = self._yaw_rate_cmd(self._psi_pose_d, dt)
        return cmd

    def _velocity_mode_cmd(self, dt: float) -> Twist:
        assert self._psi is not None and self._psi_d is not None
        kp_u = float(self.get_parameter("kp_u").value)
        ki_u = float(self.get_parameter("ki_u").value)
        kd_u = float(self.get_parameter("kd_u").value)
        kp_v = float(self.get_parameter("kp_v").value)
        ki_v = float(self.get_parameter("ki_v").value)
        kd_v = float(self.get_parameter("kd_v").value)
        max_surge = float(self.get_parameter("max_surge_speed").value)
        max_sway = float(self.get_parameter("max_sway_speed").value)
        lim_int_u = float(self.get_parameter("u_integral_limit").value)
        lim_int_v = float(self.get_parameter("v_integral_limit").value)

        u_error = self._u_d - self._u
        v_error = self._v_d - self._v
        self._int_u += u_error * dt
        self._int_v += v_error * dt
        self._int_u = max(-lim_int_u, min(lim_int_u, self._int_u))
        self._int_v = max(-lim_int_v, min(lim_int_v, self._int_v))

        d_u_error = (u_error - self._prev_u_error) / dt
        d_v_error = (v_error - self._prev_v_error) / dt
        self._prev_u_error = u_error
        self._prev_v_error = v_error

        surge_cmd = self._u_d + kp_u * u_error + ki_u * self._int_u + kd_u * d_u_error
        sway_cmd = self._v_d + kp_v * v_error + ki_v * self._int_v + kd_v * d_v_error
        surge_cmd = max(-max_surge, min(max_surge, surge_cmd))
        sway_cmd = max(-max_sway, min(max_sway, sway_cmd))

        cmd = Twist()
        cmd.linear.x = surge_cmd
        cmd.linear.y = sway_cmd
        cmd.angular.z = self._yaw_rate_cmd(self._psi_d, dt)
        return cmd

    def _on_timer(self) -> None:
        if self._psi is None or self._x is None or self._y is None:
            self._publish_zero()
            return

        timeout = float(self.get_parameter("command_timeout_sec").value)
        now = self.get_clock().now()
        pose_age = (now - self._last_pose_ref_t).nanoseconds * 1e-9
        vel_age = (now - self._last_vel_ref_t).nanoseconds * 1e-9
        pose_ok = self._have_pose_ref and pose_age <= timeout
        vel_ok = self._have_vel_ref and vel_age <= timeout

        if not pose_ok and not vel_ok:
            self._xy_cmd = None
            self._publish_zero()
            return

        # Nav integrity fault: odometry untrusted → zero cmd (not XY hold).
        if self._nav_ok_seen and not self._nav_ok:
            self._xy_cmd = None
            self._publish_zero()
            return

        dt = (now - self._last_t).nanoseconds * 1e-9
        self._last_t = now
        if dt <= 0.0 or dt > 0.5:
            dt = 0.05

        # auv_safety keep-out: sticky after first message. Hold current XY (pose mode)
        # so velocity missions cannot walk the setpoint ahead while blocked.
        if self._safety_seen and not self._safety_ok:
            if self._safety_hold_xy is None:
                self._safety_hold_xy = (float(self._x), float(self._y))
            self._x_d, self._y_d = self._safety_hold_xy
            self._psi_pose_d = float(self._psi)
            self._have_pose_ref = True
            self._last_pose_ref_t = now
            self._cmd_pub.publish(self._pose_mode_cmd(dt))
            return
        self._safety_hold_xy = None

        # Prefer pose when SK (or any pose publisher) is active.
        if pose_ok:
            self._cmd_pub.publish(self._pose_mode_cmd(dt))
        else:
            self._xy_cmd = None
            self._cmd_pub.publish(self._velocity_mode_cmd(dt))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = HeadingSpeedController()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
