#!/usr/bin/env python3
"""Depth-on-z PID controller → /auv/thruster_cmd (geometry allocation).

Inputs:
  - navigation/odometry
  - /guidance/depth_reference  [z_d, phi_d, theta_d, psi_d]  (depth target)
  - /guidance/pose_reference   [x_d, y_d, z_d, phi, theta, psi] (pose mode: SK / dwell)
  - /guidance/reference        [u_d, v_d, psi_d]  (speed mode: LOS / ILOS, as 2D)
  - /guidance/xy_enable        Bool — arm XY (mission sets after depth gate)
  - /guidance/safety_ok        Bool — FrontScan keep-out (auv_safety); XY hold while false
  - /guidance/nav_ok           Bool — nav integrity (auv_nav_integrity); neutral thrusters while false

Depth is regulated HERE (kp_z on z error) in every mode; missions publish z_d, not w_d.
XY mode, same rule as the 2D controller: fresh pose_reference wins, else a fresh
speed reference, else (depth control) hold XY where that mission started.
Safety (auv_safety /guidance/safety_ok):
  - Until the first message: fail-open (desk without safety still moves).
  - After that: sticky last value (no timeout reopen if the node dies mid-inhibit).
  - While blocked: latch current XY and pose-hold there so mission refs cannot walk
    ahead (2D and 3D missions share this controller-side contract).
Nav integrity (/guidance/nav_ok):
  - Until the first message: fail-open.
  - After that: sticky. While false: force neutral thrusters (odom untrusted — no XY hold).
"""

from __future__ import annotations

import math
from typing import Optional

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool, Float64MultiArray, Int32MultiArray

from auv_3d_pid_control.allocation import DEFAULT_A, allocate_pwm
from auv_3d_pid_control.controller import (
    AxisLimits,
    DepthPidController,
    PidGains,
    PoseRef,
    PoseState,
    SpeedGains,
)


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


class ControllerPidNode(Node):
    def __init__(self) -> None:
        super().__init__("controller_pid")

        self.declare_parameter("odom_topic", "navigation/odometry")
        self.declare_parameter("depth_reference_topic", "/guidance/depth_reference")
        self.declare_parameter("pose_reference_topic", "/guidance/pose_reference")
        self.declare_parameter("xy_enable_topic", "/guidance/xy_enable")
        self.declare_parameter("safety_ok_topic", "/guidance/safety_ok")
        self.declare_parameter("nav_ok_topic", "/guidance/nav_ok")
        self.declare_parameter("reference_topic", "/guidance/reference")
        self.declare_parameter("thruster_topic", "/auv/thruster_cmd")
        self.declare_parameter("axis_cmd_topic", "/control/axis_cmd")
        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("hold_xy", True)
        self.declare_parameter("learn_hydro", True)
        self.declare_parameter("command_timeout_sec", 1.0)
        self.declare_parameter("max_xy_speed", 0.25)  # NED m/s safety cap on sliding setpoint
        self.declare_parameter("heave_priority_depth", 0.25)

        # Gains (dwell defaults)
        for name, default in (
            ("kp_xy", 16.97),
            ("kd_xy", 0.0),
            ("kp_z", 10.0),
            ("kd_z", 0.0),
            ("ki_z", 0.004),
            ("heave_bias", 0.0),
            ("z_integral_limit", 50.0),
            ("kp_yaw", 0.884),
            ("kd_yaw", 0.530),
            ("kp_roll", 1.60),
            ("kd_roll", 0.0),
            ("ki_roll", 0.05),
            ("kp_pitch", 0.0),
            ("kd_pitch", 0.0),
            ("ki_pitch", 0.05),
            ("hydro_max", 0.3),
        ):
            self.declare_parameter(name, default)

        # Speed mode (2D heading_speed_controller law and wet gains)
        _sg = SpeedGains()
        for name in SpeedGains.__dataclass_fields__:
            self.declare_parameter(name, float(getattr(_sg, name)))

        for name, default in (
            ("lim_surge", 0.85),
            ("lim_sway", 0.85),
            ("lim_heave", 2.50),
            ("lim_roll", 1.0),
            ("lim_pitch", 0.20),
            ("lim_yaw", 0.53),
            ("thruster_cap", 1.0),
        ):
            self.declare_parameter(name, default)

        self.declare_parameter("pwm_neutral", 1500)
        self.declare_parameter("pwm_span", 300.0)
        self.declare_parameter("pwm_deadband", 0.0)
        self.declare_parameter("pwm_min", 1200)
        self.declare_parameter("pwm_max", 1800)

        self._ctrl = DepthPidController(
            gains=self._load_gains(),
            limits=self._load_limits(),
            speed_gains=self._load_speed_gains(),
            hold_xy=bool(self.get_parameter("hold_xy").value),
            learn_hydro=bool(self.get_parameter("learn_hydro").value),
            max_xy_speed=float(self.get_parameter("max_xy_speed").value),
            heave_priority_depth=float(self.get_parameter("heave_priority_depth").value),
        )
        self._A = DEFAULT_A.copy()

        self._state: Optional[PoseState] = None
        self._ref = PoseRef()
        self._speed_ref: tuple[float, float] = (0.0, 0.0)
        self._speed_psi = 0.0
        self._xy_enable = False
        self._safety_ok = True  # fail-open until auv_safety publishes once
        self._safety_seen = False
        self._nav_ok = True  # fail-open until auv_nav_integrity publishes once
        self._nav_ok_seen = False
        self._safety_hold_xy: Optional[tuple[float, float]] = None
        self._psi_hold: Optional[float] = None
        self._depth_t: Optional[Time] = None
        self._pose_t: Optional[Time] = None
        self._speed_t: Optional[Time] = None
        self._xy_enable_t: Optional[Time] = None
        self._safety_ok_t: Optional[Time] = None
        self._depth_only_xy: Optional[tuple[float, float]] = None
        self._mode = "idle"
        self._last_t = self.get_clock().now()

        self._thr_pub = self.create_publisher(
            Int32MultiArray, str(self.get_parameter("thruster_topic").value), 10
        )
        self._axis_pub = self.create_publisher(
            Float64MultiArray, str(self.get_parameter("axis_cmd_topic").value), 10
        )
        self.create_subscription(
            Odometry, str(self.get_parameter("odom_topic").value), self._on_odom, 10
        )
        self.create_subscription(
            Float64MultiArray,
            str(self.get_parameter("depth_reference_topic").value),
            self._on_depth_ref,
            10,
        )
        self.create_subscription(
            Float64MultiArray,
            str(self.get_parameter("pose_reference_topic").value),
            self._on_pose_ref,
            10,
        )
        self.create_subscription(
            Bool,
            str(self.get_parameter("xy_enable_topic").value),
            self._on_xy_enable,
            10,
        )
        self.create_subscription(
            Bool,
            str(self.get_parameter("safety_ok_topic").value),
            self._on_safety_ok,
            10,
        )
        self.create_subscription(
            Bool,
            str(self.get_parameter("nav_ok_topic").value),
            self._on_nav_ok,
            10,
        )
        self.create_subscription(
            Float64MultiArray,
            str(self.get_parameter("reference_topic").value),
            self._on_speed_ref,
            10,
        )
        period = 1.0 / max(1e-3, float(self.get_parameter("rate_hz").value))
        self.create_timer(period, self._on_timer)
        self.get_logger().info(
            "PID depth-on-z controller up "
            f"(kp_z={float(self.get_parameter('kp_z').value)}, "
            f"heave_bias={float(self.get_parameter('heave_bias').value)})"
        )

    def _load_gains(self) -> PidGains:
        p = self.get_parameter
        return PidGains(
            kp_xy=float(p("kp_xy").value),
            kd_xy=float(p("kd_xy").value),
            kp_z=float(p("kp_z").value),
            kd_z=float(p("kd_z").value),
            ki_z=float(p("ki_z").value),
            heave_bias=float(p("heave_bias").value),
            z_integral_limit=float(p("z_integral_limit").value),
            kp_yaw=float(p("kp_yaw").value),
            kd_yaw=float(p("kd_yaw").value),
            kp_roll=float(p("kp_roll").value),
            kd_roll=float(p("kd_roll").value),
            ki_roll=float(p("ki_roll").value),
            kp_pitch=float(p("kp_pitch").value),
            kd_pitch=float(p("kd_pitch").value),
            ki_pitch=float(p("ki_pitch").value),
            hydro_max=float(p("hydro_max").value),
        )

    def _load_limits(self) -> AxisLimits:
        p = self.get_parameter
        return AxisLimits(
            surge=float(p("lim_surge").value),
            sway=float(p("lim_sway").value),
            heave=float(p("lim_heave").value),
            roll=float(p("lim_roll").value),
            pitch=float(p("lim_pitch").value),
            yaw=float(p("lim_yaw").value),
        )

    def _load_speed_gains(self) -> SpeedGains:
        return SpeedGains(
            **{
                name: float(self.get_parameter(name).value)
                for name in SpeedGains.__dataclass_fields__
            }
        )

    def _reload(self) -> None:
        self._ctrl.gains = self._load_gains()
        self._ctrl.limits = self._load_limits()
        self._ctrl.speed_gains = self._load_speed_gains()
        self._ctrl.hold_xy = bool(self.get_parameter("hold_xy").value)
        self._ctrl.learn_hydro = bool(self.get_parameter("learn_hydro").value)
        self._ctrl.max_xy_speed = float(self.get_parameter("max_xy_speed").value)
        self._ctrl.heave_priority_depth = float(
            self.get_parameter("heave_priority_depth").value
        )

    def _on_odom(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        roll, pitch, yaw = euler_from_quat(q.x, q.y, q.z, q.w)
        st = PoseState(
            x=float(msg.pose.pose.position.x),
            y=float(msg.pose.pose.position.y),
            z=float(msg.pose.pose.position.z),
            roll=roll,
            pitch=pitch,
            yaw=yaw,
            u=float(msg.twist.twist.linear.x),
            v=float(msg.twist.twist.linear.y),
            w=float(msg.twist.twist.linear.z),
            p=float(msg.twist.twist.angular.x),
            q=float(msg.twist.twist.angular.y),
            r=float(msg.twist.twist.angular.z),
        )
        self._state = st
        if self._psi_hold is None:
            self._psi_hold = st.yaw

    def _on_depth_ref(self, msg: Float64MultiArray) -> None:
        if len(msg.data) < 1:
            return
        self._ref.z = float(msg.data[0])
        if len(msg.data) >= 4:
            self._ref.roll = float(msg.data[1])
            self._ref.pitch = float(msg.data[2])
            self._ref.yaw = float(msg.data[3])
        elif self._psi_hold is not None:
            self._ref.yaw = float(self._psi_hold)
        self._depth_t = self.get_clock().now()

    def _on_pose_ref(self, msg: Float64MultiArray) -> None:
        # 3D: [x, y, z, phi, theta, psi]. 2D leftover on same topic: [x, y, psi]
        # — accept 3-vector so a mismatched stack still holds XY instead of going silent.
        if len(msg.data) >= 6:
            self._ref.x = float(msg.data[0])
            self._ref.y = float(msg.data[1])
            self._ref.z = float(msg.data[2])
            self._ref.roll = float(msg.data[3])
            self._ref.pitch = float(msg.data[4])
            self._ref.yaw = float(msg.data[5])
        elif len(msg.data) >= 3:
            self._ref.x = float(msg.data[0])
            self._ref.y = float(msg.data[1])
            self._ref.yaw = float(msg.data[2])
            # keep current depth/attitude refs (depth_reference still owns z)
        else:
            return
        self._pose_t = self.get_clock().now()

    def _on_speed_ref(self, msg: Float64MultiArray) -> None:
        if len(msg.data) < 3:
            self.get_logger().warn("Speed reference must be [u_d, v_d, psi_d].")
            return
        self._speed_ref = (float(msg.data[0]), float(msg.data[1]))
        self._speed_psi = float(msg.data[2])
        self._speed_t = self.get_clock().now()

    def _on_xy_enable(self, msg: Bool) -> None:
        self._xy_enable = bool(msg.data)
        self._xy_enable_t = self.get_clock().now()

    def _on_safety_ok(self, msg: Bool) -> None:
        self._safety_ok = bool(msg.data)
        self._safety_seen = True
        self._safety_ok_t = self.get_clock().now()

    def _on_nav_ok(self, msg: Bool) -> None:
        self._nav_ok = bool(msg.data)
        self._nav_ok_seen = True

    def _fresh(self, t: Optional[Time], now: Time, timeout: float) -> bool:
        return t is not None and (now - t).nanoseconds * 1e-9 <= timeout

    def _set_mode(self, mode: str) -> None:
        if mode != self._mode:
            self.get_logger().info(f"XY mode: {self._mode} -> {mode}")
            self._mode = mode

    def _publish_neutral(self) -> None:
        n = int(self.get_parameter("pwm_neutral").value)
        m = Int32MultiArray()
        m.data = [n] * 8
        self._thr_pub.publish(m)

    def _on_timer(self) -> None:
        if self._state is None:
            return
        # Nav integrity fault: odometry untrusted → full neutral (not XY hold).
        if self._nav_ok_seen and not self._nav_ok:
            self._set_mode("nav-fault")
            self._publish_neutral()
            return
        timeout = float(self.get_parameter("command_timeout_sec").value)
        now = self.get_clock().now()
        pose_ok = self._fresh(self._pose_t, now, timeout)
        speed_ok = self._fresh(self._speed_t, now, timeout)
        depth_ok = pose_ok or self._fresh(self._depth_t, now, timeout)
        if not depth_ok:
            self._set_mode("idle")
            self._depth_only_xy = None
            self._publish_neutral()
            return

        self._reload()
        dt = (now - self._last_t).nanoseconds * 1e-9
        self._last_t = now
        if dt <= 0.0 or dt > 0.5:
            dt = 0.05

        ref = PoseRef(
            x=self._ref.x,
            y=self._ref.y,
            z=self._ref.z,
            roll=self._ref.roll,
            pitch=self._ref.pitch,
            yaw=self._ref.yaw,
        )
        speed_ref: Optional[tuple[float, float]] = None
        if pose_ok:
            self._set_mode("pose")
            self._depth_only_xy = None
        elif speed_ok:
            self._set_mode("speed")
            self._depth_only_xy = None
            speed_ref = self._speed_ref
            ref.yaw = self._speed_psi
        else:
            self._set_mode("depth-only")
            if self._depth_only_xy is None:
                self._depth_only_xy = (self._state.x, self._state.y)
            ref.x, ref.y = self._depth_only_xy

        # XY arming: missions publish /guidance/xy_enable (depth gate); without it
        # (depth control) fall back to hold_xy.
        if self._fresh(self._xy_enable_t, now, timeout):
            xy_en = self._xy_enable
        else:
            xy_en = bool(self.get_parameter("hold_xy").value)

        # Always-on keep-out (auv_safety). Once seen, last value is sticky (no timeout
        # reopen). While blocked: latch current XY and hold there so mission pose/speed
        # refs cannot walk ahead and jump the vehicle when clearance returns.
        if self._safety_seen and not self._safety_ok:
            if self._safety_hold_xy is None:
                self._safety_hold_xy = (self._state.x, self._state.y)
            ref.x, ref.y = self._safety_hold_xy
            speed_ref = None
            xy_en = True
            self._set_mode("safety-hold")
        else:
            self._safety_hold_xy = None

        u = self._ctrl.step(self._state, ref, dt, xy_enable=xy_en, speed_ref=speed_ref)
        axis = Float64MultiArray()
        axis.data = [float(v) for v in u]
        self._axis_pub.publish(axis)

        res = allocate_pwm(
            u,
            A=self._A,
            thruster_cap=float(self.get_parameter("thruster_cap").value),
            neutral_us=int(self.get_parameter("pwm_neutral").value),
            span_us=float(self.get_parameter("pwm_span").value),
            deadband_us=float(self.get_parameter("pwm_deadband").value),
            min_us=int(self.get_parameter("pwm_min").value),
            max_us=int(self.get_parameter("pwm_max").value),
        )
        msg = Int32MultiArray()
        msg.data = res.pwm
        self._thr_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ControllerPidNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
