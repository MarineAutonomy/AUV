"""Depth-on-z PD/PI + buoyancy (dwell_control_fg Controller).

Mission provides pose/depth setpoints. This module regulates:
  - XY in one of two modes (same contract as the 2D heading_speed_controller):
      pose mode:  world x,y via a SPEED-LIMITED sliding setpoint (station keeping)
      speed mode: body surge/sway speed u_d, v_d (LOS / ILOS point tracking)
  - world z / depth directly (NOT heave-rate tracking), in both modes
  - roll, pitch, yaw

Why not heave-rate: the old ROS stack put depth→w in the mission and only
tracked body velocity in the controller. That splits the depth loop and needs
a well-tuned outer P. Dwell (and this package) close depth inside control:
  Fz ~ kp_z*(z_d - z) - kd_z*w + ki_z*∫e + heave_bias

Why sliding XY: dumping a multi-metre absolute error into kp_xy saturates
horizontals for minutes and corrupts DVL/KF. The slide keeps PD error small.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

import numpy as np


def wrap_pi(a: float) -> float:
    return float(np.arctan2(np.sin(a), np.cos(a)))


def rot_zyx(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """R_nb: body → NED/world (ZYX yaw-pitch-roll)."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=float,
    )


@dataclass
class PidGains:
    kp_xy: float = 16.97
    kd_xy: float = 0.0
    kp_z: float = 10.0
    kd_z: float = 0.0
    ki_z: float = 0.004
    heave_bias: float = 0.0  # + = DOWN (z down)
    z_integral_limit: float = 50.0
    kp_yaw: float = 0.884
    kd_yaw: float = 0.530
    kp_roll: float = 1.60
    kd_roll: float = 0.0
    ki_roll: float = 0.05
    kp_pitch: float = 0.0
    kd_pitch: float = 0.0
    ki_pitch: float = 0.05
    hydro_max: float = 0.3


@dataclass
class SpeedGains:
    """Body surge/sway speed loop: same law, gains and units as 2D heading_speed_controller.

    cmd = u_d + kp*e + ki*∫e + kd*de/dt (clamped to max_*_speed) is a 2D-style
    normalised command; speed_cmd_to_force maps it to a 3D axis force so the
    horizontal thrusters see the same PWM as the 2D stack for the same cmd
    (2D k_surge_pwm=320 µs/unit; 3D 0.35355*pwm_span=106 µs/unit → ≈3.0).
    """

    kp_u: float = 1.6
    ki_u: float = 0.08
    kd_u: float = 0.10
    kp_v: float = 1.4
    ki_v: float = 0.08
    kd_v: float = 0.10
    u_integral_limit: float = 0.5
    v_integral_limit: float = 0.5
    max_surge_speed: float = 0.50
    max_sway_speed: float = 0.20
    speed_cmd_to_force: float = 3.0


@dataclass
class AxisLimits:
    surge: float = 0.85
    sway: float = 0.85
    heave: float = 2.50
    roll: float = 1.0
    pitch: float = 0.20
    yaw: float = 0.53

    def as_array(self) -> np.ndarray:
        return np.array(
            [self.surge, self.sway, self.heave, self.roll, self.pitch, self.yaw],
            dtype=float,
        )


@dataclass
class PoseRef:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0


@dataclass
class PoseState:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    u: float = 0.0
    v: float = 0.0
    w: float = 0.0
    p: float = 0.0
    q: float = 0.0
    r: float = 0.0


@dataclass
class DepthPidController:
    """World-force PD/PI → body axes [surge,sway,heave,roll,pitch,yaw]."""

    gains: PidGains = field(default_factory=PidGains)
    limits: AxisLimits = field(default_factory=AxisLimits)
    speed_gains: SpeedGains = field(default_factory=SpeedGains)
    hold_xy: bool = True
    learn_hydro: bool = True
    # Approach absolute XY at this NED speed (m/s); PD tracks the slide.
    max_xy_speed: float = 0.25
    # Extra heave-priority bleed (on top of mission xy_enable).
    heave_priority_depth: float = 0.25

    z_integral: float = 0.0
    c_hat: np.ndarray = field(default_factory=lambda: np.zeros(3))
    _xy_cmd: Optional[np.ndarray] = None  # sliding NED setpoint
    _xy_enabled_prev: bool = False
    _int_u: float = 0.0
    _int_v: float = 0.0
    _prev_u: Optional[float] = None
    _prev_v: Optional[float] = None

    def reset(self) -> None:
        self.z_integral = 0.0
        self.c_hat = np.zeros(3)
        self._xy_cmd = None
        self._xy_enabled_prev = False
        self._reset_speed()

    def _reset_speed(self) -> None:
        self._int_u = self._int_v = 0.0
        self._prev_u = self._prev_v = None

    def _speed_xy(
        self, state: PoseState, speed_ref: tuple[float, float], dt: float, xy_enable: bool
    ) -> tuple[float, float]:
        """Body (surge, sway) force from the 2D speed law; zero until XY is armed."""
        if not xy_enable:
            self._reset_speed()
            return 0.0, 0.0
        s = self.speed_gains
        u_d, v_d = float(speed_ref[0]), float(speed_ref[1])
        u_meas, v_meas = float(state.u), float(state.v)
        eu = u_d - u_meas
        ev = v_d - v_meas
        h = max(float(dt), 1e-3)
        self._int_u = float(np.clip(self._int_u + eu * h, -s.u_integral_limit, s.u_integral_limit))
        self._int_v = float(np.clip(self._int_v + ev * h, -s.v_integral_limit, s.v_integral_limit))
        # Derivative on measurement (-du/dt, -dv/dt) avoids kd kick on u_d/v_d setpoint steps.
        du = 0.0 if self._prev_u is None else (u_meas - self._prev_u) / h
        dv = 0.0 if self._prev_v is None else (v_meas - self._prev_v) / h
        self._prev_u, self._prev_v = u_meas, v_meas
        cu = u_d + s.kp_u * eu + s.ki_u * self._int_u - s.kd_u * du
        cv = v_d + s.kp_v * ev + s.ki_v * self._int_v - s.kd_v * dv
        cu = float(np.clip(cu, -s.max_surge_speed, s.max_surge_speed))
        cv = float(np.clip(cv, -s.max_sway_speed, s.max_sway_speed))
        return s.speed_cmd_to_force * cu, s.speed_cmd_to_force * cv

    def _slide_xy(self, state: PoseState, ref: PoseRef, dt: float, xy_enable: bool) -> tuple[float, float]:
        """Return (x_cmd, y_cmd) for the PD. Resets slide when XY arms."""
        if not xy_enable or not self.hold_xy:
            self._xy_cmd = np.array([state.x, state.y], dtype=float)
            self._xy_enabled_prev = False
            return float(state.x), float(state.y)

        if self._xy_cmd is None or not self._xy_enabled_prev:
            self._xy_cmd = np.array([state.x, state.y], dtype=float)
        self._xy_enabled_prev = True

        goal = np.array([ref.x, ref.y], dtype=float)
        delta = goal - self._xy_cmd
        dist = float(np.linalg.norm(delta))
        if dist < 1e-6 or dt <= 0.0:
            return float(self._xy_cmd[0]), float(self._xy_cmd[1])

        step = float(self.max_xy_speed) * float(dt)
        if dist <= step:
            self._xy_cmd = goal.copy()
        else:
            self._xy_cmd = self._xy_cmd + (step / dist) * delta
        return float(self._xy_cmd[0]), float(self._xy_cmd[1])

    def step(
        self,
        state: PoseState,
        ref: PoseRef,
        dt: float,
        *,
        xy_enable: bool = True,
        speed_ref: Optional[tuple[float, float]] = None,
    ) -> np.ndarray:
        """speed_ref=(u_d, v_d) selects speed mode for XY; None = pose mode (ref.x, ref.y)."""
        g = self.gains
        R = rot_zyx(state.roll, state.pitch, state.yaw)  # body → world
        vb = np.array([state.u, state.v, state.w], dtype=float)
        wb = np.array([state.p, state.q, state.r], dtype=float)
        vw = R @ vb
        ww = R @ wb

        ez = float(ref.z) - float(state.z)
        lim = self.limits.as_array()
        Fz_pd = g.kp_z * ez - g.kd_z * vw[2] + g.heave_bias
        Fz_pre = Fz_pd + g.ki_z * self.z_integral
        # Anti-windup: stop winding z_integral deeper into saturation during large dives/ascents
        # so fast depth steps or high dive speeds do not overshoot target depth.
        pushing_pos_sat = Fz_pre >= lim[2] and ez > 0.0
        pushing_neg_sat = Fz_pre <= -lim[2] and ez < 0.0
        if not (pushing_pos_sat or pushing_neg_sat):
            self.z_integral += ez * max(dt, 0.0)
            lim_i = float(g.z_integral_limit)
            self.z_integral = float(np.clip(self.z_integral, -lim_i, lim_i))

        Fx = Fy = 0.0  # world-frame pose-mode force
        Fu = Fv = 0.0  # body-frame speed-mode force
        if speed_ref is not None:
            # Next pose-mode entry restarts the slide from wherever the vehicle is.
            self._xy_cmd = None
            self._xy_enabled_prev = False
            Fu, Fv = self._speed_xy(state, speed_ref, dt, xy_enable)
        else:
            self._reset_speed()
            x_cmd, y_cmd = self._slide_xy(state, ref, dt, xy_enable)
            if self.hold_xy and xy_enable:
                Fx = g.kp_xy * (x_cmd - state.x) - g.kd_xy * vw[0]
                Fy = g.kp_xy * (y_cmd - state.y) - g.kd_xy * vw[1]

        Fz = Fz_pd + g.ki_z * self.z_integral  # + = DOWN

        # Pose mode bleeds XY while depth is still off, so station keeping
        # dives before it translates. Speed mode tracks the mission speed.
        # The mission already slows that speed as depth error grows, so a
        # second bleed here would stop the leg inside the accepted depth band.
        if speed_ref is None:
            gate = max(float(self.heave_priority_depth), 1e-3)
            xy_scale = float(np.clip(1.0 - abs(ez) / gate, 0.0, 1.0))
        else:
            xy_scale = 1.0
        Fx *= xy_scale
        Fy *= xy_scale

        f_b = R.T @ np.array([Fx, Fy, Fz], dtype=float)
        f_b[0] += Fu * xy_scale
        f_b[1] += Fv * xy_scale

        roll_err = wrap_pi(ref.roll - state.roll)
        pitch_err = wrap_pi(ref.pitch - state.pitch)
        yaw_err = wrap_pi(ref.yaw - state.yaw)

        roll_cmd = g.kp_roll * roll_err - g.kd_roll * wb[0]
        pitch_cmd = g.kp_pitch * pitch_err - g.kd_pitch * wb[1]
        yaw_cmd = g.kp_yaw * yaw_err - g.kd_yaw * ww[2]

        gx, gy, gz = R[2, :]
        d_roll = np.array([0.0, gz, -gy])
        d_pitch = np.array([-gz, 0.0, gx])
        pitch_held = g.kp_pitch > 0.0
        if self.learn_hydro:
            roll_cmd -= float(d_roll @ self.c_hat)
            if pitch_held:
                pitch_cmd -= float(d_pitch @ self.c_hat)

        if speed_ref is not None:
            # Speed mode is bounded by its own max_*_speed (same PWM ceiling as 2D);
            # lim_surge / lim_sway stay the pose-mode (station keeping) authority.
            s = self.speed_gains
            lim[0] = s.max_surge_speed * s.speed_cmd_to_force
            lim[1] = s.max_sway_speed * s.speed_cmd_to_force
        heave_frac = abs(float(f_b[2])) / max(float(lim[2]), 1e-6)
        roll_scale = float(np.clip(1.0 - 0.75 * heave_frac, 0.2, 1.0))
        roll_cmd *= roll_scale

        u = np.array(
            [f_b[0], f_b[1], f_b[2], roll_cmd, pitch_cmd, yaw_cmd], dtype=float
        )
        out = np.clip(u, -lim, lim)

        if self.learn_hydro and dt > 0.0:
            rate = np.zeros(3)
            if abs(u[3]) < lim[3]:
                rate -= g.ki_roll * roll_err * d_roll
            if pitch_held and abs(u[4]) < lim[4]:
                rate -= g.ki_pitch * pitch_err * d_pitch
            self.c_hat = np.clip(
                self.c_hat + rate * dt, -g.hydro_max, g.hydro_max
            )
        return out
