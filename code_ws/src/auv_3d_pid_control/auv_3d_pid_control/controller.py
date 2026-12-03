"""Depth-on-z PD/PI + buoyancy (dwell_control_fg Controller).

Mission provides pose/depth setpoints. This module regulates:
  - world x,y (position hold)
  - world z / depth directly (NOT heave-rate tracking)
  - roll, pitch, yaw

Why not heave-rate: the old ROS stack put depth→w in the mission and only
tracked body velocity in the controller. That splits the depth loop and needs
a well-tuned outer P. Dwell (and this package) close depth inside control:
  Fz ~ kp_z*(z_d - z) - kd_z*w + ki_z*∫e + heave_bias
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


def wrap_pi(a: float) -> float:
    return float(np.arctan2(np.sin(a), np.cos(a)))


def rot_zyx(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Body←world? We need R_nb: body vectors from world, and R such that v_w = R @ v_b.

    ZYX intrinsic = yaw, pitch, roll on body. SciPy from_euler('ZYX',[yaw,pitch,roll])
    gives R that maps body→world for our NED convention (same as dwell).
    """
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    # R_nb (body to NED/world)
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
    # body linear / angular rates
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
    hold_xy: bool = True
    learn_hydro: bool = True

    z_integral: float = 0.0
    c_hat: np.ndarray = field(default_factory=lambda: np.zeros(3))

    def reset(self) -> None:
        self.z_integral = 0.0
        self.c_hat = np.zeros(3)

    def step(self, state: PoseState, ref: PoseRef, dt: float) -> np.ndarray:
        g = self.gains
        R = rot_zyx(state.roll, state.pitch, state.yaw)  # body → world
        vb = np.array([state.u, state.v, state.w], dtype=float)
        wb = np.array([state.p, state.q, state.r], dtype=float)
        vw = R @ vb
        ww = R @ wb

        ez = float(ref.z) - float(state.z)
        self.z_integral += ez * max(dt, 0.0)
        lim_i = float(g.z_integral_limit)
        self.z_integral = float(np.clip(self.z_integral, -lim_i, lim_i))

        if self.hold_xy:
            Fx = g.kp_xy * (ref.x - state.x) - g.kd_xy * vw[0]
            Fy = g.kp_xy * (ref.y - state.y) - g.kd_xy * vw[1]
        else:
            Fx = Fy = 0.0
        Fz = (
            g.kp_z * ez
            - g.kd_z * vw[2]
            + g.heave_bias
            + g.ki_z * self.z_integral
        )  # + = DOWN

        f_b = R.T @ np.array([Fx, Fy, Fz], dtype=float)

        roll_err = wrap_pi(ref.roll - state.roll)
        pitch_err = wrap_pi(ref.pitch - state.pitch)
        yaw_err = wrap_pi(ref.yaw - state.yaw)

        roll_cmd = g.kp_roll * roll_err - g.kd_roll * wb[0]
        pitch_cmd = g.kp_pitch * pitch_err - g.kd_pitch * wb[1]
        yaw_cmd = g.kp_yaw * yaw_err - g.kd_yaw * ww[2]

        # Hydrostatic moment cancel: M ≈ c × g_b, g_b = R^T * down
        gx, gy, gz = R[2, :]
        d_roll = np.array([0.0, gz, -gy])
        d_pitch = np.array([-gz, 0.0, gx])
        pitch_held = g.kp_pitch > 0.0
        if self.learn_hydro:
            roll_cmd -= float(d_roll @ self.c_hat)
            if pitch_held:
                pitch_cmd -= float(d_pitch @ self.c_hat)

        u = np.array(
            [f_b[0], f_b[1], f_b[2], roll_cmd, pitch_cmd, yaw_cmd], dtype=float
        )
        lim = self.limits.as_array()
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
