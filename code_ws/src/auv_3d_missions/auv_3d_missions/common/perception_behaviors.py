"""Reusable behaviours shared by all 3D perception missions (gate, buoy, object tracking).

Provides:
  - `PerceptionMissionStep`: unified pose-mode output for `auv_3d_pid_control`.
  - `DiveGateHysteresis`: manages `xy_enable` gating (`depth_gate_m` / `depth_lost_gate_m`).
  - `search_sweep_step`: slow forward advance along `search_heading_deg` with sinusoidal
    yaw sweep `+/- search_sweep_deg`.
  - `radial_standoff_point`: computes a standoff point `d_standoff` away from any `(N, E)`
    target along the vehicle-to-target line of sight (for general 3D objects without an
    intrinsic surface normal).
  - `reacquire_sweep_step`: holds a fixed NED pose while sweeping yaw on target dropout.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Tuple

from auv_perception.pose_sync import TimedPose, wrap_to_pi

from ..depth_control.hover import step_depth_ramp
from ..station_keeping.hold import step_xy_approach


@dataclass(frozen=True)
class PerceptionMissionStep:
    phase: str
    pose_ref: Tuple[float, float, float, float, float, float]
    depth_ref: Tuple[float, float, float, float]
    xy_enable: bool
    status: str


def make_pose_step(
    phase: str,
    x_ref: float,
    y_ref: float,
    z_ref: float,
    yaw_ref: float,
    xy_enable: bool,
    detail: str,
    roll_ref: float = 0.0,
    pitch_ref: float = 0.0,
) -> PerceptionMissionStep:
    yw = wrap_to_pi(yaw_ref)
    return PerceptionMissionStep(
        phase=phase,
        pose_ref=(x_ref, y_ref, z_ref, roll_ref, pitch_ref, yw),
        depth_ref=(z_ref, roll_ref, pitch_ref, yw),
        xy_enable=xy_enable,
        status=f"{phase}: {detail}",
    )


class DiveGateHysteresis:
    """Shared depth-gate arming with hysteresis (`depth_gate_m` vs `depth_lost_gate_m`)."""

    def __init__(self, depth_gate_m: float = 0.20, depth_lost_gate_m: float = 0.45) -> None:
        self.depth_gate_m = depth_gate_m
        self.depth_lost_gate_m = depth_lost_gate_m
        self.xy_enable: bool = False

    def update(self, z: float, z_target: float) -> bool:
        err = abs(z - z_target)
        if not self.xy_enable and err <= self.depth_gate_m:
            self.xy_enable = True
        elif self.xy_enable and err > self.depth_lost_gate_m:
            self.xy_enable = False
        return self.xy_enable


def search_sweep_reference(
    xy_ref: Tuple[float, float],
    z_ref: Optional[float],
    origin_xy: Tuple[float, float],
    pose: TimedPose,
    search_depth_m: float,
    search_heading_deg: float,
    search_speed_mps: float,
    dive_speed_mps: float,
    max_search_distance_m: float,
    search_sweep_deg: float,
    search_sweep_period_s: float,
    phase_elapsed_s: float,
    xy_enable: bool,
    dt: float,
) -> Tuple[Tuple[float, float], float, float]:
    """Return `(next_xy_ref, next_z_ref, yaw_ref)` for a forward + yaw-sweeping search."""
    next_z = step_depth_ramp(z_ref, pose.z, search_depth_m, dive_speed_mps, dt)
    hdg = math.radians(search_heading_deg)
    end_n = origin_xy[0] + max_search_distance_m * math.cos(hdg)
    end_e = origin_xy[1] + max_search_distance_m * math.sin(hdg)
    next_xy = step_xy_approach(
        xy_ref, pose.x, pose.y, end_n, end_e, search_speed_mps, dt, xy_enable
    )
    omega = 2.0 * math.pi / max(2.0, search_sweep_period_s)
    sweep = math.radians(search_sweep_deg) * math.sin(omega * phase_elapsed_s)
    return next_xy, next_z, wrap_to_pi(hdg + sweep)


def radial_standoff_point(
    auv_x: float,
    auv_y: float,
    target_n: float,
    target_e: float,
    standoff_distance_m: float,
    fallback_yaw: float = 0.0,
) -> Tuple[float, float, float]:
    """Return `(standoff_n, standoff_e, bearing_to_target)` at distance `standoff_distance_m`."""
    dn = target_n - auv_x
    de = target_e - auv_y
    dist = math.hypot(dn, de)
    if dist < 1e-3:
        bearing = fallback_yaw
    else:
        bearing = math.atan2(de, dn)
    st_n = target_n - standoff_distance_m * math.cos(bearing)
    st_e = target_e - standoff_distance_m * math.sin(bearing)
    return st_n, st_e, bearing


def reacquire_yaw_reference(
    base_yaw: float,
    sweep_deg: float,
    sweep_period_s: float,
    phase_elapsed_s: float,
) -> float:
    omega = 2.0 * math.pi / max(2.0, sweep_period_s)
    return wrap_to_pi(
        base_yaw + math.radians(sweep_deg) * math.sin(omega * phase_elapsed_s)
    )
