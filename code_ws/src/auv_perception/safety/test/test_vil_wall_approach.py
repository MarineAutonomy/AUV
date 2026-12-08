"""Vehicle-in-the-loop (offline): mission + safety + PID + simple plant vs a wall.

Test-only harness. Does not change production nodes. Uses the same libraries:
  - auv_safety.SafetySupervisor (FrontScan clearance)
  - auv_3d_pid_control.DepthPidController
  - mission-style pose approach (step_xy_approach)

Scenario:
  Vehicle starts at x=0, mission targets x=5 (through a wall at x=2.0).
  FrontScan range = wall_x - vehicle_x. When range < min_clearance, safety
  latches a pose-hold (same contract as controller_pid_node). Closest approach
  must stay outside the wall; after the wall is removed, the vehicle may resume.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np

from auv_3d_missions.station_keeping.hold import step_xy_approach
from auv_3d_pid_control.controller import (
    AxisLimits,
    DepthPidController,
    PidGains,
    PoseRef,
    PoseState,
)
from auv_safety.supervisor import SafetyConfig, SafetySupervisor


# --- synthetic FrontScan -------------------------------------------------------

def _profile_for_range_m(range_m: float, n: int = 600, span_m: float = 5.0) -> List[float]:
    """Noise floor + dense echo centered on range_m (same style as unit wall tests)."""
    prof = [-55.0] * n
    if not math.isfinite(range_m) or range_m <= 0.0 or range_m >= span_m:
        return prof
    bin_i = int((range_m / span_m) * n)
    bin_i = max(2, min(n - 4, bin_i))
    for i in range(bin_i, min(n, bin_i + 6)):
        prof[i] = -12.0
    return prof


# --- tiny plant ----------------------------------------------------------------

@dataclass
class Plant:
    """Very light NED plant: body surge/sway force → velocity → position."""

    x: float = 0.0
    y: float = 0.0
    z: float = 1.0
    yaw: float = 0.0
    u: float = 0.0
    v: float = 0.0
    w: float = 0.0
    mass: float = 8.0
    drag: float = 4.0

    def state(self) -> PoseState:
        return PoseState(
            x=self.x, y=self.y, z=self.z,
            roll=0.0, pitch=0.0, yaw=self.yaw,
            u=self.u, v=self.v, w=self.w,
            p=0.0, q=0.0, r=0.0,
        )

    def step(self, axis_cmd: np.ndarray, dt: float) -> None:
        # axis_cmd[0]=surge, [1]=sway, [2]=heave (body); yaw~0 so body≈NED for XY
        fu, fv, fz = float(axis_cmd[0]), float(axis_cmd[1]), float(axis_cmd[2])
        self.u += (fu / self.mass - self.drag / self.mass * self.u) * dt
        self.v += (fv / self.mass - self.drag / self.mass * self.v) * dt
        self.w += (fz / self.mass - self.drag / self.mass * self.w) * dt
        # Cap body speed so the VIL is readable (mission max_xy ~0.25)
        speed = math.hypot(self.u, self.v)
        if speed > 0.35:
            self.u *= 0.35 / speed
            self.v *= 0.35 / speed
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += (c * self.u - s * self.v) * dt
        self.y += (s * self.u + c * self.v) * dt
        self.z += self.w * dt


# --- controller-side safety hold (mirrors controller_pid_node contract) --------

@dataclass
class SafetyHoldGate:
    """Sticky safety_ok + XY latch. Same idea as production controller_pid_node."""

    safety_ok: bool = True
    safety_seen: bool = False
    hold_xy: Optional[Tuple[float, float]] = None

    def update_from_supervisor(self, ok: bool) -> None:
        self.safety_ok = bool(ok)
        self.safety_seen = True

    def apply(
        self,
        plant: Plant,
        mission_ref: PoseRef,
        mission_xy_enable: bool,
    ) -> Tuple[PoseRef, bool, Optional[Tuple[float, float]]]:
        """Returns (ctrl_ref, xy_enable, speed_ref)."""
        if self.safety_seen and not self.safety_ok:
            if self.hold_xy is None:
                self.hold_xy = (plant.x, plant.y)
            ref = PoseRef(
                x=self.hold_xy[0],
                y=self.hold_xy[1],
                z=mission_ref.z,
                roll=0.0,
                pitch=0.0,
                yaw=mission_ref.yaw,
            )
            return ref, True, None
        self.hold_xy = None
        return mission_ref, mission_xy_enable, None


def _run_vil(
    *,
    wall_x: float = 2.0,
    mission_target_x: float = 5.0,
    min_clearance_m: float = 0.80,
    duration_s: float = 25.0,
    dt: float = 0.05,
    remove_wall_after_s: Optional[float] = None,
) -> dict:
    plant = Plant(x=0.0, y=0.0, z=1.0)
    ctrl = DepthPidController(
        gains=PidGains(
            kp_xy=6.0, kd_xy=2.0, kp_z=8.0, kd_z=3.0, ki_z=0.0, heave_bias=0.0,
            kp_yaw=0.0, kd_yaw=0.0, kp_roll=0.0, kd_roll=0.0,
        ),
        limits=AxisLimits(surge=0.85, sway=0.85, heave=2.5),
        hold_xy=True,
        max_xy_speed=0.25,
        heave_priority_depth=0.05,
    )
    safety = SafetySupervisor(
        SafetyConfig(min_clearance_m=min_clearance_m, emergency_confirm_pings=2)
    )
    gate = SafetyHoldGate()

    xy_ref: Optional[Tuple[float, float]] = None
    t = 0.0
    min_range = 1e9
    max_x = -1e9
    blocked_samples = 0
    xs: List[float] = []

    while t < duration_s:
        wall_here = wall_x if (remove_wall_after_s is None or t < remove_wall_after_s) else None
        range_m = (wall_here - plant.x) if wall_here is not None else 4.5
        range_m = max(0.05, range_m)

        # FrontScan at 10 Hz-ish (every other 50 ms step ≈ every step is fine)
        st = safety.update_profile(
            t, 0, 5000, _profile_for_range_m(range_m if wall_here is not None else 4.5)
        )
        gate.update_from_supervisor(st.safety_ok)

        # Mission: always wants the far target (xy_enable true after "dive")
        xy_ref = step_xy_approach(
            xy_ref, plant.x, plant.y, mission_target_x, 0.0, 0.22, dt, xy_enable=True
        )
        mission_ref = PoseRef(x=xy_ref[0], y=xy_ref[1], z=1.0, yaw=0.0)

        ctrl_ref, xy_en, speed_ref = gate.apply(plant, mission_ref, True)
        u = ctrl.step(plant.state(), ctrl_ref, dt, xy_enable=xy_en, speed_ref=speed_ref)
        plant.step(u, dt)

        if wall_here is not None:
            min_range = min(min_range, wall_here - plant.x)
        max_x = max(max_x, plant.x)
        if gate.safety_seen and not gate.safety_ok:
            blocked_samples += 1
        xs.append(plant.x)
        t += dt

    return {
        "min_range": min_range,
        "max_x": max_x,
        "final_x": plant.x,
        "blocked_samples": blocked_samples,
        "xs": xs,
    }


def test_vil_mission_stops_before_wall():
    """Station-keeping-style approach into a wall: must not hit the wall."""
    wall_x = 2.0
    out = _run_vil(wall_x=wall_x, mission_target_x=5.0, min_clearance_m=0.80, duration_s=25.0)
    # Safety tripped
    assert out["blocked_samples"] > 20, out
    # Never contacts the wall (allow inertia past the soft clearance band)
    assert out["max_x"] < wall_x - 0.15, out
    assert out["min_range"] > 0.15, out
    # Held short of the mission target
    assert out["final_x"] < 1.9, out


def test_vil_without_safety_would_reach_near_wall_zone():
    """Sanity: same plant+mission with safety forced OK keeps advancing past clearance."""
    plant = Plant()
    ctrl = DepthPidController(
        gains=PidGains(kp_xy=6.0, kd_xy=2.0, kp_z=0.0, ki_z=0.0, heave_bias=0.0, kp_yaw=0.0, kp_roll=0.0),
        hold_xy=True,
        max_xy_speed=0.25,
        heave_priority_depth=0.05,
    )
    xy_ref = None
    dt = 0.05
    for _ in range(int(30.0 / dt)):
        xy_ref = step_xy_approach(xy_ref, plant.x, plant.y, 5.0, 0.0, 0.22, dt, True)
        u = ctrl.step(plant.state(), PoseRef(x=xy_ref[0], y=xy_ref[1], z=1.0), dt, xy_enable=True)
        plant.step(u, dt)
    # Without safety the vehicle crosses the would-be wall at x=2
    assert plant.x > 2.0, plant.x


def test_vil_wall_removed_allows_resume_toward_target():
    """After wall disappears, sticky clear lets mission continue past old wall_x."""
    out = _run_vil(
        wall_x=2.0,
        mission_target_x=5.0,
        min_clearance_m=0.80,
        duration_s=45.0,
        remove_wall_after_s=18.0,
    )
    assert out["blocked_samples"] > 20, out
    # Eventually past the old wall location once cleared
    assert out["final_x"] > 2.2, out
