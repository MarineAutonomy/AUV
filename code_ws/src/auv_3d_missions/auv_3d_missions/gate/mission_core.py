"""3D Gate Pass-Through Mission state machine consuming the local `GateEstimate`.

Uses shared primitives from `auv_3d_missions.common.perception_behaviors` for `DIVE`,
`SEARCH`, and `REACQUIRE`, and adds gate-specific normal alignment and pass-through:
  `DIVE -> SEARCH -> APPROACH_STANDOFF -> ALIGN -> TRANSIT -> COMPLETE`
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Tuple

from auv_perception.pose_sync import TimedPose, wrap_to_pi

from ..common.perception_behaviors import (
    DiveGateHysteresis,
    PerceptionMissionStep,
    make_pose_step,
    reacquire_yaw_reference,
    search_sweep_reference,
)
from ..depth_control.hover import step_depth_ramp
from ..station_keeping.hold import step_xy_approach
from .assembler import GateEstimate


@dataclass
class GateMissionParams:
    search_depth_m: float = 1.00
    search_heading_deg: float = 0.0
    search_speed_mps: float = 0.10
    max_search_distance_m: float = 8.0
    search_sweep_deg: float = 25.0
    search_sweep_period_s: float = 10.0
    search_timeout_s: float = 60.0
    acquire_confidence: float = 0.55

    standoff_distance_m: float = 2.50
    approach_speed_mps: float = 0.18
    dive_speed_mps: float = 0.15
    standoff_switch_m: float = 0.45
    align_xy_tol_m: float = 0.16
    align_z_tol_m: float = 0.12
    align_yaw_tol_deg: float = 5.0
    align_settle_s: float = 1.2
    align_timeout_s: float = 25.0
    commit_confidence: float = 0.45
    require_corridor_clear: bool = True

    transit_speed_mps: float = 0.20
    exit_distance_m: float = 1.80
    exit_pos_tol_m: float = 0.25

    depth_gate_m: float = 0.20
    depth_lost_gate_m: float = 0.45
    lost_confidence_floor: float = 0.22
    estimate_stale_timeout_s: float = 2.5
    reacquire_timeout_s: float = 15.0


def standoff_point_ne(est: GateEstimate, standoff_distance_m: float) -> Tuple[float, float]:
    return (
        est.center_n - standoff_distance_m * math.cos(est.normal_yaw),
        est.center_e - standoff_distance_m * math.sin(est.normal_yaw),
    )


def exit_point_ne(est: GateEstimate, exit_distance_m: float) -> Tuple[float, float]:
    return (
        est.center_n + exit_distance_m * math.cos(est.normal_yaw),
        est.center_e + exit_distance_m * math.sin(est.normal_yaw),
    )


class GateMissionCore:
    """Maps `(TimedPose, Optional[GateEstimate])` into controller pose references."""

    def __init__(self, params: Optional[GateMissionParams] = None) -> None:
        self.params = params or GateMissionParams()
        self.phase: str = "DIVE"
        self._dive = DiveGateHysteresis(
            self.params.depth_gate_m, self.params.depth_lost_gate_m
        )
        self._origin_xy: Optional[Tuple[float, float]] = None
        self._xy_ref: Optional[Tuple[float, float]] = None
        self._z_ref: Optional[float] = None
        self._phase_elapsed_s: float = 0.0
        self._align_settled_s: float = 0.0
        self._locked_gate: Optional[GateEstimate] = None
        self._hold_pose: Optional[Tuple[float, float, float, float]] = None

    @property
    def locked_gate(self) -> Optional[GateEstimate]:
        return self._locked_gate

    def _enter(self, next_phase: str) -> None:
        if next_phase != self.phase:
            self.phase = next_phase
            self._phase_elapsed_s = 0.0
            self._align_settled_s = 0.0

    def _fresh_est(
        self, pose: TimedPose, est: Optional[GateEstimate]
    ) -> Optional[GateEstimate]:
        if est is None:
            return None
        if not est.frozen and (pose.t - est.t) > self.params.estimate_stale_timeout_s:
            return None
        return est

    def step(
        self,
        pose: TimedPose,
        gate_est: Optional[GateEstimate],
        dt: float,
        emergency_blocked: bool = False,
    ) -> PerceptionMissionStep:
        dt = max(0.0, float(dt))
        self._phase_elapsed_s += dt
        p = self.params
        est = self._fresh_est(pose, gate_est)
        blocked = emergency_blocked or (est is not None and est.emergency_blocked)

        if self._origin_xy is None:
            self._origin_xy = (pose.x, pose.y)
        if self._xy_ref is None:
            self._xy_ref = (pose.x, pose.y)

        # 1. DIVE
        if self.phase == "DIVE":
            z_t = p.search_depth_m
            self._z_ref = step_depth_ramp(self._z_ref, pose.z, z_t, p.dive_speed_mps, dt)
            xy_en = self._dive.update(pose.z, z_t)
            self._xy_ref = (pose.x, pose.y)
            if xy_en:
                self._origin_xy = (pose.x, pose.y)
                self._enter("SEARCH")
            return make_pose_step(
                "DIVE",
                pose.x,
                pose.y,
                self._z_ref,
                math.radians(p.search_heading_deg),
                False,
                f"z={pose.z:.2f}/{z_t:.2f}m",
            )

        # 2. SEARCH
        if self.phase == "SEARCH":
            if est is not None and est.confidence >= p.acquire_confidence:
                self._enter("APPROACH_STANDOFF")
            elif self._phase_elapsed_s >= p.search_timeout_s:
                self._hold_pose = (pose.x, pose.y, p.search_depth_m, pose.yaw)
                self._enter("ABORT_HOLD")

        if self.phase == "SEARCH":
            xy_en = self._dive.update(pose.z, p.search_depth_m)
            self._xy_ref, self._z_ref, yaw_cmd = search_sweep_reference(
                self._xy_ref,
                self._z_ref,
                self._origin_xy,
                pose,
                p.search_depth_m,
                p.search_heading_deg,
                0.0 if blocked else p.search_speed_mps,
                p.dive_speed_mps,
                p.max_search_distance_m,
                p.search_sweep_deg,
                p.search_sweep_period_s,
                self._phase_elapsed_s,
                xy_en,
                dt,
            )
            conf = est.confidence if est is not None else 0.0
            return make_pose_step(
                "SEARCH",
                self._xy_ref[0],
                self._xy_ref[1],
                self._z_ref,
                yaw_cmd,
                xy_en,
                f"conf={conf:.2f} t={self._phase_elapsed_s:.1f}s",
            )

        # 3. APPROACH_STANDOFF
        if self.phase == "APPROACH_STANDOFF":
            if est is None or est.confidence < p.lost_confidence_floor:
                self._hold_pose = (pose.x, pose.y, self._z_ref or pose.z, pose.yaw)
                self._enter("REACQUIRE")
            else:
                pre_n, pre_e = standoff_point_ne(est, p.standoff_distance_m)
                if math.hypot(pre_n - pose.x, pre_e - pose.y) <= p.standoff_switch_m:
                    self._enter("ALIGN")

        if self.phase == "APPROACH_STANDOFF":
            assert est is not None
            pre_n, pre_e = standoff_point_ne(est, p.standoff_distance_m)
            self._z_ref = step_depth_ramp(
                self._z_ref, pose.z, est.center_d, p.dive_speed_mps, dt
            )
            xy_en = self._dive.update(pose.z, est.center_d)
            if blocked:
                self._xy_ref = (pose.x, pose.y)
            else:
                self._xy_ref = step_xy_approach(
                    self._xy_ref, pose.x, pose.y, pre_n, pre_e, p.approach_speed_mps, dt, xy_en
                )
            dist_pre = math.hypot(pre_n - pose.x, pre_e - pose.y)
            bearing_gate = math.atan2(est.center_e - pose.y, est.center_n - pose.x)
            yaw_cmd = est.normal_yaw if dist_pre < 1.0 else bearing_gate
            return make_pose_step(
                "APPROACH_STANDOFF",
                self._xy_ref[0],
                self._xy_ref[1],
                self._z_ref,
                yaw_cmd,
                xy_en,
                f"d={dist_pre:.2f}m conf={est.confidence:.2f}",
            )

        # 4. ALIGN
        if self.phase == "ALIGN":
            if est is None or est.confidence < p.lost_confidence_floor:
                self._hold_pose = (pose.x, pose.y, self._z_ref or pose.z, pose.yaw)
                self._enter("REACQUIRE")
            else:
                pre_n, pre_e = standoff_point_ne(est, p.standoff_distance_m)
                self._z_ref = step_depth_ramp(
                    self._z_ref, pose.z, est.center_d, p.dive_speed_mps, dt
                )
                xy_en = self._dive.update(pose.z, est.center_d)
                self._xy_ref = step_xy_approach(
                    self._xy_ref, pose.x, pose.y, pre_n, pre_e, p.approach_speed_mps, dt, xy_en
                )

                xy_err = math.hypot(pre_n - pose.x, pre_e - pose.y)
                z_err = abs(est.center_d - pose.z)
                yaw_err = abs(wrap_to_pi(est.normal_yaw - pose.yaw))
                clear_ok = (not p.require_corridor_clear) or est.corridor_clear
                settled = (
                    xy_err <= p.align_xy_tol_m
                    and z_err <= p.align_z_tol_m
                    and yaw_err <= math.radians(p.align_yaw_tol_deg)
                    and est.confidence >= p.commit_confidence
                    and clear_ok
                    and not blocked
                )
                if settled:
                    self._align_settled_s += dt
                else:
                    self._align_settled_s = max(0.0, self._align_settled_s - 0.5 * dt)

                timed_out_ready = (
                    self._phase_elapsed_s >= p.align_timeout_s
                    and est.confidence >= p.commit_confidence
                    and clear_ok
                    and not blocked
                    and xy_err <= 2.0 * p.align_xy_tol_m
                    and yaw_err <= math.radians(max(12.0, 2.5 * p.align_yaw_tol_deg))
                )
                if self._align_settled_s >= p.align_settle_s or timed_out_ready:
                    self._locked_gate = GateEstimate(
                        t=pose.t,
                        center_n=est.center_n,
                        center_e=est.center_e,
                        center_d=est.center_d,
                        normal_yaw=est.normal_yaw,
                        corridor_clear=est.corridor_clear,
                        emergency_blocked=False,
                        confidence=est.confidence,
                        frozen=True,
                    )
                    self._enter("TRANSIT")
                elif self._phase_elapsed_s >= p.align_timeout_s:
                    self._hold_pose = (pose.x, pose.y, est.center_d, pose.yaw)
                    self._enter("ABORT_HOLD")
                else:
                    return make_pose_step(
                        "ALIGN",
                        self._xy_ref[0],
                        self._xy_ref[1],
                        self._z_ref,
                        est.normal_yaw,
                        xy_en,
                        f"xy={xy_err:.2f}m yaw={math.degrees(yaw_err):.1f}deg "
                        f"settle={self._align_settled_s:.1f}/{p.align_settle_s:.1f}s",
                    )

        # 5. TRANSIT (NED-locked straight line through gate center to exit point)
        if self.phase == "TRANSIT":
            gate = self._locked_gate or est
            assert gate is not None
            ex_n, ex_e = exit_point_ne(gate, p.exit_distance_m)
            self._z_ref = step_depth_ramp(
                self._z_ref, pose.z, gate.center_d, p.dive_speed_mps, dt
            )
            xy_en = self._dive.update(pose.z, gate.center_d)
            if blocked:
                self._xy_ref = (pose.x, pose.y)
            else:
                self._xy_ref = step_xy_approach(
                    self._xy_ref, pose.x, pose.y, ex_n, ex_e, p.transit_speed_mps, dt, xy_en
                )

            along_past = (pose.x - gate.center_n) * math.cos(gate.normal_yaw) + (
                pose.y - gate.center_e
            ) * math.sin(gate.normal_yaw)
            dist_exit = math.hypot(ex_n - pose.x, ex_e - pose.y)
            if (
                dist_exit <= p.exit_pos_tol_m
                and along_past >= (p.exit_distance_m - p.exit_pos_tol_m)
            ):
                self._hold_pose = (ex_n, ex_e, gate.center_d, gate.normal_yaw)
                self._enter("COMPLETE")
            else:
                return make_pose_step(
                    "TRANSIT",
                    self._xy_ref[0],
                    self._xy_ref[1],
                    self._z_ref,
                    gate.normal_yaw,
                    xy_en,
                    f"s={along_past:+.2f}m rem={dist_exit:.2f}m",
                )

        # 6. REACQUIRE
        if self.phase == "REACQUIRE":
            hx, hy, hz, hyaw = self._hold_pose or (pose.x, pose.y, pose.z, pose.yaw)
            if est is not None and est.confidence >= p.acquire_confidence:
                self._xy_ref = (pose.x, pose.y)
                self._enter("APPROACH_STANDOFF")
            elif self._phase_elapsed_s >= p.reacquire_timeout_s:
                self._enter("ABORT_HOLD")
            else:
                xy_en = self._dive.update(pose.z, hz)
                yaw_scan = reacquire_yaw_reference(
                    hyaw, p.search_sweep_deg, p.search_sweep_period_s, self._phase_elapsed_s
                )
                return make_pose_step(
                    "REACQUIRE",
                    hx,
                    hy,
                    hz,
                    yaw_scan,
                    xy_en,
                    f"t={self._phase_elapsed_s:.1f}s",
                )

        # 7. COMPLETE or ABORT_HOLD
        hx, hy, hz, hyaw = self._hold_pose or (pose.x, pose.y, pose.z, pose.yaw)
        xy_en = self._dive.update(pose.z, hz)
        detail = (
            f"passed gate holding ({hx:.2f}, {hy:.2f}, {hz:.2f})"
            if self.phase == "COMPLETE"
            else f"holding safe pose ({hx:.2f}, {hy:.2f}, {hz:.2f})"
        )
        return make_pose_step(self.phase, hx, hy, hz, hyaw, xy_en, detail)
