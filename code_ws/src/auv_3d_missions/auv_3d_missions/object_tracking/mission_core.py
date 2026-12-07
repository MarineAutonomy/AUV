"""General 3D Object Tracking & Standoff Mission consuming `/perception/tracked_objects`.

Demonstrates how any non-gate perception task (buoy inspection, flare standoff, moving
target following) reuses the exact same `auv_perception` stack and `common` behaviours:
  `DIVE -> SEARCH -> APPROACH_STANDOFF -> TRACK_STANDOFF (-> COMPLETE if hold_duration_s > 0)`
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Sequence, Tuple

from auv_perception.pose_sync import TimedPose
from auv_perception.world_tracker import TrackedObject

from ..common.perception_behaviors import (
    DiveGateHysteresis,
    PerceptionMissionStep,
    make_pose_step,
    radial_standoff_point,
    reacquire_yaw_reference,
    search_sweep_reference,
)
from ..depth_control.hover import step_depth_ramp
from ..station_keeping.hold import step_xy_approach


@dataclass
class ObjectTrackMissionParams:
    target_class_id: int = -1  # -1 = track highest-confidence object of any class
    search_depth_m: float = 1.00
    search_heading_deg: float = 0.0
    search_speed_mps: float = 0.10
    max_search_distance_m: float = 8.0
    search_sweep_deg: float = 25.0
    search_sweep_period_s: float = 10.0
    search_timeout_s: float = 60.0
    acquire_confidence: float = 0.50

    standoff_distance_m: float = 1.80
    approach_speed_mps: float = 0.18
    dive_speed_mps: float = 0.15
    standoff_tol_m: float = 0.30
    # 0.0 = follow/track indefinitely; >0 = complete after holding standoff for N seconds:
    hold_duration_s: float = 0.0

    depth_gate_m: float = 0.20
    depth_lost_gate_m: float = 0.45
    lost_confidence_floor: float = 0.20
    track_stale_timeout_s: float = 2.5
    reacquire_timeout_s: float = 15.0


class ObjectTrackMissionCore:
    """State machine mapping `(TimedPose, Sequence[TrackedObject])` -> controller refs."""

    def __init__(self, params: Optional[ObjectTrackMissionParams] = None) -> None:
        self.params = params or ObjectTrackMissionParams()
        self.phase: str = "DIVE"
        self._dive = DiveGateHysteresis(
            self.params.depth_gate_m, self.params.depth_lost_gate_m
        )
        self._origin_xy: Optional[Tuple[float, float]] = None
        self._xy_ref: Optional[Tuple[float, float]] = None
        self._z_ref: Optional[float] = None
        self._phase_elapsed_s: float = 0.0
        self._settled_s: float = 0.0
        self._locked_track_id: Optional[int] = None
        self._hold_pose: Optional[Tuple[float, float, float, float]] = None

    def _enter(self, next_phase: str) -> None:
        if next_phase != self.phase:
            self.phase = next_phase
            self._phase_elapsed_s = 0.0
            self._settled_s = 0.0

    def _select_target(
        self, pose: TimedPose, tracks: Sequence[TrackedObject]
    ) -> Optional[TrackedObject]:
        p = self.params
        valid = [
            tr
            for tr in tracks
            if (pose.t - tr.last_update_t) <= p.track_stale_timeout_s
            and (p.target_class_id < 0 or tr.class_id == p.target_class_id)
        ]
        if not valid:
            return None
        if self._locked_track_id is not None:
            for tr in valid:
                if tr.track_id == self._locked_track_id and tr.confidence >= p.lost_confidence_floor:
                    return tr
        valid.sort(key=lambda tr: tr.confidence, reverse=True)
        return valid[0]

    def step(
        self,
        pose: TimedPose,
        tracks: Sequence[TrackedObject],
        dt: float,
        emergency_blocked: bool = False,
    ) -> PerceptionMissionStep:
        dt = max(0.0, float(dt))
        self._phase_elapsed_s += dt
        p = self.params
        target = self._select_target(pose, tracks)

        if self._origin_xy is None:
            self._origin_xy = (pose.x, pose.y)
        if self._xy_ref is None:
            self._xy_ref = (pose.x, pose.y)

        # 1. DIVE
        if self.phase == "DIVE":
            self._z_ref = step_depth_ramp(
                self._z_ref, pose.z, p.search_depth_m, p.dive_speed_mps, dt
            )
            xy_en = self._dive.update(pose.z, p.search_depth_m)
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
                f"z={pose.z:.2f}/{p.search_depth_m:.2f}m",
            )

        # 2. SEARCH
        if self.phase == "SEARCH":
            if target is not None and target.confidence >= p.acquire_confidence:
                self._locked_track_id = target.track_id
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
                0.0 if emergency_blocked else p.search_speed_mps,
                p.dive_speed_mps,
                p.max_search_distance_m,
                p.search_sweep_deg,
                p.search_sweep_period_s,
                self._phase_elapsed_s,
                xy_en,
                dt,
            )
            conf = target.confidence if target is not None else 0.0
            return make_pose_step(
                "SEARCH",
                self._xy_ref[0],
                self._xy_ref[1],
                self._z_ref,
                yaw_cmd,
                xy_en,
                f"conf={conf:.2f} t={self._phase_elapsed_s:.1f}s",
            )

        # 3. APPROACH_STANDOFF & 4. TRACK_STANDOFF
        if self.phase in ("APPROACH_STANDOFF", "TRACK_STANDOFF"):
            if target is None or target.confidence < p.lost_confidence_floor:
                self._hold_pose = (pose.x, pose.y, self._z_ref or pose.z, pose.yaw)
                self._enter("REACQUIRE")
            else:
                self._locked_track_id = target.track_id
                st_n, st_e, bearing = radial_standoff_point(
                    pose.x, pose.y, target.n, target.e, p.standoff_distance_m, pose.yaw
                )
                self._z_ref = step_depth_ramp(
                    self._z_ref, pose.z, target.d, p.dive_speed_mps, dt
                )
                xy_en = self._dive.update(pose.z, target.d)
                if emergency_blocked:
                    self._xy_ref = (pose.x, pose.y)
                else:
                    self._xy_ref = step_xy_approach(
                        self._xy_ref, pose.x, pose.y, st_n, st_e, p.approach_speed_mps, dt, xy_en
                    )

                dist_st = math.hypot(st_n - pose.x, st_e - pose.y)
                if self.phase == "APPROACH_STANDOFF" and dist_st <= p.standoff_tol_m:
                    self._enter("TRACK_STANDOFF")

                if self.phase == "TRACK_STANDOFF" and p.hold_duration_s > 0.0:
                    if dist_st <= p.standoff_tol_m:
                        self._settled_s += dt
                    if self._settled_s >= p.hold_duration_s:
                        self._hold_pose = (st_n, st_e, target.d, bearing)
                        self._enter("COMPLETE")

                if self.phase in ("APPROACH_STANDOFF", "TRACK_STANDOFF"):
                    return make_pose_step(
                        self.phase,
                        self._xy_ref[0],
                        self._xy_ref[1],
                        self._z_ref,
                        bearing,
                        xy_en,
                        f"id={target.track_id} cls={target.class_id} d_err={dist_st:.2f}m",
                    )

        # 5. REACQUIRE
        if self.phase == "REACQUIRE":
            hx, hy, hz, hyaw = self._hold_pose or (pose.x, pose.y, pose.z, pose.yaw)
            if target is not None and target.confidence >= p.acquire_confidence:
                self._locked_track_id = target.track_id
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

        # 6. COMPLETE or ABORT_HOLD
        hx, hy, hz, hyaw = self._hold_pose or (pose.x, pose.y, pose.z, pose.yaw)
        xy_en = self._dive.update(pose.z, hz)
        return make_pose_step(
            self.phase, hx, hy, hz, hyaw, xy_en, f"holding ({hx:.2f}, {hy:.2f}, {hz:.2f})"
        )
