"""General Multi-Object 3D World Tracker in NED (`WorldObjectTracker`).

Mission-agnostic: fuses asynchronous
  - Ping360 motion-unwarped `SonarCluster`s -> horizontal `(N, E)` + velocity `(vn, ve)`,
  - Camera 3D `CameraWorldRay`s -> high-precision cross-ray bearing + metric depth `D`
    (plus monocular range if object class width is configured),
  - Frontscan `FrontScanFeatures` -> sharp radial range when nose points at a track,
into persistent 3D `TrackedObject`s in world NED.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Dict, List, Optional, Sequence, Tuple

from .frontscan import FrontScanFeatures
from .ping360 import SonarCluster
from .pose_sync import SensorExtrinsics, TimedPose, sensor_ray_to_ned, wrap_to_pi
from .vision import CameraProjector, CameraWorldRay


@dataclass
class WorldTrackerConfig:
    nominal_depth_m: float = 1.00
    min_depth_m: float = 0.25
    max_depth_m: float = 3.50
    association_gate_m: float = 1.25
    camera_bearing_gate_deg: float = 16.0
    frontscan_half_beam_deg: float = 4.5
    # Filter gains (alpha-beta in horizontal NED + complementary depth):
    alpha_sonar_pos: float = 0.45
    beta_sonar_vel: float = 0.12
    max_target_speed_mps: float = 0.60
    alpha_cam_bearing: float = 0.50
    alpha_cam_range: float = 0.20
    alpha_cam_depth: float = 0.38
    alpha_frontscan_range: float = 0.35
    # Track lifecycle (tuned so tracks survive slow 115200-baud Ping360 sweeps):
    confidence_decay_per_s: float = 0.06
    prune_timeout_s: float = 10.0
    max_tracks: int = 16
    # Optional known physical width/diameter (m) per class_id for camera-only seeding/ranging:
    known_class_widths_m: Dict[int, float] = field(default_factory=dict)


@dataclass
class TrackedObject:
    track_id: int
    class_id: int  # 0 = unclassified acoustic reflector; >0 = visual class_id
    n: float
    e: float
    d: float
    vn: float = 0.0
    ve: float = 0.0
    radius_m: float = 0.15
    confidence: float = 0.35
    sonar_hits: int = 0
    camera_hits: int = 0
    frontscan_hits: int = 0
    last_update_t: float = 0.0


class WorldObjectTracker:
    """Multi-target 3D NED tracker shared across all perception missions."""

    def __init__(self, cfg: Optional[WorldTrackerConfig] = None) -> None:
        self.cfg = cfg or WorldTrackerConfig()
        self._tracks: List[TrackedObject] = []
        self._next_id: int = 1
        self._last_t: Optional[float] = None
        self._last_frontscan_hit: Optional[Tuple[float, float]] = None  # (t, range_m)

    @property
    def tracks(self) -> Sequence[TrackedObject]:
        return self._tracks

    def step_time(self, now: float) -> List[TrackedObject]:
        """Propagate track kinematics `(vn, ve)`, decay confidence, and prune dead tracks."""
        if self._last_t is not None and now > self._last_t:
            dt = min(1.0, now - self._last_t)
            for tr in self._tracks:
                tr.n += tr.vn * dt
                tr.e += tr.ve * dt
                # Gently bleed velocity toward 0 without fresh updates so static buoys don't drift.
                tr.vn *= max(0.0, 1.0 - 0.5 * dt)
                tr.ve *= max(0.0, 1.0 - 0.5 * dt)
                tr.confidence = max(
                    0.0, tr.confidence - self.cfg.confidence_decay_per_s * dt
                )
        # Measurements arrive stamped with their capture time, which can be older than the
        # latest update. Never move the clock backwards, or velocities get re-integrated.
        if self._last_t is None or now > self._last_t:
            self._last_t = now
        self._tracks = [
            tr
            for tr in self._tracks
            if (now - tr.last_update_t) <= self.cfg.prune_timeout_s
            and (tr.confidence > 0.05 or (now - tr.last_update_t) <= 1.5)
        ]
        return list(self._tracks)

    def best_track(
        self, class_id: Optional[int] = None, min_confidence: float = 0.25
    ) -> Optional[TrackedObject]:
        """Return highest-confidence active track (optionally filtered by class_id)."""
        candidates = [
            tr
            for tr in self._tracks
            if tr.confidence >= min_confidence
            and (class_id is None or class_id < 0 or tr.class_id == class_id)
        ]
        if not candidates:
            return None
        candidates.sort(key=lambda tr: tr.confidence, reverse=True)
        return candidates[0]

    def update_sonar_clusters(
        self, stamp: float, clusters: Sequence[SonarCluster]
    ) -> None:
        """Associate and fuse motion-unwarped Ping360 clusters into 3D tracks."""
        self.step_time(stamp)
        matched_tracks = set()

        for cl in clusters:
            best_idx: Optional[int] = None
            best_dist = self.cfg.association_gate_m
            for idx, tr in enumerate(self._tracks):
                if idx in matched_tracks:
                    continue
                dist = math.hypot(cl.n - tr.n, cl.e - tr.e)
                if dist <= best_dist:
                    best_dist = dist
                    best_idx = idx

            conf_boost = min(0.40, 0.12 + 0.04 * cl.hits)
            if best_idx is not None:
                matched_tracks.add(best_idx)
                tr = self._tracks[best_idx]
                dt_raw = stamp - tr.last_update_t
                dt_meas = max(0.05, dt_raw)
                rn = cl.n - tr.n
                re = cl.e - tr.e
                a = self.cfg.alpha_sonar_pos
                b = self.cfg.beta_sonar_vel
                tr.n += a * rn
                tr.e += a * re
                # Velocity only from forward-moving measurements: a late stamp has no valid
                # interval, and clamping it would inflate velocity.
                if 0.0 < dt_raw <= 2.5:
                    tr.vn += (b / dt_meas) * rn
                    tr.ve += (b / dt_meas) * re
                    spd = math.hypot(tr.vn, tr.ve)
                    if spd > self.cfg.max_target_speed_mps:
                        scale = self.cfg.max_target_speed_mps / spd
                        tr.vn *= scale
                        tr.ve *= scale
                tr.radius_m = 0.7 * tr.radius_m + 0.3 * cl.radius_m
                tr.confidence = min(1.0, tr.confidence + conf_boost)
                tr.sonar_hits += 1
                tr.last_update_t = max(tr.last_update_t, stamp)
            elif len(self._tracks) < self.cfg.max_tracks:
                self._tracks.append(
                    TrackedObject(
                        track_id=self._next_id,
                        class_id=0,
                        n=cl.n,
                        e=cl.e,
                        d=self.cfg.nominal_depth_m,
                        radius_m=cl.radius_m,
                        confidence=min(0.50, 0.25 + 0.03 * cl.hits),
                        sonar_hits=1,
                        last_update_t=stamp,
                    )
                )
                self._next_id += 1

    def update_camera_ray(
        self, ray: CameraWorldRay, projector: CameraProjector
    ) -> Optional[TrackedObject]:
        """Fuse a 3D camera ray with an existing sonar/visual track (or seed if range known)."""
        self.step_time(ray.t)
        ox, oy, oz = ray.origin_ned
        dn, de, _ = ray.dir_ned
        horiz_norm = math.hypot(dn, de)
        if horiz_norm < 1e-4:
            return None
        ux, uy = dn / horiz_norm, de / horiz_norm

        known_w = self.cfg.known_class_widths_m.get(ray.class_id)
        r_slant = (
            projector.estimate_slant_range(ray, known_w)
            if known_w is not None
            else None
        )
        r_h_cam = (r_slant * horiz_norm) if r_slant is not None else None

        # Find closest track in bearing (prefer matching class_id or unclassified sonar track 0):
        max_ang = math.radians(self.cfg.camera_bearing_gate_deg)
        best_tr: Optional[TrackedObject] = None
        best_cost = 1e9
        for tr in self._tracks:
            if tr.class_id not in (0, ray.class_id) and ray.class_id != 0:
                continue
            rel_n = tr.n - ox
            rel_e = tr.e - oy
            dist_h = math.hypot(rel_n, rel_e)
            if dist_h < 0.25:
                continue
            ang_err = abs(wrap_to_pi(math.atan2(rel_e, rel_n) - ray.bearing_ned))
            if ang_err > max_ang:
                continue
            cross_m = dist_h * math.sin(ang_err)
            if cross_m > self.cfg.association_gate_m:
                continue
            class_bonus = -0.05 if (tr.class_id == ray.class_id and ray.class_id > 0) else 0.0
            cost = ang_err + 0.05 * dist_h + class_bonus
            if cost < best_cost:
                best_cost = cost
                best_tr = tr

        if best_tr is None:
            # Seed a brand-new track if monocular width range OR recent Frontscan range exists:
            seed_r = r_h_cam
            if (
                seed_r is None
                and self._last_frontscan_hit is not None
                and abs(ray.t - self._last_frontscan_hit[0]) <= 0.6
            ):
                seed_r = self._last_frontscan_hit[1]
            if seed_r is None or len(self._tracks) >= self.cfg.max_tracks:
                return None
            d_seed = max(
                self.cfg.min_depth_m,
                min(self.cfg.max_depth_m, oz + seed_r * ray.vertical_slope),
            )
            seeded = TrackedObject(
                track_id=self._next_id,
                class_id=ray.class_id,
                n=ox + seed_r * ux,
                e=oy + seed_r * uy,
                d=d_seed,
                radius_m=0.5 * known_w if known_w else 0.15,
                confidence=max(0.30, 0.45 * ray.confidence),
                camera_hits=1,
                last_update_t=ray.t,
            )
            self._next_id += 1
            self._tracks.append(seeded)
            return seeded

        # Promote unclassified acoustic track to visual class_id!
        if best_tr.class_id == 0 and ray.class_id > 0:
            best_tr.class_id = ray.class_id

        rel_n = best_tr.n - ox
        rel_e = best_tr.e - oy
        r_along = rel_n * ux + rel_e * uy
        if r_along <= 0.25:
            return None

        # Cross-ray lateral bearing correction:
        px, py = -uy, ux
        cross_err = rel_n * px + rel_e * py
        a_lat = self.cfg.alpha_cam_bearing * ray.confidence
        best_tr.n -= a_lat * cross_err * px
        best_tr.e -= a_lat * cross_err * py

        # Optional along-ray monocular width correction:
        if r_h_cam is not None and abs(r_h_cam - r_along) <= self.cfg.association_gate_m:
            dr = self.cfg.alpha_cam_range * ray.confidence * (r_h_cam - r_along)
            best_tr.n += dr * ux
            best_tr.e += dr * uy
            r_along += dr

        # Resolve metric object depth D using fused horizontal range * camera vertical slope:
        d_meas = max(
            self.cfg.min_depth_m,
            min(self.cfg.max_depth_m, oz + r_along * ray.vertical_slope),
        )
        best_tr.d += self.cfg.alpha_cam_depth * ray.confidence * (d_meas - best_tr.d)
        best_tr.confidence = min(1.0, best_tr.confidence + 0.18 * ray.confidence)
        best_tr.camera_hits += 1
        best_tr.last_update_t = max(best_tr.last_update_t, ray.t)
        return best_tr

    def update_frontscan(
        self,
        feat: FrontScanFeatures,
        auv_pose: TimedPose,
        extrinsics: SensorExtrinsics = SensorExtrinsics(),
    ) -> Optional[TrackedObject]:
        """Refine radial range of whichever track lies inside Frontscan's forward beam."""
        self.step_time(feat.t)
        if feat.strongest_range_m is None:
            return None
        self._last_frontscan_hit = (feat.t, feat.strongest_range_m)

        origin, dir_ned = sensor_ray_to_ned(auv_pose, extrinsics, (1.0, 0.0, 0.0))
        horiz = math.hypot(dir_ned[0], dir_ned[1])
        if horiz < 1e-4:
            return None
        beam_yaw = math.atan2(dir_ned[1], dir_ned[0])
        half_beam = math.radians(self.cfg.frontscan_half_beam_deg)

        best: Optional[TrackedObject] = None
        best_err_r = 0.0
        best_ang = half_beam
        for tr in self._tracks:
            rel_n = tr.n - origin[0]
            rel_e = tr.e - origin[1]
            exp_r = math.hypot(rel_n, rel_e)
            if exp_r < 0.35:
                continue
            ang = abs(wrap_to_pi(math.atan2(rel_e, rel_n) - beam_yaw))
            err_r = feat.strongest_range_m - exp_r
            if ang <= best_ang and abs(err_r) <= 0.90:
                best, best_err_r, best_ang = tr, err_r, ang
        if best is None:
            return None

        gain = self.cfg.alpha_frontscan_range
        best.n += gain * best_err_r * math.cos(beam_yaw)
        best.e += gain * best_err_r * math.sin(beam_yaw)
        best.confidence = min(1.0, best.confidence + 0.10)
        best.frontscan_hits += 1
        best.last_update_t = max(best.last_update_t, feat.t)
        return best
