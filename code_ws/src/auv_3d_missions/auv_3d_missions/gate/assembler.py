"""Gate-specific estimator: pairs generic `auv_perception` outputs into a gate pose.

Lives in the missions package on purpose. `auv_perception` publishes only task-agnostic
world-frame data (like `auv_navigation` publishes odometry):
  /perception/sonar_clusters  -> `SonarCluster`s (NED reflectors)
  /perception/camera_rays     -> `CameraWorldRay`s (NED bearing rays)
  /perception/range_rays      -> `RangeRay`s (Frontscan forward range along a NED beam)
Everything that knows what a "gate" is (width, post pairing, pass-through normal, open
corridor) is here.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Callable, Optional, Sequence, Tuple

from auv_perception.frontscan import RangeRay
from auv_perception.ping360 import SonarCluster
from auv_perception.pose_sync import SensorExtrinsics, TimedPose, sensor_origin_ned, wrap_to_pi
from auv_perception.vision import CameraProjector, CameraWorldRay


@dataclass
class GateAssemblerConfig:
    gate_width_m: float = 1.50
    width_tol_m: float = 0.35
    max_gap_fill_ratio: float = 0.35
    max_incidence_deg: float = 75.0
    nominal_depth_m: float = 1.00
    min_depth_m: float = 0.35
    max_depth_m: float = 2.80
    corridor_half_window_m: float = 0.45
    frontscan_half_beam_deg: float = 4.5
    alpha_sonar_pos: float = 0.45
    alpha_sonar_yaw: float = 0.40
    alpha_cam_bearing: float = 0.50
    alpha_cam_range: float = 0.18
    alpha_cam_depth: float = 0.35
    alpha_frontscan_range: float = 0.35
    max_innovation_m: float = 1.60
    confidence_decay_per_s: float = 0.06
    stale_reset_s: float = 10.0
    freeze_distance_m: float = 1.40
    gate_class_id: int = 1  # visual class filter (0 = accept any)


@dataclass(frozen=True)
class GatePairCandidate:
    t: float
    center_n: float
    center_e: float
    normal_yaw: float
    left_post_ne: Tuple[float, float]
    right_post_ne: Tuple[float, float]
    measured_width_m: float
    confidence: float


@dataclass(frozen=True)
class GateEstimate:
    t: float
    center_n: float
    center_e: float
    center_d: float
    normal_yaw: float
    corridor_clear: bool
    emergency_blocked: bool
    confidence: float
    frozen: bool

    def post_positions_ne(
        self, gate_width_m: float
    ) -> Tuple[Tuple[float, float], Tuple[float, float]]:
        half_w = 0.5 * float(gate_width_m)
        rx, ry = -math.sin(self.normal_yaw), math.cos(self.normal_yaw)
        left = (self.center_n - half_w * rx, self.center_e - half_w * ry)
        right = (self.center_n + half_w * rx, self.center_e + half_w * ry)
        return left, right


def find_gate_pair_in_clusters(
    stamp: float,
    clusters: Sequence[SonarCluster],
    auv_pose: TimedPose,
    cfg: GateAssemblerConfig,
    sonar_extrinsics: SensorExtrinsics = SensorExtrinsics(),
    gap_fill_fn: Optional[Callable[[Tuple[float, float], Tuple[float, float], int], float]] = None,
    hint_center_ne: Optional[Tuple[float, float]] = None,
) -> Optional[GatePairCandidate]:
    """Pair two `SonarCluster`s matching `gate_width_m` and orient normal away from AUV."""
    if len(clusters) < 2:
        return None

    auv_n, auv_e, _ = sensor_origin_ned(auv_pose, sonar_extrinsics)
    cos_max_inc = math.cos(math.radians(cfg.max_incidence_deg))
    best: Optional[GatePairCandidate] = None
    best_score = -1.0

    for i in range(len(clusters)):
        for j in range(i + 1, len(clusters)):
            c1, c2 = clusters[i], clusters[j]
            dn = c2.n - c1.n
            de = c2.e - c1.e
            width = math.hypot(dn, de)
            width_err = abs(width - cfg.gate_width_m)
            if width_err > cfg.width_tol_m or width < 1e-3:
                continue

            # Reject solid walls: another reflector must not sit between the two posts.
            if gap_fill_fn is not None:
                fill_ratio = gap_fill_fn((c1.n, c1.e), (c2.n, c2.e), c1.hits + c2.hits)
            else:
                ux_seg, uy_seg = dn / width, de / width
                mid_hits = 0
                for k, ck in enumerate(clusters):
                    if k in (i, j):
                        continue
                    rn, re = ck.n - c1.n, ck.e - c1.e
                    along = rn * ux_seg + re * uy_seg
                    cross = abs(-rn * uy_seg + re * ux_seg)
                    if 0.20 * width < along < 0.80 * width and cross <= 0.30:
                        mid_hits += ck.hits
                fill_ratio = float(mid_hits) / float(max(1, c1.hits + c2.hits))

            if fill_ratio > cfg.max_gap_fill_ratio:
                continue

            mid_n = 0.5 * (c1.n + c2.n)
            mid_e = 0.5 * (c1.e + c2.e)
            los_n = mid_n - auv_n
            los_e = mid_e - auv_e
            los_dist = math.hypot(los_n, los_e)
            if los_dist < 0.4:
                continue

            tx, ty = dn / width, de / width
            nx, ny = -ty, tx
            dot_los = (nx * los_n + ny * los_e) / los_dist
            if dot_los < 0.0:
                nx, ny = -nx, -ny
                dot_los = -dot_los
            if dot_los < cos_max_inc:
                continue

            normal_yaw = math.atan2(ny, nx)
            rx, ry = -math.sin(normal_yaw), math.cos(normal_yaw)
            if (c2.n - mid_n) * rx + (c2.e - mid_e) * ry >= 0.0:
                left_ne, right_ne = (c1.n, c1.e), (c2.n, c2.e)
            else:
                left_ne, right_ne = (c2.n, c2.e), (c1.n, c1.e)

            width_score = 1.0 - (width_err / max(cfg.width_tol_m, 1e-3))
            hit_score = min(1.0, (c1.hits + c2.hits) / 9.0)
            open_score = 1.0 - (fill_ratio / max(cfg.max_gap_fill_ratio, 1e-3))
            score = (0.45 * width_score + 0.35 * hit_score + 0.20 * open_score) * (
                0.5 + 0.5 * dot_los
            )
            if hint_center_ne is not None:
                d_hint = math.hypot(mid_n - hint_center_ne[0], mid_e - hint_center_ne[1])
                score *= 1.0 / (1.0 + 0.35 * d_hint)

            if score > best_score:
                best_score = score
                best = GatePairCandidate(
                    t=stamp,
                    center_n=mid_n,
                    center_e=mid_e,
                    normal_yaw=normal_yaw,
                    left_post_ne=left_ne,
                    right_post_ne=right_ne,
                    measured_width_m=width,
                    confidence=float(max(0.05, min(1.0, score))),
                )
    return best


class GateAssembler:
    """Fuses paired sonar posts + camera rays + Frontscan range rays into `GateEstimate`."""

    def __init__(self, cfg: Optional[GateAssemblerConfig] = None) -> None:
        self.cfg = cfg or GateAssemblerConfig()
        self._initialized = False
        self._n: float = 0.0
        self._e: float = 0.0
        self._d: float = float(self.cfg.nominal_depth_m)
        self._nx: float = 1.0
        self._ny: float = 0.0
        self._conf: float = 0.0
        self._last_t: Optional[float] = None
        self._last_meas_t: Optional[float] = None
        self._frozen: bool = False
        # Open-corridor evidence: starts at 0 and needs real Frontscan readings. A default
        # "clear" would let the mission transit blind whenever the beam never covers the gap.
        self._corridor_score: float = 0.0
        self._corridor_obs: int = 0
        self._emergency_blocked: bool = False
        self._last_range_hit: Optional[Tuple[float, float]] = None

    @property
    def initialized(self) -> bool:
        return self._initialized

    @property
    def frozen(self) -> bool:
        return self._frozen

    def freeze(self) -> None:
        if self._initialized:
            self._frozen = True

    def unfreeze(self) -> None:
        self._frozen = False

    def step_time(self, now: float, auv_pose: Optional[TimedPose] = None) -> Optional[GateEstimate]:
        if self._last_t is not None and now > self._last_t and not self._frozen:
            dt = now - self._last_t
            self._conf = max(0.0, self._conf - self.cfg.confidence_decay_per_s * dt)
        # Sonar and camera measurements carry their capture time, which can be older than the
        # timer clock. Never move the clock backwards, or the next tick re-decays by the lag.
        if self._last_t is None or now > self._last_t:
            self._last_t = now

        if (
            self._initialized
            and not self._frozen
            and auv_pose is not None
            and self._conf >= 0.45
        ):
            if math.hypot(self._n - auv_pose.x, self._e - auv_pose.y) <= self.cfg.freeze_distance_m:
                self._frozen = True
        return self.estimate(now)

    def estimate(self, now: Optional[float] = None) -> Optional[GateEstimate]:
        if not self._initialized:
            return None
        t = now if now is not None else (self._last_t or 0.0)
        return GateEstimate(
            t=t,
            center_n=self._n,
            center_e=self._e,
            center_d=self._d,
            normal_yaw=math.atan2(self._ny, self._nx),
            corridor_clear=(self._corridor_obs >= 5 and self._corridor_score >= 0.40),
            emergency_blocked=self._emergency_blocked,
            confidence=self._conf,
            frozen=self._frozen,
        )

    def _can_reseed(self, t: float) -> bool:
        if not self._initialized or self._last_meas_t is None:
            return True
        return (t - self._last_meas_t) >= self.cfg.stale_reset_s and self._conf < 0.15

    def _align_normal_away(
        self, nx: float, ny: float, auv_x: float, auv_y: float
    ) -> Tuple[float, float]:
        los_n = self._n - auv_x
        los_e = self._e - auv_y
        if math.hypot(los_n, los_e) > 0.25 and (nx * los_n + ny * los_e) < 0.0:
            return -nx, -ny
        return nx, ny

    def update_pair_candidate(self, cand: GatePairCandidate, auv_pose: TimedPose) -> bool:
        self.step_time(cand.t, auv_pose)
        if self._frozen:
            return False

        mx, my = math.cos(cand.normal_yaw), math.sin(cand.normal_yaw)
        if self._can_reseed(cand.t):
            self._n = cand.center_n
            self._e = cand.center_e
            self._d = float(self.cfg.nominal_depth_m)
            self._nx, self._ny = self._align_normal_away(mx, my, auv_pose.x, auv_pose.y)
            self._conf = max(0.25, 0.42 * cand.confidence)
            self._initialized = True
            self._last_meas_t = cand.t
            return True

        if math.hypot(cand.center_n - self._n, cand.center_e - self._e) > self.cfg.max_innovation_m:
            return False

        a_pos = self.cfg.alpha_sonar_pos * max(0.35, cand.confidence)
        self._n += a_pos * (cand.center_n - self._n)
        self._e += a_pos * (cand.center_e - self._e)

        if mx * self._nx + my * self._ny < 0.0:
            mx, my = -mx, -my
        a_yaw = self.cfg.alpha_sonar_yaw * max(0.35, cand.confidence)
        nx = (1.0 - a_yaw) * self._nx + a_yaw * mx
        ny = (1.0 - a_yaw) * self._ny + a_yaw * my
        norm = math.hypot(nx, ny)
        if norm > 1e-6:
            self._nx, self._ny = self._align_normal_away(
                nx / norm, ny / norm, auv_pose.x, auv_pose.y
            )
        self._conf = min(1.0, self._conf + 0.35 * cand.confidence)
        self._last_meas_t = cand.t
        return True

    def update_clusters(
        self,
        stamp: float,
        clusters: Sequence[SonarCluster],
        auv_pose: TimedPose,
        sonar_extrinsics: SensorExtrinsics = SensorExtrinsics(),
    ) -> bool:
        hint = (self._n, self._e) if self._initialized else None
        cand = find_gate_pair_in_clusters(
            stamp, clusters, auv_pose, self.cfg, sonar_extrinsics, None, hint
        )
        if cand is None:
            return False
        return self.update_pair_candidate(cand, auv_pose)

    def update_camera_ray(self, ray: CameraWorldRay, auv_pose: TimedPose) -> bool:
        if self.cfg.gate_class_id > 0 and ray.class_id not in (0, self.cfg.gate_class_id):
            return False
        self.step_time(ray.t, auv_pose)
        if self._frozen:
            return False

        ox, oy, oz = ray.origin_ned
        dn, de, _ = ray.dir_ned
        horiz = math.hypot(dn, de)
        if horiz < 1e-4:
            return False
        ux, uy = dn / horiz, de / horiz

        cur_normal = math.atan2(self._ny, self._nx) if self._initialized else None
        r_3d = CameraProjector.estimate_slant_range(ray, self.cfg.gate_width_m, cur_normal)
        r_h = (r_3d * horiz) if r_3d is not None else None

        if self._can_reseed(ray.t):
            seed_r = r_h
            if (
                seed_r is None
                and self._last_range_hit is not None
                and abs(ray.t - self._last_range_hit[0]) <= 0.6
            ):
                seed_r = self._last_range_hit[1]
            if seed_r is None:
                return False
            self._n = ox + seed_r * ux
            self._e = oy + seed_r * uy
            self._d = max(
                self.cfg.min_depth_m, min(self.cfg.max_depth_m, oz + seed_r * ray.vertical_slope)
            )
            self._nx, self._ny = ux, uy
            self._conf = max(0.30, 0.50 * ray.confidence)
            self._initialized = True
            self._last_meas_t = ray.t
            return True

        rel_n, rel_e = self._n - ox, self._e - oy
        r_along = rel_n * ux + rel_e * uy
        if r_along <= 0.3:
            return False

        px, py = -uy, ux
        cross_err = rel_n * px + rel_e * py
        if abs(cross_err) > self.cfg.max_innovation_m:
            return False

        a_lat = self.cfg.alpha_cam_bearing * ray.confidence
        self._n -= a_lat * cross_err * px
        self._e -= a_lat * cross_err * py

        if r_h is not None and abs(r_h - r_along) <= self.cfg.max_innovation_m:
            dr = self.cfg.alpha_cam_range * ray.confidence * (r_h - r_along)
            self._n += dr * ux
            self._e += dr * uy
            r_along += dr

        d_meas = max(
            self.cfg.min_depth_m, min(self.cfg.max_depth_m, oz + r_along * ray.vertical_slope)
        )
        self._d += self.cfg.alpha_cam_depth * ray.confidence * (d_meas - self._d)
        self._conf = min(1.0, self._conf + 0.15 * ray.confidence)
        self._last_meas_t = ray.t
        return True

    def update_range_ray(self, rr: RangeRay, auv_pose: TimedPose) -> bool:
        """Use a Frontscan forward range ray for post range and open-corridor checks."""
        self.step_time(rr.t, auv_pose)
        self._emergency_blocked = rr.emergency_blocked
        if rr.strongest_range_m is not None:
            self._last_range_hit = (rr.t, rr.strongest_range_m)
        if not self._initialized:
            return False

        origin = rr.origin_ned
        horiz = math.hypot(rr.dir_ned[0], rr.dir_ned[1])
        if horiz < 1e-4:
            return False
        beam_yaw = math.atan2(rr.dir_ned[1], rr.dir_ned[0])
        half_beam = math.radians(self.cfg.frontscan_half_beam_deg)

        est = self.estimate(rr.t)
        assert est is not None
        left_ne, right_ne = est.post_positions_ne(self.cfg.gate_width_m)
        dist_center = math.hypot(self._n - origin[0], self._e - origin[1])
        ang_center = abs(wrap_to_pi(math.atan2(self._e - origin[1], self._n - origin[0]) - beam_yaw))
        ang_left = abs(wrap_to_pi(math.atan2(left_ne[1] - origin[1], left_ne[0] - origin[0]) - beam_yaw))
        ang_right = abs(wrap_to_pi(math.atan2(right_ne[1] - origin[1], right_ne[0] - origin[0]) - beam_yaw))

        updated = False
        hw = self.cfg.corridor_half_window_m
        if (
            ang_center <= half_beam
            and ang_left > half_beam * 1.25
            and ang_right > half_beam * 1.25
            and dist_center > 0.6
        ):
            obs_blocking = (
                rr.first_obstacle_m is not None
                and rr.first_obstacle_m <= (dist_center + hw)
            )
            covered = (
                rr.scan_min_m <= max(0.5, dist_center - hw)
                and rr.scan_max_m >= (dist_center + hw)
            )
            if obs_blocking:
                self._corridor_score = 0.80 * self._corridor_score
                self._corridor_obs += 1
                updated = True
            elif covered:
                self._corridor_score = 0.80 * self._corridor_score + 0.20
                self._corridor_obs += 1
                updated = True

        if not self._frozen and rr.strongest_range_m is not None:
            for post_ne, ang_p in ((left_ne, ang_left), (right_ne, ang_right)):
                if ang_p <= half_beam:
                    exp_r = math.hypot(post_ne[0] - origin[0], post_ne[1] - origin[1])
                    err_r = rr.strongest_range_m - exp_r
                    if abs(err_r) <= 0.85:
                        gain = self.cfg.alpha_frontscan_range
                        self._n += gain * err_r * math.cos(beam_yaw)
                        self._e += gain * err_r * math.sin(beam_yaw)
                        self._last_meas_t = rr.t
                        updated = True
                    break
        return updated
