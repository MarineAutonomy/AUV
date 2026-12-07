"""Motion-compensated Ping360 world point cloud and generic acoustic clustering.

Mission-agnostic: converts individual `/scan_echo` beams into world NED points using
`PoseHistoryBuffer` and extracts persistent horizontal `(N, E)` reflector clusters
usable by any downstream tracker (buoy, flare, obstacle avoidance, dock, or gate).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, List, Optional, Sequence, Tuple

from .pose_sync import (
    PoseHistoryBuffer,
    SensorExtrinsics,
    sensor_point_to_ned,
    wrap_to_pi,
)


@dataclass
class Ping360Config:
    extrinsics: SensorExtrinsics = SensorExtrinsics()
    # Ping360 hardware angle (SonarEcho.angle, = grad*pi/200) increases CLOCKWISE seen from above
    # for an upright (head-up) mount, i.e. toward starboard -> +1.0 (Blue Robotics: Ping Viewer adds
    # vehicle heading to it). Use -1.0 only if the head is mounted upside down.
    # Angle 0 is the CABLE/penetrator side (NOT the arrow side, which is 200 grad = pi rad).
    # The beam bearing is yaw + yaw_deg + angle_sign*angle, so yaw_deg must be the body bearing of
    # the cable side: 0 if the cable points forward, 180 if aft (our vehicle), +/-90 if sideways.
    # /scan_echo angles are always the true head angle (0 = cable side). A partial angle_sector is
    # centred on the front by the driver's angle_center:=180 (set by mav_vehicle_agent); the
    # upstream default of 0 would centre it on the cable side (aft).
    angle_sign: float = 1.0
    min_range_m: float = 0.75
    max_range_m: float = 12.0
    intensity_threshold: int = 165  # 0..255 (used directly if gain is None or adaptive disabled)
    use_gain_adaptive_threshold: bool = True
    gain_intensity_thresholds: Tuple[int, int, int] = (95, 130, 165)  # GUI gain 0, 1, 2
    prominence_margin: float = 20.0  # peak above beam median floor
    mad_prominence_k: float = 4.5  # robust noise multiplier above median absolute deviation
    min_peak_sep_m: float = 0.12  # merge intra-pulse dips narrower than this
    max_peaks_per_beam: int = 2
    max_tilt_deg: float = 15.0  # reject beams during steep roll/pitch
    window_duration_s: float = 16.0  # sliding window sized for 115200-baud back-and-forth sweeps
    max_cloud_points: int = 2400
    cluster_radius_m: float = 0.28
    min_cluster_hits: int = 3


@dataclass(frozen=True)
class WorldEchoPoint:
    t: float
    n: float
    e: float
    d: float
    intensity: float
    bearing_sensor: float  # angle_sign * head angle, in the sonar frame (add yaw_deg for body)


@dataclass(frozen=True)
class SonarCluster:
    n: float
    e: float
    d: float
    radius_m: float
    hits: int
    mean_intensity: float
    weight: float


def _effective_threshold(cfg: Ping360Config, gain: Optional[int]) -> int:
    if gain is not None and cfg.use_gain_adaptive_threshold:
        g = max(0, min(2, int(gain)))
        return int(cfg.gain_intensity_thresholds[g])
    return int(cfg.intensity_threshold)


def extract_beam_peaks(
    intensities: Sequence[int],
    max_range_m: float,
    min_range_m: float,
    threshold: int,
    prominence_margin: float,
    max_peaks: int = 2,
    mad_prominence_k: float = 4.5,
    min_peak_sep_m: float = 0.12,
) -> List[Tuple[float, float]]:
    """Return up to max_peaks `(range_m, peak_intensity)` blobs from a single sonar beam."""
    n = len(intensities)
    if n == 0 or max_range_m <= 0.0:
        return []

    bin_m = float(max_range_m) / float(n)
    i_start = max(0, int(math.ceil(min_range_m / bin_m)) - 1)
    if i_start >= n:
        return []

    valid = sorted(float(intensities[i]) for i in range(i_start, n))
    median_floor = valid[len(valid) // 2]
    abs_devs = sorted(abs(v - median_floor) for v in valid)
    mad = abs_devs[len(abs_devs) // 2]
    dyn_prom = max(float(prominence_margin), float(mad_prominence_k) * mad)
    eff_thresh = max(float(threshold), median_floor + dyn_prom)

    # First collect contiguous threshold-crossing spans; merge tiny intra-pulse dips
    # smaller than `min_peak_sep_m` so a single post return never exhausts `max_peaks`.
    max_gap_bins = max(0, int(round(float(min_peak_sep_m) / max(bin_m, 1e-6))) - 1)
    blobs: List[Tuple[float, float]] = []
    idx = i_start
    while idx < n:
        if float(intensities[idx]) < eff_thresh:
            idx += 1
            continue
        w_sum = 0.0
        r_sum = 0.0
        peak_val = 0.0
        j = idx
        gap = 0
        while j < n:
            val = float(intensities[j])
            if val >= eff_thresh:
                r_j = (j + 1) * bin_m
                w = val - median_floor + 1.0
                w_sum += w
                r_sum += w * r_j
                if val > peak_val:
                    peak_val = val
                gap = 0
            else:
                gap += 1
                if gap > max_gap_bins:
                    break
            j += 1
        if w_sum > 0.0:
            blobs.append((r_sum / w_sum, peak_val))
        idx = j

    blobs.sort(key=lambda item: item[1] - 4.0 * item[0], reverse=True)
    return blobs[: max(1, int(max_peaks))]


class Ping360WorldCloud:
    """Sliding motion-unwarped NED acoustic point cloud + reflector clusterer."""

    def __init__(self, cfg: Optional[Ping360Config] = None) -> None:
        self.cfg = cfg or Ping360Config()
        self._cloud: List[WorldEchoPoint] = []
        self._last_angle_rad: Optional[float] = None
        self._est_angle_step_rad: Optional[float] = None

    @property
    def cloud(self) -> Sequence[WorldEchoPoint]:
        return self._cloud

    def clear(self) -> None:
        self._cloud.clear()
        self._last_angle_rad = None
        self._est_angle_step_rad = None

    def ingest_echo(
        self,
        stamp: float,
        angle_rad: float,
        range_max_m: float,
        intensities: Sequence[int],
        pose_buffer: PoseHistoryBuffer,
        gain: Optional[int] = None,
    ) -> int:
        """Unwarp a single SonarEcho beam into world NED. Returns number of points added."""
        if range_max_m <= 0.0 or not intensities:
            return 0
        pose = pose_buffer.at(stamp)
        if pose is None:
            return 0

        if self._last_angle_rad is not None:
            da = abs(wrap_to_pi(float(angle_rad) - self._last_angle_rad))
            if 1e-3 < da < math.radians(25.0):
                self._est_angle_step_rad = (
                    da
                    if self._est_angle_step_rad is None
                    else (0.7 * self._est_angle_step_rad + 0.3 * da)
                )
        self._last_angle_rad = float(angle_rad)

        max_tilt = math.radians(self.cfg.max_tilt_deg)
        if abs(pose.roll) > max_tilt or abs(pose.pitch) > max_tilt:
            return 0

        # IMPORTANT: pass the sonar's actual configured `range_max_m` so bin_m matches
        # `SonarEcho.range / len(intensities)` even when GUI range_max > cfg.max_range_m!
        peaks = extract_beam_peaks(
            intensities=intensities,
            max_range_m=float(range_max_m),
            min_range_m=self.cfg.min_range_m,
            threshold=_effective_threshold(self.cfg, gain),
            prominence_margin=self.cfg.prominence_margin,
            max_peaks=self.cfg.max_peaks_per_beam,
            mad_prominence_k=self.cfg.mad_prominence_k,
            min_peak_sep_m=self.cfg.min_peak_sep_m,
        )

        cutoff = stamp - self.cfg.window_duration_s
        if self._cloud and self._cloud[0].t < cutoff:
            self._cloud = [pt for pt in self._cloud if pt.t >= cutoff]

        bearing_s = wrap_to_pi(self.cfg.angle_sign * float(angle_rad))
        added = 0
        for r_m, inten in peaks:
            if r_m < self.cfg.min_range_m or r_m > self.cfg.max_range_m:
                continue
            p_sensor = (r_m * math.cos(bearing_s), r_m * math.sin(bearing_s), 0.0)
            n_w, e_w, d_w = sensor_point_to_ned(pose, self.cfg.extrinsics, p_sensor)
            self._cloud.append(
                WorldEchoPoint(
                    t=stamp,
                    n=n_w,
                    e=e_w,
                    d=d_w,
                    intensity=inten,
                    bearing_sensor=bearing_s,
                )
            )
            added += 1

        if len(self._cloud) > self.cfg.max_cloud_points:
            del self._cloud[: len(self._cloud) - self.cfg.max_cloud_points]
        return added

    def extract_clusters(self) -> List[SonarCluster]:
        """Greedy density clustering of motion-unwarped horizontal `(N, E)` returns."""
        coarse_hits = (
            self._est_angle_step_rad is not None
            and self._est_angle_step_rad >= math.radians(1.5)
        )
        coarse_rad = (
            self._est_angle_step_rad is not None
            and self._est_angle_step_rad >= math.radians(3.0)
        )
        min_hits = (
            max(2, int(self.cfg.min_cluster_hits) - 1)
            if coarse_hits
            else int(self.cfg.min_cluster_hits)
        )
        if len(self._cloud) < min_hits:
            return []

        eff_radius = (
            max(self.cfg.cluster_radius_m, min(0.50, 7.0 * self._est_angle_step_rad))
            if coarse_rad and self._est_angle_step_rad is not None
            else self.cfg.cluster_radius_m
        )
        r2 = eff_radius * eff_radius
        used = [False] * len(self._cloud)
        order = sorted(
            range(len(self._cloud)), key=lambda i: self._cloud[i].intensity, reverse=True
        )
        # Grid of eff_radius cells: every neighbour within eff_radius is in the 3x3 block.
        grid: Dict[Tuple[int, int], List[int]] = {}
        for i, pt in enumerate(self._cloud):
            key = (int(math.floor(pt.n / eff_radius)), int(math.floor(pt.e / eff_radius)))
            grid.setdefault(key, []).append(i)
        clusters: List[SonarCluster] = []
        base_thresh = (
            min(self.cfg.gain_intensity_thresholds)
            if self.cfg.use_gain_adaptive_threshold
            else self.cfg.intensity_threshold
        )

        for seed_idx in order:
            if used[seed_idx]:
                continue
            seed = self._cloud[seed_idx]
            gn = int(math.floor(seed.n / eff_radius))
            ge = int(math.floor(seed.e / eff_radius))
            member_indices = [seed_idx]
            for kn in (gn - 1, gn, gn + 1):
                for ke in (ge - 1, ge, ge + 1):
                    for j in grid.get((kn, ke), ()):
                        if j == seed_idx or used[j]:
                            continue
                        dn = self._cloud[j].n - seed.n
                        de = self._cloud[j].e - seed.e
                        if dn * dn + de * de <= r2:
                            member_indices.append(j)

            if len(member_indices) < min_hits:
                continue

            w_sum = 0.0
            n_sum = 0.0
            e_sum = 0.0
            d_sum = 0.0
            i_sum = 0.0
            for idx in member_indices:
                used[idx] = True
                pt = self._cloud[idx]
                w = max(1.0, pt.intensity - float(base_thresh) + 10.0)
                w_sum += w
                n_sum += w * pt.n
                e_sum += w * pt.e
                d_sum += w * pt.d
                i_sum += pt.intensity

            cn = n_sum / w_sum
            ce = e_sum / w_sum
            cd = d_sum / w_sum
            var_sum = 0.0
            for idx in member_indices:
                pt = self._cloud[idx]
                var_sum += (pt.n - cn) ** 2 + (pt.e - ce) ** 2
            cnt = len(member_indices)
            rms_rad = max(0.05, math.sqrt(var_sum / cnt))

            clusters.append(
                SonarCluster(
                    n=cn,
                    e=ce,
                    d=cd,
                    radius_m=rms_rad,
                    hits=cnt,
                    mean_intensity=i_sum / cnt,
                    weight=w_sum,
                )
            )

        clusters.sort(key=lambda c: c.weight, reverse=True)
        return clusters

    def segment_fill_ratio(
        self,
        p1_ne: Tuple[float, float],
        p2_ne: Tuple[float, float],
        endpoint_hits: int,
        half_width_m: float = 0.22,
    ) -> float:
        """Ratio of cloud points lying inside the interior corridor between p1 and p2."""
        dn = p2_ne[0] - p1_ne[0]
        de = p2_ne[1] - p1_ne[1]
        seg_len = math.hypot(dn, de)
        if seg_len < 1e-6:
            return 1.0
        ux, uy = dn / seg_len, de / seg_len
        margin = max(self.cfg.cluster_radius_m * 1.15, 0.22 * seg_len)
        if seg_len <= 2.0 * margin:
            return 0.0

        interior_hits = 0
        for pt in self._cloud:
            rn = pt.n - p1_ne[0]
            re = pt.e - p1_ne[1]
            along = rn * ux + re * uy
            if margin < along < (seg_len - margin):
                cross = abs(-rn * uy + re * ux)
                if cross <= half_width_m:
                    interior_hits += 1
        return float(interior_hits) / float(max(1, endpoint_hits))
