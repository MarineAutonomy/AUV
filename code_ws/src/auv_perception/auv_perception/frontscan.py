"""Cerulean Omniscan 450 FS forward-scan sonar feature & clearance processor.

Mission-agnostic: extracts closest obstacle range, strongest forward target range/SNR,
emergency collision proximity, and arbitrary range-window clearance checks.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple

from .pose_sync import SensorExtrinsics, TimedPose, sensor_ray_to_ned


@dataclass(frozen=True)
class RangeRay:
    """Frontscan forward range expressed as a world-NED beam (task-agnostic).

    `origin_ned` / `dir_ned` give the beam start and unit direction at the ping time,
    so consumers never need the sensor extrinsics. `scan_min_m` / `scan_max_m` record
    the active metric window `[start_m, start_m + length_m]` clamped to config bounds.
    """

    t: float
    origin_ned: Tuple[float, float, float]
    dir_ned: Tuple[float, float, float]
    first_obstacle_m: Optional[float]
    strongest_range_m: Optional[float]
    strongest_snr_db: float
    emergency_blocked: bool
    scan_min_m: float = 0.0
    scan_max_m: float = 10.0


@dataclass
class FrontScanConfig:
    extrinsics: SensorExtrinsics = SensorExtrinsics()
    min_blank_m: float = 0.35  # ignore transducer ring-down
    max_valid_m: float = 10.0
    prominence_db: float = 9.0  # dB above noise floor to count as hard echo
    mad_prominence_k: float = 4.0  # noise robustness when floor fluctuates with gain
    emergency_stop_m: float = 0.40
    min_emergency_bins: int = 2  # require >=2 bins for dense profiles (>=60 bins)
    emergency_confirm_pings: int = 2  # debounce single-ping glitches
    horizontal_half_beam_deg: float = 4.5  # narrow horizontal beam of Omniscan 450 FS


@dataclass(frozen=True)
class FrontScanFeatures:
    t: float
    first_obstacle_m: Optional[float]
    strongest_range_m: Optional[float]
    strongest_snr_db: float
    noise_floor_db: float
    emergency_blocked: bool
    scan_min_m: float = 0.0
    scan_max_m: float = 10.0


class FrontScanProcessor:
    """Processes 1D dB profiles from `/frontscan450/range` into metric range features."""

    def __init__(self, cfg: Optional[FrontScanConfig] = None) -> None:
        self.cfg = cfg or FrontScanConfig()
        self._last_profile: List[Tuple[float, float]] = []
        self._last_noise_db: float = 0.0
        self._last_thresh_db: float = 0.0
        self._emergency_streak: int = 0

    def process_profile(
        self,
        stamp: float,
        start_mm: int,
        length_mm: int,
        scaled_db: Sequence[float],
    ) -> Optional[FrontScanFeatures]:
        n = len(scaled_db)
        if n == 0 or length_mm <= 0:
            return None

        start_m = max(0.0, float(start_mm) / 1000.0)
        span_m = float(length_mm) / 1000.0
        step_m = span_m / float(n)
        scan_min_m = max(self.cfg.min_blank_m, start_m)
        scan_max_m = min(self.cfg.max_valid_m, start_m + span_m)

        samples: List[Tuple[float, float]] = []
        for idx, val in enumerate(scaled_db):
            r_m = start_m + (idx + 0.5) * step_m
            if self.cfg.min_blank_m <= r_m <= self.cfg.max_valid_m and math.isfinite(val):
                samples.append((r_m, float(val)))

        if not samples:
            return None

        vals_sorted = sorted(v for _, v in samples)
        # 35th percentile stays near true background even if a wide target fills >30% of scan.
        p35_idx = min(len(vals_sorted) - 1, max(0, int(0.35 * len(vals_sorted))))
        noise_db = vals_sorted[p35_idx]
        abs_devs = sorted(abs(v - noise_db) for v in vals_sorted[: max(1, int(0.75 * len(vals_sorted)))])
        mad_db = abs_devs[len(abs_devs) // 2]
        thresh_db = noise_db + max(float(self.cfg.prominence_db), float(self.cfg.mad_prominence_k) * mad_db)

        self._last_profile = samples
        self._last_noise_db = noise_db
        self._last_thresh_db = thresh_db

        first_obs: Optional[float] = None
        best_r: Optional[float] = None
        best_db = -1e9
        emerg_bins = 0
        for r_m, db in samples:
            if db >= thresh_db:
                if first_obs is None:
                    first_obs = r_m
                if r_m <= self.cfg.emergency_stop_m:
                    emerg_bins += 1
                if db > best_db:
                    best_db = db
                    best_r = r_m

        req_bins = self.cfg.min_emergency_bins if len(samples) >= 60 else 1
        if emerg_bins >= req_bins:
            self._emergency_streak += 1
        else:
            self._emergency_streak = 0
        emergency = self._emergency_streak >= max(1, int(self.cfg.emergency_confirm_pings))

        snr = max(0.0, (best_db - noise_db)) if best_r is not None else 0.0
        return FrontScanFeatures(
            t=stamp,
            first_obstacle_m=first_obs,
            strongest_range_m=best_r,
            strongest_snr_db=snr,
            noise_floor_db=noise_db,
            emergency_blocked=emergency,
            scan_min_m=scan_min_m,
            scan_max_m=scan_max_m,
        )

    def is_range_window_clear(self, min_m: float, max_m: float) -> bool:
        """True if latest scan covered `[min_m, max_m]` and no echo exceeded threshold."""
        if not self._last_profile:
            return False
        lo = max(self.cfg.min_blank_m, float(min_m))
        hi = float(max_m)
        if self._last_profile[0][0] > lo + 0.15 or self._last_profile[-1][0] < hi - 0.15:
            return False
        thresh_db = self._last_thresh_db
        for r_m, db in self._last_profile:
            if lo <= r_m <= hi and db >= thresh_db:
                return False
        return True


def make_range_ray(
    feat: FrontScanFeatures, pose: TimedPose, extrinsics: SensorExtrinsics
) -> RangeRay:
    """Express Frontscan features as a NED beam using the vehicle pose at the ping time."""
    origin, direction = sensor_ray_to_ned(pose, extrinsics, (1.0, 0.0, 0.0))
    return RangeRay(
        t=feat.t,
        origin_ned=origin,
        dir_ned=direction,
        first_obstacle_m=feat.first_obstacle_m,
        strongest_range_m=feat.strongest_range_m,
        strongest_snr_db=feat.strongest_snr_db,
        emergency_blocked=feat.emergency_blocked,
        scan_min_m=feat.scan_min_m,
        scan_max_m=feat.scan_max_m,
    )
