"""FrontScan clearance → safety_ok (library; no ROS).

Uses auv_perception.FrontScanProcessor for the same emergency debounce as the
object-tracking stack, plus a soft keep-out distance (min_clearance_m).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Sequence

from auv_perception.frontscan import FrontScanConfig, FrontScanFeatures, FrontScanProcessor


@dataclass(frozen=True)
class SafetyConfig:
    min_blank_m: float = 0.35
    max_valid_m: float = 10.0
    prominence_db: float = 9.0
    emergency_stop_m: float = 0.40
    emergency_confirm_pings: int = 2
    # Soft keep-out: inhibit XY when first obstacle closer than this (even if not emergency).
    min_clearance_m: float = 0.80


@dataclass(frozen=True)
class SafetyStatus:
    safety_ok: bool
    reason: str  # clear | emergency | clearance | no_data
    first_obstacle_m: Optional[float]
    emergency_blocked: bool
    features: Optional[FrontScanFeatures] = None


class SafetySupervisor:
    """Stateful clearance policy over successive FrontScan profiles."""

    def __init__(self, cfg: Optional[SafetyConfig] = None) -> None:
        self.cfg = cfg or SafetyConfig()
        self._proc = FrontScanProcessor(
            FrontScanConfig(
                min_blank_m=self.cfg.min_blank_m,
                max_valid_m=self.cfg.max_valid_m,
                prominence_db=self.cfg.prominence_db,
                emergency_stop_m=self.cfg.emergency_stop_m,
                emergency_confirm_pings=self.cfg.emergency_confirm_pings,
            )
        )
        self._last: SafetyStatus = SafetyStatus(
            safety_ok=True,
            reason="no_data",
            first_obstacle_m=None,
            emergency_blocked=False,
        )

    @property
    def last(self) -> SafetyStatus:
        return self._last

    def update_profile(
        self,
        stamp: float,
        start_mm: int,
        length_mm: int,
        scaled_db: Sequence[float],
    ) -> SafetyStatus:
        feat = self._proc.process_profile(stamp, start_mm, length_mm, scaled_db)
        if feat is None:
            self._last = SafetyStatus(
                safety_ok=self._last.safety_ok,
                reason=self._last.reason if self._last.reason != "no_data" else "no_data",
                first_obstacle_m=self._last.first_obstacle_m,
                emergency_blocked=self._last.emergency_blocked,
            )
            return self._last

        if feat.emergency_blocked:
            status = SafetyStatus(
                safety_ok=False,
                reason="emergency",
                first_obstacle_m=feat.first_obstacle_m,
                emergency_blocked=True,
                features=feat,
            )
        elif (
            feat.first_obstacle_m is not None
            and feat.first_obstacle_m < float(self.cfg.min_clearance_m)
        ):
            status = SafetyStatus(
                safety_ok=False,
                reason="clearance",
                first_obstacle_m=feat.first_obstacle_m,
                emergency_blocked=False,
                features=feat,
            )
        else:
            status = SafetyStatus(
                safety_ok=True,
                reason="clear",
                first_obstacle_m=feat.first_obstacle_m,
                emergency_blocked=False,
                features=feat,
            )
        self._last = status
        return status
