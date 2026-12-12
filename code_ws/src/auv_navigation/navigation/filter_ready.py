"""Filter readiness aggregator (no ROS).

Navigation owns stages; integrity only consumes the resulting ready flag.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Tuple


@dataclass
class FilterReadyConfig:
    """dvl_lock_timeout_s: max age of last velocity_valid before dvl_lock clears."""

    dvl_lock_timeout_s: float = 2.0


@dataclass
class FilterReadyFlags:
    imu_init: bool = False
    gyro_bias: bool = False
    dvl_lock: bool = False
    dr_handshake: bool = False
    depth_seed: bool = False

    @property
    def ready(self) -> bool:
        return (
            self.imu_init
            and self.gyro_bias
            and self.dvl_lock
            and self.dr_handshake
            and self.depth_seed
        )

    def waiting_stage(self) -> str:
        if not self.imu_init:
            return "waiting_imu_init"
        if not self.gyro_bias:
            return "waiting_gyro_bias"
        if not self.dvl_lock:
            return "waiting_dvl_lock"
        if not self.dr_handshake:
            return "waiting_dr_handshake"
        if not self.depth_seed:
            return "waiting_depth_seed"
        return "ready"


def dvl_lock_fresh(
    now: float,
    last_lock_t: Optional[float],
    timeout_s: float,
) -> bool:
    if last_lock_t is None:
        return False
    if timeout_s <= 0:
        return True
    return (now - last_lock_t) <= timeout_s


def evaluate_filter_ready(
    *,
    imu_init: bool,
    gyro_bias: bool,
    last_dvl_lock_t: Optional[float],
    dr_handshake: bool,
    depth_seed: bool,
    now: float,
    cfg: Optional[FilterReadyConfig] = None,
) -> Tuple[FilterReadyFlags, str]:
    """Return flags + status string for /navigation/status."""
    c = cfg or FilterReadyConfig()
    flags = FilterReadyFlags(
        imu_init=bool(imu_init),
        gyro_bias=bool(gyro_bias),
        dvl_lock=dvl_lock_fresh(now, last_dvl_lock_t, c.dvl_lock_timeout_s),
        dr_handshake=bool(dr_handshake),
        depth_seed=bool(depth_seed),
    )
    stage = flags.waiting_stage()
    status = (
        f"stage={stage} ready={str(flags.ready).lower()} "
        f"imu_init={str(flags.imu_init).lower()} "
        f"gyro_bias={str(flags.gyro_bias).lower()} "
        f"dvl_lock={str(flags.dvl_lock).lower()} "
        f"dr_handshake={str(flags.dr_handshake).lower()} "
        f"depth_seed={str(flags.depth_seed).lower()}"
    )
    return flags, status
