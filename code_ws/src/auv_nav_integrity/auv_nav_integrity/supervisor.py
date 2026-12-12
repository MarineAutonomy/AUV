"""Odometry integrity checks → nav_ok (library; no ROS).

Fail-closed until filter_ready. After ready: kinematic health checks.
Faults latch when configured: once nav_ok becomes False it stays False until
the process is restarted (wet-deploy safe), except waiting_* reasons before
the first successful ready edge.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Tuple


@dataclass
class NavIntegrityConfig:
    settle_s: float = 3.0  # pose-jump grace after filter becomes ready
    odom_timeout_s: float = 1.0
    max_pose_jump_m: float = 1.5
    max_linear_speed_mps: float = 2.5
    max_angular_speed_rps: float = 2.0
    max_roll_rad: float = math.radians(50.0)
    max_pitch_rad: float = math.radians(50.0)
    latch_fault: bool = True
    require_filter_ready: bool = True
    fault_on_ready_drop: bool = True


@dataclass
class OdomSample:
    t: float
    x: float
    y: float
    z: float
    roll: float
    pitch: float
    yaw: float
    vx: float
    vy: float
    vz: float
    wx: float
    wy: float
    wz: float


@dataclass
class NavIntegrityStatus:
    nav_ok: bool
    reason: str
    latched: bool


def quat_to_rpy(qx: float, qy: float, qz: float, qw: float) -> Tuple[float, float, float]:
    """Convert quaternion to roll, pitch, yaw (radians)."""
    sinr = 2.0 * (qw * qx + qy * qz)
    cosr = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr, cosr)

    sinp = 2.0 * (qw * qy - qz * qx)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)

    siny = 2.0 * (qw * qz + qx * qy)
    cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw


def _finite(*vals: float) -> bool:
    return all(math.isfinite(v) for v in vals)


class NavIntegritySupervisor:
    def __init__(self, cfg: Optional[NavIntegrityConfig] = None) -> None:
        self.cfg = cfg or NavIntegrityConfig()
        self._ready_t0: Optional[float] = None
        self._saw_ready = False
        self._prev: Optional[OdomSample] = None
        self._last = NavIntegrityStatus(
            nav_ok=False, reason="waiting_filter_ready", latched=False
        )
        self._latched = False
        self._latch_reason = ""

    @property
    def last(self) -> NavIntegrityStatus:
        return self._last

    def reset(self) -> None:
        self._ready_t0 = None
        self._saw_ready = False
        self._prev = None
        self._latched = False
        self._latch_reason = ""
        self._last = NavIntegrityStatus(
            nav_ok=False, reason="waiting_filter_ready", latched=False
        )

    def tick(
        self,
        now: float,
        sample: Optional[OdomSample],
        *,
        filter_ready: Optional[bool] = None,
        filter_stage: str = "",
    ) -> NavIntegrityStatus:
        if self._latched and self.cfg.latch_fault:
            self._last = NavIntegrityStatus(
                nav_ok=False, reason=self._latch_reason, latched=True
            )
            return self._last

        if self.cfg.require_filter_ready:
            ready = bool(filter_ready)
            if not ready:
                if self._saw_ready and self.cfg.fault_on_ready_drop:
                    drop = (filter_stage or "").strip() or "filter_ready_dropped"
                    if drop in ("ready", "ok"):
                        drop = "filter_ready_dropped"
                    status = self._fault(drop)
                    self._last = status
                    return status
                reason = (filter_stage or "").strip() or "waiting_filter_ready"
                if reason in ("ready", "ok"):
                    reason = "waiting_filter_ready"
                status = NavIntegrityStatus(
                    nav_ok=False, reason=reason, latched=False
                )
                self._last = status
                return status
            if not self._saw_ready:
                self._saw_ready = True
                self._ready_t0 = now
                self._prev = None  # restart jump baseline after ready

        settling = False
        if self._ready_t0 is not None:
            settling = (now - self._ready_t0) < self.cfg.settle_s
        elif not self.cfg.require_filter_ready:
            # Legacy path: settle from first tick if readiness not required.
            if self._ready_t0 is None:
                self._ready_t0 = now
            settling = (now - self._ready_t0) < self.cfg.settle_s

        if sample is None:
            if self._prev is None:
                if settling:
                    status = NavIntegrityStatus(
                        nav_ok=False, reason="waiting_odom", latched=False
                    )
                else:
                    status = self._fault("odom_missing")
            else:
                age = now - self._prev.t
                if age > self.cfg.odom_timeout_s:
                    status = self._fault(f"odom_stale:{age:.2f}s")
                else:
                    status = NavIntegrityStatus(
                        nav_ok=True, reason="ok_hold", latched=False
                    )
            self._last = status
            return status

        sample_age = now - sample.t
        if sample_age > self.cfg.odom_timeout_s and not settling:
            status = self._fault(f"odom_stale:{sample_age:.2f}s")
            self._last = status
            return status

        vals = (
            sample.x,
            sample.y,
            sample.z,
            sample.roll,
            sample.pitch,
            sample.yaw,
            sample.vx,
            sample.vy,
            sample.vz,
            sample.wx,
            sample.wy,
            sample.wz,
        )
        if not _finite(*vals):
            status = self._fault("odom_nan")
            self._prev = sample
            self._last = status
            return status

        lin = math.sqrt(sample.vx**2 + sample.vy**2 + sample.vz**2)
        ang = math.sqrt(sample.wx**2 + sample.wy**2 + sample.wz**2)
        if lin > self.cfg.max_linear_speed_mps:
            status = self._fault(f"linear_speed:{lin:.2f}")
            self._prev = sample
            self._last = status
            return status
        if ang > self.cfg.max_angular_speed_rps:
            status = self._fault(f"angular_speed:{ang:.2f}")
            self._prev = sample
            self._last = status
            return status

        if abs(sample.roll) > self.cfg.max_roll_rad:
            status = self._fault(f"roll:{math.degrees(sample.roll):.1f}deg")
            self._prev = sample
            self._last = status
            return status
        if abs(sample.pitch) > self.cfg.max_pitch_rad:
            status = self._fault(f"pitch:{math.degrees(sample.pitch):.1f}deg")
            self._prev = sample
            self._last = status
            return status

        if self._prev is not None and not settling:
            dt = sample.t - self._prev.t
            if dt > 0:
                jump = math.sqrt(
                    (sample.x - self._prev.x) ** 2
                    + (sample.y - self._prev.y) ** 2
                    + (sample.z - self._prev.z) ** 2
                )
                limit = self.cfg.max_pose_jump_m * max(1.0, dt / 0.1)
                if jump > limit:
                    status = self._fault(f"pose_jump:{jump:.2f}m")
                    self._prev = sample
                    self._last = status
                    return status

        self._prev = sample
        reason = "settle" if settling else "ok"
        status = NavIntegrityStatus(nav_ok=True, reason=reason, latched=False)
        self._last = status
        return status

    def _fault(self, reason: str) -> NavIntegrityStatus:
        if self.cfg.latch_fault:
            self._latched = True
            self._latch_reason = reason
        return NavIntegrityStatus(nav_ok=False, reason=reason, latched=self._latched)
