"""Altitude-based depth (live-run KF fix): z = alt0 - alt_tilt_corrected."""

from __future__ import annotations

import math

import numpy as np


def tilt_magnitude_rad(roll: float, pitch: float) -> float:
    return float(math.hypot(float(roll), float(pitch)))


def tilt_cos_correction(roll: float, pitch: float) -> float:
    """Approximate vertical beam factor cosφ·cosθ (clamped)."""
    c = float(math.cos(float(roll)) * math.cos(float(pitch)))
    return max(0.15, abs(c))


def altitude_to_depth(alt0: float, altitude: float) -> float:
    """NED-down depth from surface/float reference: float ⇒ z≈0."""
    return float(alt0) - float(altitude)


def altitude_outlier(
    alt: float,
    prev_alt: float | None,
    dt_s: float | None,
    *,
    max_step_m: float = 0.35,
    max_rate_mps: float = 0.80,
    min_dt_for_rate_s: float = 0.10,
) -> bool:
    """True if this altitude sample should be rejected (spike / impossible rate).

    Rate checks only run for dt >= min_dt_for_rate_s — high-rate DVL (~100–250 Hz)
    otherwise false-rejects tiny steps (0.008 m / 0.004 s ⇒ 2 m/s).
    """
    if prev_alt is None:
        return False
    step = abs(float(alt) - float(prev_alt))
    if step > float(max_step_m):
        return True
    if dt_s is not None and float(dt_s) >= float(min_dt_for_rate_s):
        if step / float(dt_s) > float(max_rate_mps):
            return True
    return False


def corrected_altitude(range_m: float, roll: float, pitch: float, use_cos: bool = True) -> float:
    r = float(range_m)
    if not use_cos:
        return r
    return r * tilt_cos_correction(roll, pitch)


def floor_cov(R: np.ndarray, floor: float) -> np.ndarray:
    """Symmetrize and floor diagonal of a covariance matrix."""
    R = np.asarray(R, dtype=float).copy()
    if R.ndim == 0:
        return np.array([[max(float(R), float(floor))]])
    if R.ndim == 1:
        R = np.diag(R)
    R = 0.5 * (R + R.T)
    floor = float(floor)
    d = np.diag(R).copy()
    d = np.maximum(d, floor)
    np.fill_diagonal(R, d)
    return R
