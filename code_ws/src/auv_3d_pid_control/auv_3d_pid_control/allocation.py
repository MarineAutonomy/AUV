"""Geometry thruster allocation (dwell_control_fg style).

Maps body axis commands u = [surge, sway, heave, roll, pitch, yaw]
to 8 normalised thruster commands, then PWM.

Channel order (/auv/thruster_cmd):
  0 psfr, 1 sbfr, 2 psaf, 3 sbaf, 4 psms1, 5 sbms1, 6 psms2, 7 sbms2
  (= front-left, front-right, rear-left, rear-right × horizontal then vertical)

Axes (NED body, z down):
  surge +forward, sway +starboard, heave +DOWN,
  roll +starboard-down, pitch +nose-UP, yaw +clockwise from above.

Proven 8×6 matrix from Nov 2021 dwell wet tests (pinv of vehicle B).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

# 8×6 allocation A: thruster_norm = A @ u_axes
# Columns: surge, sway, heave(+down), roll, pitch(+nose up), yaw
DEFAULT_A = np.array(
    [
        #        surge     sway     heave    roll     pitch    yaw
        [0.35355, 0.35355, 0.0, 0.0, 0.0, 0.56569],  # 0 FL horiz
        [0.35355, -0.35355, 0.0, 0.0, 0.0, -0.56569],  # 1 FR horiz
        [0.35355, -0.35355, 0.0, 0.0, 0.0, 0.56569],  # 2 RL horiz
        [0.35355, 0.35355, 0.0, 0.0, 0.0, -0.56569],  # 3 RR horiz
        # Roll column scaled 1.25→0.40: wet tests showed roll stealing verticals
        # (L/R alternating PWM / rock) while heave was saturated for buoyancy.
        [0.0, 0.0, -0.25, 0.40, 1.0, 0.0],  # 4 FL vert (pwm+ = UP)
        [0.0, 0.0, -0.25, -0.40, 1.0, 0.0],  # 5 FR vert
        [0.0, 0.0, -0.25, 0.40, -1.0, 0.0],  # 6 RL vert
        [0.0, 0.0, -0.25, -0.40, -1.0, 0.0],  # 7 RR vert
    ],
    dtype=float,
)

AXES = ("surge", "sway", "heave", "roll", "pitch", "yaw")


@dataclass
class AllocResult:
    pwm: list[int]
    u_norm: np.ndarray  # shape (8,)
    saturated: bool


def allocate_pwm(
    u_axes: np.ndarray,
    *,
    A: np.ndarray | None = None,
    thruster_cap: float = 1.0,
    neutral_us: int = 1500,
    span_us: float = 300.0,
    deadband_us: float = 0.0,
    min_us: int = 1200,
    max_us: int = 1800,
) -> AllocResult:
    """Map axis wrench → PWM.

    Horizontals (0..3) and verticals (4..7) saturate independently so a hard
    surge/sway command cannot scale down heave (station-keep dive+translate).
    """
    A = DEFAULT_A if A is None else np.asarray(A, dtype=float)
    u = np.asarray(u_axes, dtype=float).reshape(6)
    norm = A @ u
    cap = float(thruster_cap)
    saturated = False
    for sl in (slice(0, 4), slice(4, 8)):
        block = norm[sl]
        peak = float(np.max(np.abs(block))) if block.size else 0.0
        if peak > cap + 1e-12 and peak > 1e-12:
            saturated = True
            norm[sl] = block * (cap / peak)

    pwm: list[int] = []
    for c in norm:
        if abs(c) < 1e-3:
            us = float(neutral_us)
        else:
            us = float(neutral_us) + float(
                np.copysign(deadband_us + abs(c) * (span_us - deadband_us), c)
            )
        pwm.append(int(min(max(round(us), min_us), max_us)))
    return AllocResult(pwm=pwm, u_norm=norm, saturated=saturated)
