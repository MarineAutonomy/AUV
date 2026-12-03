"""Timi thruster geometry relative to DVL (= body / BCS origin).

Body axes (NED-style):
  +x forward, +y starboard, +z down

User tape measure (from DVL):
  Vertical:   x=±0.26 m, y=±0.21 m, z=-0.28 m (28 cm above), thrust UP (−z)
  Horizontal: x=±0.48 m, y=±0.27 m, z=-0.34 m (34 cm above), X-config @ 45°

Channel order (/auv/thruster_cmd):
  0 psfr, 1 sbfr, 2 psaf, 3 sbaf, 4 psms1, 5 sbms1, 6 psms2, 7 sbms2

X-config directions chosen so +PWM matches existing 2D mixer:
  surge [+ + + +], sway [+ - - +], yaw [+ - + -]
"""

from __future__ import annotations

import numpy as np

_S45 = float(np.sqrt(0.5))

# --- Positions from DVL [x, y, z] m ---
R = {
    # Horizontal X-config
    "psfr": np.array([+0.48, -0.27, -0.34]),
    "sbfr": np.array([+0.48, +0.27, -0.34]),
    "psaf": np.array([-0.48, -0.27, -0.34]),
    "sbaf": np.array([-0.48, +0.27, -0.34]),
    # Vertical
    "psms1": np.array([+0.26, -0.21, -0.28]),
    "sbms1": np.array([+0.26, +0.21, -0.28]),
    "psms2": np.array([-0.26, -0.21, -0.28]),
    "sbms2": np.array([-0.26, +0.21, -0.28]),
}

# Unit thrust direction for u>0 (PWM above neutral)
D = {
    "psfr": np.array([+_S45, +_S45, 0.0]),  # fwd + stbd
    "sbfr": np.array([+_S45, -_S45, 0.0]),  # fwd + port
    "psaf": np.array([+_S45, -_S45, 0.0]),
    "sbaf": np.array([+_S45, +_S45, 0.0]),
    "psms1": np.array([0.0, 0.0, -1.0]),  # UP
    "sbms1": np.array([0.0, 0.0, -1.0]),
    "psms2": np.array([0.0, 0.0, -1.0]),
    "sbms2": np.array([0.0, 0.0, -1.0]),
}

THRUSTER_ORDER = ("psfr", "sbfr", "psaf", "sbaf", "psms1", "sbms1", "psms2", "sbms2")
VERTICAL_ORDER = ("psms1", "sbms1", "psms2", "sbms2")
HORIZONTAL_ORDER = ("psfr", "sbfr", "psaf", "sbaf")

# Back-compat aliases used by older tests
R_VERTICAL = {k: R[k] for k in VERTICAL_ORDER}
D_VERTICAL = D["psms1"]


def _cross(r: np.ndarray, f: np.ndarray) -> np.ndarray:
    return np.cross(np.asarray(r, dtype=float), np.asarray(f, dtype=float))


def column_wrench_ned(r: np.ndarray, d_hat: np.ndarray) -> np.ndarray:
    """6-vector [Fx,Fy,Fz,Mx,My,Mz] NED-body for unit thrust along d_hat."""
    f = np.asarray(d_hat, dtype=float).reshape(3)
    m = _cross(r, f)
    return np.concatenate([f, m])


def build_B_6x8_ned() -> np.ndarray:
    """Full allocation matrix: tau_ned = B @ u, u in thruster order 0..7."""
    return np.column_stack([column_wrench_ned(R[n], D[n]) for n in THRUSTER_ORDER])


def build_B_vertical_control() -> np.ndarray:
    """3×4: u_vert=[FL,FR,RL,RR] → [F_up, Mx, My]."""
    cols = []
    for name in VERTICAL_ORDER:
        w = column_wrench_ned(R[name], D[name])
        cols.append([-float(w[2]), float(w[3]), float(w[4])])
    return np.asarray(cols, dtype=float).T


def build_B_6x4_vertical_ned() -> np.ndarray:
    return np.column_stack([column_wrench_ned(R[n], D[n]) for n in VERTICAL_ORDER])


def control_wrench_to_ned(tau_c: np.ndarray) -> np.ndarray:
    """
    Control wrench [Fx, Fy, F_up, Mx, My, Mz] → NED [Fx, Fy, Fz, Mx, My, Mz].
    F_up > 0 is upward; NED +Fz is down.
    """
    t = np.asarray(tau_c, dtype=float).reshape(6).copy()
    t[2] = -t[2]
    return t
