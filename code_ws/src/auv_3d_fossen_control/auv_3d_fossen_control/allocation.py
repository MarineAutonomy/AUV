"""Fossen-style vertical thrust allocation with saturation priority.

Uses measured Timi geometry (DVL origin) from thruster_geometry.py.

Control wrench for verticals:
  tau = [F_up, Mx, My]
  F_up > 0 → net UP (PWM above neutral)
  Mx, My → NED-body moments from r × F
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Literal

import numpy as np

from auv_3d_fossen_control.thruster_geometry import (
    build_B_6x8_ned,
    build_B_vertical_control,
    control_wrench_to_ned,
)

try:
    from scipy.optimize import minimize

    _HAS_SCIPY = True
except Exception:  # pragma: no cover
    _HAS_SCIPY = False


# Geometry-based 3×4 (F_up, Mx, My) ← [FL, FR, RL, RR]
B_VERTICAL = build_B_vertical_control()
# Full 6×8 NED: tau_ned = B_6x8 @ u
B_6x8 = build_B_6x8_ned()


@dataclass
class AllocResult:
    u: np.ndarray  # shape (4,) PWM deltas / unit thrusts
    tau_achieved: np.ndarray  # shape (3,)
    saturated: bool
    mode: str


def unconstrained_pinv(tau: np.ndarray, B: np.ndarray | None = None) -> np.ndarray:
    """Least-squares u for B u = tau."""
    B = B_VERTICAL if B is None else np.asarray(B, dtype=float)
    tau = np.asarray(tau, dtype=float).reshape(B.shape[0])
    # u = B.T (B B.T)^{-1} tau
    return B.T @ np.linalg.solve(B @ B.T, tau)


def scale_to_fit(u: np.ndarray, umin: float, umax: float) -> np.ndarray:
    """Uniformly scale u so all channels fit in [umin, umax], preserving direction."""
    u = np.asarray(u, dtype=float).reshape(4)
    scales = [1.0]
    for ui in u:
        if ui > umax and ui > 0:
            scales.append(umax / ui)
        elif ui < umin and ui < 0:
            scales.append(umin / ui)
    s = float(min(scales))
    return u * s


def allocate_attitude_first(
    Fz: float,
    Mx: float,
    My: float,
    umin: float,
    umax: float,
) -> AllocResult:
    """
    Priority allocation: satisfy (Mx, My) first, residual capacity → F_up.
    Fz argument is F_up (positive = UP).
    """
    umin = float(umin)
    umax = float(umax)
    u_att = unconstrained_pinv(np.array([0.0, Mx, My]))
    if np.any(u_att > umax + 1e-9) or np.any(u_att < umin - 1e-9):
        u_att = scale_to_fit(u_att, umin, umax)

    # Common-mode heave: each thruster += dw ⇒ F_up += 4*dw (row0 of B is all ones)
    room_up = float(np.min(umax - u_att))
    room_dn = float(np.min(u_att - umin))
    dw_req = float(Fz) / 4.0
    dw = float(np.clip(dw_req, -room_dn, room_up))
    u = np.clip(u_att + dw, umin, umax)
    tau_hat = B_VERTICAL @ u
    sat = bool(abs(dw - dw_req) > 1e-6)
    return AllocResult(u=u, tau_achieved=tau_hat, saturated=sat, mode="attitude_first")


def allocate_qp(
    Fz: float,
    Mx: float,
    My: float,
    umin: float,
    umax: float,
    w_force: float = 1.0,
    w_roll: float = 5.0,
    w_pitch: float = 5.0,
) -> AllocResult:
    """Weighted LS QP with box constraints (attitude weighted higher by default)."""
    tau = np.array([Fz, Mx, My], dtype=float)
    W = np.diag([float(w_force), float(w_roll), float(w_pitch)])
    u0 = np.clip(unconstrained_pinv(tau), umin, umax)

    if not _HAS_SCIPY:
        return allocate_attitude_first(Fz, Mx, My, umin, umax)

    def cost(u):
        r = W @ (B_VERTICAL @ u - tau)
        return float(r @ r + 1e-6 * (u @ u))

    bounds = [(float(umin), float(umax))] * 4
    res = minimize(cost, u0, method="SLSQP", bounds=bounds, options={"maxiter": 60, "ftol": 1e-10})
    u = np.clip(np.asarray(res.x, dtype=float).reshape(4), umin, umax)
    tau_hat = B_VERTICAL @ u
    sat = bool(np.any(u >= umax - 1e-6) or np.any(u <= umin + 1e-6))
    return AllocResult(u=u, tau_achieved=tau_hat, saturated=sat, mode="qp")


def allocate_vertical(
    Fz: float,
    Mx: float,
    My: float,
    umin: float,
    umax: float,
    method: Literal["qp", "attitude_first", "pinv_scale"] = "qp",
    w_force: float = 1.0,
    w_roll: float = 5.0,
    w_pitch: float = 5.0,
) -> AllocResult:
    method = str(method).lower().strip()
    if method == "attitude_first":
        return allocate_attitude_first(Fz, Mx, My, umin, umax)
    if method == "pinv_scale":
        u = unconstrained_pinv(np.array([Fz, Mx, My]))
        sat = bool(np.any(u > umax) or np.any(u < umin))
        u = scale_to_fit(u, umin, umax)
        return AllocResult(u=u, tau_achieved=B_VERTICAL @ u, saturated=sat, mode="pinv_scale")
    return allocate_qp(Fz, Mx, My, umin, umax, w_force=w_force, w_roll=w_roll, w_pitch=w_pitch)


@dataclass
class AllocResult6:
    u: np.ndarray  # shape (8,)
    tau_achieved_ned: np.ndarray  # shape (6,)
    saturated: bool
    mode: str


def allocate_6dof(
    tau_control: np.ndarray,
    umin: float,
    umax: float,
    w: np.ndarray | None = None,
    method: Literal["qp", "pinv_scale"] = "qp",
) -> AllocResult6:
    """
    Full 6×8 allocation.

    tau_control = [Fx, Fy, F_up, Mx, My, Mz]  (F_up>0 upward)
    Returns thruster commands u[0..7] in Arduino order.
    """
    tau_ned = control_wrench_to_ned(tau_control)
    B = B_6x8
    if w is None:
        # Prefer attitude (Mx,My) then yaw, then heave, then surge/sway
        w = np.array([1.0, 1.0, 2.0, 6.0, 6.0, 3.0])
    W = np.diag(np.asarray(w, dtype=float).reshape(6))

    u0 = B.T @ np.linalg.solve(B @ B.T + 1e-9 * np.eye(6), tau_ned)
    u0 = np.clip(u0, umin, umax)

    method = str(method).lower().strip()
    if method == "pinv_scale" or not _HAS_SCIPY:
        # Recompute unconstrained then scale
        u = B.T @ np.linalg.solve(B @ B.T + 1e-9 * np.eye(6), tau_ned)
        sat = bool(np.any(u > umax) or np.any(u < umin))
        # Independent scale-to-fit for 8-vector
        scales = [1.0]
        for ui in u:
            if ui > umax and ui > 0:
                scales.append(umax / ui)
            elif ui < umin and ui < 0:
                scales.append(umin / ui)
        u = u * float(min(scales))
        return AllocResult6(u=u, tau_achieved_ned=B @ u, saturated=sat, mode="pinv_scale")

    def cost(u):
        r = W @ (B @ u - tau_ned)
        return float(r @ r + 1e-6 * (u @ u))

    bounds = [(float(umin), float(umax))] * 8
    res = minimize(cost, u0, method="SLSQP", bounds=bounds, options={"maxiter": 80, "ftol": 1e-10})
    u = np.clip(np.asarray(res.x, dtype=float).reshape(8), umin, umax)
    sat = bool(np.any(u >= umax - 1e-6) or np.any(u <= umin + 1e-6))
    return AllocResult6(u=u, tau_achieved_ned=B @ u, saturated=sat, mode="qp")
