import numpy as np

from auv_3d_fossen_control.allocation import (
    B_VERTICAL,
    allocate_attitude_first,
    allocate_vertical,
    unconstrained_pinv,
)


def test_pinv_recovers_mix():
    tau = np.array([40.0, 12.0, -8.0])
    u = unconstrained_pinv(tau)
    assert u.shape == (4,)
    assert np.allclose(B_VERTICAL @ u, tau, atol=1e-9)


def test_attitude_first_preserves_moments_when_heave_large():
    # Huge heave request with small moments — moments should remain feasible.
    res = allocate_attitude_first(Fz=2000.0, Mx=20.0, My=-16.0, umin=-250.0, umax=250.0)
    assert res.u.min() >= -250.0 - 1e-6
    assert res.u.max() <= 250.0 + 1e-6
    # Achieved moments closer than force (priority)
    assert abs(res.tau_achieved[1] - 20.0) < abs(res.tau_achieved[0] - 2000.0)
    assert abs(res.tau_achieved[2] + 16.0) < abs(res.tau_achieved[0] - 2000.0)


def test_qp_respects_bounds():
    res = allocate_vertical(
        Fz=800.0,
        Mx=120.0,
        My=120.0,
        umin=-200.0,
        umax=200.0,
        method="qp",
        w_force=1.0,
        w_roll=8.0,
        w_pitch=8.0,
    )
    assert res.u.min() >= -200.0 - 1e-6
    assert res.u.max() <= 200.0 + 1e-6
    # Attitude weights should keep moments from collapsing completely
    assert abs(res.tau_achieved[1]) > 1.0
    assert abs(res.tau_achieved[2]) > 1.0


def test_pure_heave_symmetric():
    res = allocate_vertical(Fz=-100.0, Mx=0.0, My=0.0, umin=-250, umax=250, method="attitude_first")
    assert np.allclose(res.u, res.u[0], atol=1e-9)
    assert res.u[0] < 0  # dive → DOWN → PWM below neutral
