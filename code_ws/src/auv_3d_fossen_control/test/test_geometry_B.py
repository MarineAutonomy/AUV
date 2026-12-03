import numpy as np

from auv_3d_fossen_control.allocation import B_6x8, B_VERTICAL, allocate_6dof, unconstrained_pinv
from auv_3d_fossen_control.thruster_geometry import R, build_B_6x8_ned, build_B_vertical_control


def test_vertical_positions_from_dvl():
    assert np.allclose(R["psms1"], [0.26, -0.21, -0.28])
    assert np.allclose(R["sbms2"], [-0.26, 0.21, -0.28])


def test_horizontal_positions_from_dvl():
    assert np.allclose(R["psfr"], [0.48, -0.27, -0.34])
    assert np.allclose(R["sbaf"], [-0.48, 0.27, -0.34])


def test_B_vertical_lever_arms():
    B = build_B_vertical_control()
    assert np.allclose(B[0], [1, 1, 1, 1])
    assert np.allclose(B[1], [0.21, -0.21, 0.21, -0.21])
    assert np.allclose(B[2], [0.26, 0.26, -0.26, -0.26])
    assert np.allclose(B, B_VERTICAL)


def test_B_6x8_shape_and_surge_sign():
    B = build_B_6x8_ned()
    assert B.shape == (6, 8)
    assert np.allclose(B, B_6x8)
    # All horizontals (0..3) contribute +Fx
    assert np.all(B[0, 0:4] > 0)
    # Verticals have no Fx
    assert np.allclose(B[0, 4:8], 0.0)
    # Verticals: Fz NED = -1 (UP)
    assert np.allclose(B[2, 4:8], -1.0)


def test_horizontal_mixer_sway_yaw_signs():
    B = B_6x8
    # sway pattern for +u on horiz: + - - +
    assert B[1, 0] > 0 and B[1, 1] < 0 and B[1, 2] < 0 and B[1, 3] > 0
    # yaw Mz: + - + -
    assert B[5, 0] > 0 and B[5, 1] < 0 and B[5, 2] > 0 and B[5, 3] < 0


def test_pinv_vertical_roundtrip():
    tau = np.array([10.0, 0.5, -0.4])
    u = unconstrained_pinv(tau)
    assert np.allclose(B_VERTICAL @ u, tau, atol=1e-9)


def test_allocate_6dof_bounds():
    tau_c = np.array([50.0, 10.0, -80.0, 5.0, -4.0, 8.0])  # F_up negative = dive
    res = allocate_6dof(tau_c, umin=-250.0, umax=250.0, method="qp")
    assert res.u.shape == (8,)
    assert res.u.min() >= -250.0 - 1e-6
    assert res.u.max() <= 250.0 + 1e-6
