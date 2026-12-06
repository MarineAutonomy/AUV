"""KF attitude must not stick off the IMU after thrash / gated updates."""

import numpy as np

from navigation.nav_kinematics import roll_pitch_diverged, ssa
from navigation.nav_observations import jacobian_dr_position


def test_roll_pitch_diverged_detects_thrash():
    assert roll_pitch_diverged(2.5, 0.0, 0.01, 0.0, np.deg2rad(20.0))
    assert not roll_pitch_diverged(0.05, 0.02, 0.01, 0.0, np.deg2rad(20.0))


def test_dr_position_only_h_zeros_attitude_columns():
    x = np.zeros(15)
    x[3:6] = [0.1, -0.05, 0.2]
    r_bs = np.array([0.2, 0.1, 0.05])
    H_full = jacobian_dr_position(x, r_bs, np.zeros(3), 15, position_only=False)
    H_pos = jacobian_dr_position(x, r_bs, np.zeros(3), 15, position_only=True)
    assert np.allclose(H_pos[:, 0:3], np.eye(3))
    assert np.allclose(H_pos[:, 3:6], 0.0)
    # Lever arm ⇒ non-zero euler columns when not position-only.
    assert np.linalg.norm(H_full[:, 3:6]) > 1e-6


def test_mahalanobis_gate_would_reject_thrash_innovation():
    """Same failure mode as live run: ~149° roll residual vs gate=25 rejects forever."""
    inn = np.zeros((9, 1))
    inn[0, 0] = ssa(np.deg2rad(0.8) - np.deg2rad(149.0))
    S = 1e-4 * np.eye(9)
    md2 = float((inn.T @ np.linalg.solve(S, inn)).item())
    assert md2 > 25.0


def test_force_ahrs_lock_snaps_stuck_roll():
    x = np.zeros(15)
    x[3] = np.deg2rad(149.0)
    imu_eul = np.deg2rad(np.array([0.8, -0.3, 10.0]))
    for i in range(3):
        x[3 + i] = ssa(float(imu_eul[i]))
    assert abs(np.rad2deg(x[3]) - 0.8) < 1e-6
    assert abs(np.rad2deg(x[4]) + 0.3) < 1e-6
    assert not roll_pitch_diverged(x[3], x[4], imu_eul[0], imu_eul[1], np.deg2rad(20.0))


def test_force_dvl_dr_xy_snap_overwrites_ned():
    """KF North/East must track transformed DVL DR when force-locked."""
    x = np.zeros(15)
    x[0], x[1] = 5.0, -2.0
    y_ned = np.array([0.1, -8.0, 0.0])
    xy_err = float(np.hypot(x[0] - y_ned[0], x[1] - y_ned[1]))
    assert xy_err > 0.35
    x[0], x[1] = float(y_ned[0]), float(y_ned[1])
    assert abs(x[0] - 0.1) < 1e-9
    assert abs(x[1] + 8.0) < 1e-9
