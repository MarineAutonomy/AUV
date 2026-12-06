import numpy as np

from auv_3d_pid_control.allocation import DEFAULT_A, allocate_pwm


def test_pure_heave_down_drives_verticals_below_neutral():
    # +heave = DOWN → vertical norm negative → PWM < 1500
    res = allocate_pwm([0, 0, 1.0, 0, 0, 0], thruster_cap=1.0, span_us=300.0)
    verts = res.u_norm[4:8]
    assert np.all(verts < 0)
    assert all(p < 1500 for p in res.pwm[4:8])
    assert all(p == 1500 for p in res.pwm[0:4])


def test_pure_surge_uses_horizontals():
    res = allocate_pwm([1.0, 0, 0, 0, 0, 0])
    assert np.all(np.abs(res.u_norm[0:4]) > 0.1)
    assert np.allclose(res.u_norm[4:8], 0.0, atol=1e-9)


def test_group_saturation_scaling():
    res = allocate_pwm([0, 0, 10.0, 0, 0, 0], thruster_cap=1.0)
    assert res.saturated
    assert float(np.max(np.abs(res.u_norm))) <= 1.0 + 1e-9


def test_horiz_sat_does_not_scale_heave():
    # Huge surge alone would saturate horizontals; heave must stay full.
    heave_only = allocate_pwm([0, 0, 1.7, 0, 0, 0], thruster_cap=1.0)
    both = allocate_pwm([20.0, 20.0, 1.7, 0, 0, 0], thruster_cap=1.0)
    assert both.saturated
    assert float(np.max(np.abs(both.u_norm[0:4]))) <= 1.0 + 1e-9
    assert np.allclose(both.u_norm[4:8], heave_only.u_norm[4:8], atol=1e-9)


def test_default_A_shape():
    assert DEFAULT_A.shape == (8, 6)


def test_roll_column_weaker_than_legacy_so_heave_wins():
    # After wet fix: |roll| col 0.40, |heave| col 0.25 — still OK for moment, not 5× heave.
    assert abs(DEFAULT_A[4, 3]) == 0.40
    assert abs(DEFAULT_A[4, 2]) == 0.25
    heave = allocate_pwm([0, 0, 1.0, 0, 0, 0]).u_norm[4:8]
    roll = allocate_pwm([0, 0, 0, 1.0, 0, 0]).u_norm[4:8]
    assert float(np.max(np.abs(roll))) < 3.0 * float(np.max(np.abs(heave)))
