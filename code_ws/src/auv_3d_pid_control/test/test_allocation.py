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


def test_uniform_saturation_scaling():
    res = allocate_pwm([0, 0, 10.0, 0, 0, 0], thruster_cap=1.0)
    assert res.saturated
    assert float(np.max(np.abs(res.u_norm))) <= 1.0 + 1e-9


def test_default_A_shape():
    assert DEFAULT_A.shape == (8, 6)
