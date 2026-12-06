import numpy as np

from auv_3d_pid_control.allocation import allocate_pwm
from auv_3d_pid_control.controller import (
    DepthPidController,
    PidGains,
    PoseRef,
    PoseState,
)


def _level_state(z: float = 0.0) -> PoseState:
    return PoseState(x=0.0, y=0.0, z=z, roll=0.0, pitch=0.0, yaw=0.0)


def test_depth_error_commands_heave_down():
    ctrl = DepthPidController(gains=PidGains(kp_z=10.0, ki_z=0.0, heave_bias=0.0, kp_xy=0.0))
    u = ctrl.step(_level_state(0.0), PoseRef(z=1.0), dt=0.05)
    # u[2] heave +DOWN
    assert u[2] > 0.0
    pwm = allocate_pwm(u).pwm
    assert all(p < 1500 for p in pwm[4:8])


def test_heave_bias_adds_down_force():
    ctrl = DepthPidController(
        gains=PidGains(kp_z=0.0, ki_z=0.0, heave_bias=0.5, kp_xy=0.0, kp_roll=0.0, kp_yaw=0.0)
    )
    u = ctrl.step(_level_state(0.0), PoseRef(z=0.0), dt=0.05)
    assert abs(u[2] - 0.5) < 1e-9


def test_too_deep_commands_heave_up():
    ctrl = DepthPidController(gains=PidGains(kp_z=10.0, ki_z=0.0, heave_bias=0.0, kp_xy=0.0))
    u = ctrl.step(_level_state(1.5), PoseRef(z=1.0), dt=0.05)
    assert u[2] < 0.0
    pwm = allocate_pwm(u).pwm
    assert all(p > 1500 for p in pwm[4:8])


def test_hydro_learner_moves_c_hat_on_roll_error():
    ctrl = DepthPidController(
        gains=PidGains(kp_roll=1.6, ki_roll=0.05, kp_z=0.0, kp_xy=0.0, kp_yaw=0.0),
        learn_hydro=True,
    )
    st = _level_state(0.0)
    st.roll = 0.2
    before = ctrl.c_hat.copy()
    ctrl.step(st, PoseRef(roll=0.0), dt=0.1)
    assert not np.allclose(ctrl.c_hat, before)


def test_xy_hold_produces_world_force():
    ctrl = DepthPidController(gains=PidGains(kp_xy=16.97, kp_z=0.0, kp_roll=0.0, kp_yaw=0.0))
    st = _level_state(0.0)
    st.x = 0.5
    u = ctrl.step(st, PoseRef(x=0.0, y=0.0, z=0.0), dt=0.05, xy_enable=True)
    # error in +x world → force -x in world → body surge negative when yaw=0
    assert u[0] < 0.0


def test_xy_disabled_zeros_horizontal():
    ctrl = DepthPidController(
        gains=PidGains(kp_xy=16.97, kp_z=10.0, ki_z=0.0, heave_bias=0.0, kp_roll=0.0, kp_yaw=0.0)
    )
    st = _level_state(0.0)
    u = ctrl.step(st, PoseRef(x=5.0, y=-5.0, z=1.0), dt=0.05, xy_enable=False)
    assert abs(u[0]) < 1e-9 and abs(u[1]) < 1e-9
    assert u[2] > 0.0


def test_sliding_xy_does_not_dump_full_error():
    ctrl = DepthPidController(
        gains=PidGains(kp_xy=6.0, kd_xy=0.0, kp_z=0.0, kp_roll=0.0, kp_yaw=0.0),
        max_xy_speed=0.20,
        heave_priority_depth=0.01,  # don't bleed
    )
    st = _level_state(0.0)
    # One small step: slide moves 0.20*0.05=0.01 m toward x=5 → tiny force vs full step
    u_slide = ctrl.step(st, PoseRef(x=5.0, y=0.0, z=0.0), dt=0.05, xy_enable=True)
    ctrl2 = DepthPidController(
        gains=PidGains(kp_xy=6.0, kd_xy=0.0, kp_z=0.0, kp_roll=0.0, kp_yaw=0.0),
        max_xy_speed=100.0,  # essentially step
        heave_priority_depth=0.01,
    )
    u_step = ctrl2.step(st, PoseRef(x=5.0, y=0.0, z=0.0), dt=0.05, xy_enable=True)
    assert abs(u_slide[0]) < abs(u_step[0])
