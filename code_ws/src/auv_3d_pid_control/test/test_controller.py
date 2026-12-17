import numpy as np

from auv_3d_pid_control.allocation import allocate_pwm
from auv_3d_pid_control.controller import (
    AxisLimits,
    DepthPidController,
    PidGains,
    PoseRef,
    PoseState,
    SpeedGains,
)


def _speed_ctrl(**speed) -> DepthPidController:
    return DepthPidController(
        gains=PidGains(kp_xy=6.0, kp_z=0.0, ki_z=0.0, heave_bias=0.0, kp_roll=0.0, kp_yaw=0.0),
        limits=AxisLimits(surge=5.0, sway=5.0),
        speed_gains=SpeedGains(**speed),
        heave_priority_depth=0.25,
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


def test_speed_mode_at_speed_is_pure_feedforward():
    ctrl = _speed_ctrl()
    st = _level_state(0.0)
    st.u = 0.18
    # Pose target far away must be ignored in speed mode.
    u = ctrl.step(st, PoseRef(x=50.0, y=50.0), dt=0.05, xy_enable=True, speed_ref=(0.18, 0.0))
    assert abs(u[0] - 3.0 * 0.18) < 1e-6
    assert abs(u[1]) < 1e-6


def test_speed_mode_matches_2d_horizontal_pwm():
    # 2D allocator: FL = 1500 + 320*cmd. 3D must give the same PWM for the same cmd.
    ctrl = _speed_ctrl()
    st = _level_state(0.0)
    st.u = 0.15
    u = ctrl.step(st, PoseRef(), dt=0.05, xy_enable=True, speed_ref=(0.15, 0.0))
    pwm = allocate_pwm(u).pwm
    assert all(abs(p - (1500 + 320 * 0.15)) <= 2 for p in pwm[0:4])


def test_speed_mode_accelerates_and_clamps():
    ctrl = _speed_ctrl()
    st = _level_state(0.0)  # u = 0, want 0.80 → cmd clamps at max_surge_speed
    u = ctrl.step(st, PoseRef(), dt=0.05, xy_enable=True, speed_ref=(0.80, 0.0))
    assert abs(u[0] - 3.0 * 0.50) < 1e-6


def test_speed_mode_waits_for_xy_enable_and_keeps_depth():
    ctrl = _speed_ctrl()
    ctrl.gains.kp_z = 8.0
    st = _level_state(0.0)
    u = ctrl.step(st, PoseRef(z=1.0), dt=0.05, xy_enable=False, speed_ref=(0.18, 0.0))
    assert abs(u[0]) < 1e-9 and abs(u[1]) < 1e-9
    assert u[2] > 0.0


def test_speed_mode_tracks_the_mission_speed_while_depth_is_off():
    # Speed mode follows the mission command. The mission, not a second bleed,
    # is what slows surge when depth error grows.
    ctrl = _speed_ctrl()
    ctrl.gains.kp_z = 8.0
    st = _level_state(0.82)
    st.u = 0.20
    u = ctrl.step(st, PoseRef(z=1.0), dt=0.05, xy_enable=True, speed_ref=(0.20, 0.0))
    assert abs(u[0] - 3.0 * 0.20) < 1e-6
    assert u[2] > 0.0


def test_speed_mode_has_headroom_above_pose_limit():
    # lim_surge (pose authority) must not cap speed mode: cruise 0.18 still gets PI correction.
    ctrl = _speed_ctrl()
    ctrl.limits = AxisLimits(surge=0.55, sway=0.55)
    st = _level_state(0.0)
    st.u = 0.10  # under speed at cruise
    u = ctrl.step(st, PoseRef(), dt=0.05, xy_enable=True, speed_ref=(0.18, 0.0))
    assert u[0] > 0.55
    assert u[0] <= 3.0 * 0.50 + 1e-9  # max_surge_speed * speed_cmd_to_force


def test_pose_mode_still_capped_by_lim_surge():
    ctrl = DepthPidController(
        gains=PidGains(kp_xy=6.0, kp_z=0.0, kp_roll=0.0, kp_yaw=0.0),
        limits=AxisLimits(surge=0.55, sway=0.55),
        max_xy_speed=100.0,
        heave_priority_depth=0.01,
    )
    u = ctrl.step(_level_state(0.0), PoseRef(x=5.0), dt=0.05, xy_enable=True)
    assert abs(u[0] - 0.55) < 1e-9


def test_speed_mode_full_surge_with_yaw_fits_thrusters():
    # Max surge + max yaw on horizontals stays under the per-thruster cap (no hidden scaling).
    ctrl = _speed_ctrl()
    ctrl.gains.kp_yaw = 1.4
    ctrl.limits = AxisLimits(surge=0.55, sway=0.55, yaw=0.70)
    st = _level_state(0.0)
    u = ctrl.step(st, PoseRef(yaw=1.5), dt=0.05, xy_enable=True, speed_ref=(0.30, 0.0))
    res = allocate_pwm(u)
    assert not res.saturated
    assert max(abs(p - 1500) for p in res.pwm[0:4]) <= 300


def test_speed_to_pose_switch_restarts_slide_from_vehicle():
    ctrl = _speed_ctrl()
    st = _level_state(0.0)
    st.x = 3.0
    ctrl.step(st, PoseRef(), dt=0.05, xy_enable=True, speed_ref=(0.18, 0.0))
    # First pose step after speed mode: slide starts at the vehicle, not at a stale point.
    u = ctrl.step(st, PoseRef(x=3.0, y=0.0), dt=0.05, xy_enable=True)
    assert abs(u[0]) < 1e-6 and abs(u[1]) < 1e-6


def test_speed_mode_no_derivative_kick_on_setpoint_step():
    ctrl = _speed_ctrl(kp_u=1.0, ki_u=0.0, kd_u=0.20, max_surge_speed=1.0, speed_cmd_to_force=1.0)
    st = _level_state(0.0)
    st.u = 0.05
    ctrl.step(st, PoseRef(), dt=0.05, xy_enable=True, speed_ref=(0.05, 0.0))
    # Setpoint jumps 0.05 -> 0.20 while measured u is unchanged: kd_u must not spike.
    u = ctrl.step(st, PoseRef(), dt=0.05, xy_enable=True, speed_ref=(0.20, 0.0))
    expected = 0.20 + 1.0 * (0.20 - 0.05)
    assert abs(u[0] - expected) < 1e-9
    # When measured u rises toward u_d, -kd_u * du/dt damps the approach.
    st.u = 0.10
    u_damped = ctrl.step(st, PoseRef(), dt=0.05, xy_enable=True, speed_ref=(0.20, 0.0))
    expected_damped = 0.20 + 1.0 * (0.20 - 0.10) - 0.20 * ((0.10 - 0.05) / 0.05)
    assert abs(u_damped[0] - expected_damped) < 1e-9


def test_depth_integral_does_not_wind_up_while_heave_saturated():
    ctrl = DepthPidController(
        gains=PidGains(kp_z=8.0, kd_z=3.0, ki_z=0.05, heave_bias=0.82, kp_xy=0.0, kp_roll=0.0, kp_yaw=0.0),
        limits=AxisLimits(heave=1.70),
    )
    # Large depth error (1.5 m): Fz_pd = 12.82 >> lim_heave (1.70), so z_integral must not wind up.
    for _ in range(100):
        ctrl.step(_level_state(0.0), PoseRef(z=1.5), dt=0.05)
    assert abs(ctrl.z_integral) < 1e-9

    # Small unsaturated steady-state error (0.05 m): Fz_pd = 1.22 < 1.70, so z_integral still closes offset.
    ctrl.step(_level_state(1.45), PoseRef(z=1.5), dt=0.05)
    assert ctrl.z_integral > 0.0
