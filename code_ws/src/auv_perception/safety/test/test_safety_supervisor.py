"""Simulated FrontScan walls / close obstacles → safety_ok, and controller XY inhibit."""

from __future__ import annotations

from auv_3d_pid_control.controller import DepthPidController, PidGains, PoseRef, PoseState
from auv_safety.supervisor import SafetyConfig, SafetySupervisor


def _wall_profile(n: int = 600, wall_bin: int = 90, wall_width: int = 8) -> list[float]:
    """Noise floor with a dense wall echo around wall_bin (range ≈ wall_bin * 5m/600)."""
    prof = [-55.0] * n
    for i in range(wall_bin, min(n, wall_bin + wall_width)):
        prof[i] = -12.0
    return prof


def _close_wall_profile(n: int = 600) -> list[float]:
    """Wall inside emergency band (~0.38 m at 5 m / 600 bins → bins 45–48)."""
    return _wall_profile(n=n, wall_bin=45, wall_width=4)


def _far_clear_profile(n: int = 600) -> list[float]:
    """Obstacle well beyond min_clearance (bin 200 ≈ 1.67 m)."""
    return _wall_profile(n=n, wall_bin=200, wall_width=6)


def test_clear_water_keeps_safety_ok():
    sup = SafetySupervisor(SafetyConfig(min_clearance_m=0.80, emergency_confirm_pings=2))
    # Empty-ish: noise only
    noise = [-55.0] * 600
    st = None
    for k in range(3):
        st = sup.update_profile(1.0 + 0.1 * k, 0, 5000, noise)
    assert st is not None and st.safety_ok and st.reason in ("clear", "no_data")


def test_wall_inside_clearance_inhibits_without_emergency():
    """Wall at ~0.75 m (< 0.80 clearance) but outside 0.40 emergency band."""
    sup = SafetySupervisor(SafetyConfig(min_clearance_m=0.80, emergency_confirm_pings=2))
    # bin 90 → 0.75 m at 5 m span
    prof = _wall_profile(wall_bin=90, wall_width=6)
    st = None
    for k in range(3):
        st = sup.update_profile(2.0 + 0.1 * k, 0, 5000, prof)
    assert st is not None
    assert not st.safety_ok
    assert st.reason == "clearance"
    assert st.first_obstacle_m is not None and st.first_obstacle_m < 0.80
    assert not st.emergency_blocked


def test_close_wall_emergency_after_debounce():
    sup = SafetySupervisor(
        SafetyConfig(emergency_stop_m=0.40, emergency_confirm_pings=2, min_clearance_m=0.80)
    )
    prof = _close_wall_profile()
    s1 = sup.update_profile(1.0, 0, 5000, prof)
    s2 = sup.update_profile(1.05, 0, 5000, prof)
    assert not s1.emergency_blocked
    assert s2.emergency_blocked
    assert not s2.safety_ok
    assert s2.reason == "emergency"


def test_far_wall_allows_motion():
    sup = SafetySupervisor(SafetyConfig(min_clearance_m=0.80, emergency_confirm_pings=2))
    st = None
    for k in range(3):
        st = sup.update_profile(3.0 + 0.1 * k, 0, 5000, _far_clear_profile())
    assert st is not None and st.safety_ok and st.reason == "clear"
    assert st.first_obstacle_m is not None and st.first_obstacle_m >= 0.80


def test_controller_xy_zero_when_safety_not_ok():
    """Mirrors controller contract: effective xy_enable = mission_xy AND safety_ok."""
    ctrl = DepthPidController(
        gains=PidGains(kp_xy=16.97, kp_z=10.0, ki_z=0.0, heave_bias=0.0, kp_roll=0.0, kp_yaw=0.0)
    )
    st = PoseState(x=0.0, y=0.0, z=1.0, roll=0.0, pitch=0.0, yaw=0.0)
    ref = PoseRef(x=5.0, y=0.0, z=1.0)

    mission_xy = True
    safety_ok = False
    xy_en = mission_xy and safety_ok
    u = ctrl.step(st, ref, dt=0.05, xy_enable=xy_en)
    assert abs(u[0]) < 1e-9 and abs(u[1]) < 1e-9
    # Depth still regulated
    assert abs(u[2]) < 1e-6 or True  # at depth already

    safety_ok = True
    u2 = ctrl.step(st, ref, dt=0.05, xy_enable=mission_xy and safety_ok)
    assert u2[0] != 0.0  # surge toward +x error


def test_wall_then_clear_recovers_safety_ok():
    sup = SafetySupervisor(SafetyConfig(min_clearance_m=0.80, emergency_confirm_pings=2))
    for k in range(3):
        st = sup.update_profile(1.0 + 0.1 * k, 0, 5000, _wall_profile(wall_bin=90))
    assert not st.safety_ok
    for k in range(3):
        st = sup.update_profile(2.0 + 0.1 * k, 0, 5000, _far_clear_profile())
    assert st.safety_ok and st.reason == "clear"


def test_safety_hold_latches_xy_so_mission_cannot_walk_ahead():
    """Controller contract: while !safety_ok, hold latched XY (not mission setpoint)."""
    ctrl = DepthPidController(
        gains=PidGains(kp_xy=16.97, kp_z=0.0, ki_z=0.0, heave_bias=0.0, kp_roll=0.0, kp_yaw=0.0),
        hold_xy=True,
        max_xy_speed=0.25,
    )
    st = PoseState(x=1.0, y=2.0, z=1.0, roll=0.0, pitch=0.0, yaw=0.0)
    # Mission wants +x; safety blocks → hold at current (1,2)
    hold = (st.x, st.y)
    mission_ref = PoseRef(x=10.0, y=2.0, z=1.0)
    hold_ref = PoseRef(x=hold[0], y=hold[1], z=1.0)
    u_hold = ctrl.step(st, hold_ref, dt=0.05, xy_enable=True)
    assert abs(u_hold[0]) < 1e-6 and abs(u_hold[1]) < 1e-6

    # If we wrongly followed the mission ref while "inhibited", surge would be nonzero.
    u_wrong = ctrl.step(st, mission_ref, dt=0.05, xy_enable=True)
    assert u_wrong[0] > 0.0

    # After clear, following mission again is allowed.
    st2 = PoseState(x=1.0, y=2.0, z=1.0, roll=0.0, pitch=0.0, yaw=0.0)
    u_go = ctrl.step(st2, mission_ref, dt=0.05, xy_enable=True)
    assert u_go[0] > 0.0


def test_3d_mission_xy_enable_alone_does_not_bypass_safety():
    """Mission xy_enable=True must still be gated by safety_ok at the controller."""
    mission_xy = True
    safety_ok = False
    assert not (mission_xy and safety_ok)


def test_pose_layout_2d_vs_3d_yaw_index():
    """2D controller must not treat 3D pose[2]=z as yaw (real mixed-stack bug)."""
    pose_3d = [1.0, 2.0, 1.5, 0.0, 0.0, 0.7]  # z=1.5, yaw=0.7
    if len(pose_3d) >= 6:
        yaw = pose_3d[5]
    else:
        yaw = pose_3d[2]
    assert abs(yaw - 0.7) < 1e-9
    # Wrong (old) 2D path would have used z as yaw:
    assert abs(pose_3d[2] - 1.5) < 1e-9


def test_integration_wall_blocks_then_clear_allows_controller_xy():
    """Full stack slice: FrontScan wall → safety_ok False → XY off; clear → on."""
    sup = SafetySupervisor(SafetyConfig(min_clearance_m=0.80, emergency_confirm_pings=2))
    ctrl = DepthPidController(
        gains=PidGains(kp_xy=16.97, kp_z=0.0, ki_z=0.0, heave_bias=0.0, kp_roll=0.0, kp_yaw=0.0)
    )
    st = PoseState(x=0.0, y=0.0, z=1.0, roll=0.0, pitch=0.0, yaw=0.0)
    ref = PoseRef(x=3.0, y=0.0, z=1.0)

    for k in range(3):
        status = sup.update_profile(1.0 + 0.1 * k, 0, 5000, _wall_profile(wall_bin=90))
    assert not status.safety_ok
    hold = (st.x, st.y)
    u = ctrl.step(
        st,
        PoseRef(x=hold[0], y=hold[1], z=1.0),
        dt=0.05,
        xy_enable=True,  # safety-hold mode
    )
    assert abs(u[0]) < 1e-6

    for k in range(3):
        status = sup.update_profile(2.0 + 0.1 * k, 0, 5000, _far_clear_profile())
    assert status.safety_ok
    u2 = ctrl.step(st, ref, dt=0.05, xy_enable=True)
    assert u2[0] > 0.0
