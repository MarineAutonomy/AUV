import math

from auv_3d_missions.depth_control.hover import step_depth_ramp
from auv_3d_missions.point_tracking.core import (
    GuidanceParams3d,
    MAX_GLIDE_HEAVE_SPEED,
    PointTracker3d,
    corner_turn_weight,
    normalize_attitudes,
    segment_depth_target,
    surge_for_turn,
    update_ilos_integrator,
)
from auv_3d_missions.station_keeping.hold import step_xy_approach


def test_steep_sloped_leg_does_not_jump_depth_target():
    # 1.5 m horizontal, 0.8 m dive: old lookahead jumped z_d by +0.75 m at e_x=0
    # and tripped heave_priority_depth / depth_lost_gate. Bounded lead stays <= 0.4*depth_gate.
    z_d = segment_depth_target(
        z0=0.20, z1=1.00, e_x=0.0, seg_len=1.50, switch_margin=0.40, depth_gate=0.20
    )
    assert 0.20 < z_d <= 0.20 + 0.4 * 0.20 + 1e-9

    # At the switch point on a gentle ramp, z_d reaches z1 cleanly.
    z_end = segment_depth_target(
        z0=0.20, z1=0.35, e_x=2.0 - 0.40, seg_len=2.0, switch_margin=0.40, depth_gate=0.20
    )
    assert abs(z_end - 0.35) < 1e-9


def test_steep_leg_paces_surge_and_waits_for_depth_before_switching():
    cfg = GuidanceParams3d()
    # 1.0 m horizontal, 1.0 m dive (45 deg): surge paced to MAX_GLIDE_HEAVE_SPEED.
    tr = PointTracker3d([(0.0, 0.0, 0.2), (1.0, 0.0, 1.2), (3.0, 0.0, 1.2)])
    step0 = tr.step(0.0, 0.0, 0.2, 0.0, 0.1, cfg)
    assert step0 is not None and step0.xy_enable
    assert step0.speed_ref is not None
    assert step0.speed_ref[0] <= MAX_GLIDE_HEAVE_SPEED + 1e-9

    # Reaching x near x1 while z is still shallow holds (x1, y1, z1) instead of skipping z1.
    catchup = tr.step(0.75, 0.0, 0.50, 0.0, 0.1, cfg)
    assert catchup is not None
    assert catchup.speed_ref is None
    assert catchup.pose_ref is not None and abs(catchup.pose_ref[2] - 1.2) < 1e-9
    assert tr.leg_index == 0

    # Even if x drifts back slightly, hysteresis keeps holding until z catches up.
    still_holding = tr.step(0.55, 0.0, 0.80, 0.0, 0.1, cfg)
    assert still_holding is not None and still_holding.pose_ref is not None
    assert tr.leg_index == 0

    # Once z is within depth_gate of z1, it advances immediately onto leg 1->2.
    advanced = tr.step(0.75, 0.0, 1.05, 0.0, 0.1, cfg)
    assert advanced is not None
    assert tr.leg_index == 1
    assert advanced.speed_ref is not None


def test_collinear_waypoint_does_not_brake_mid_line():
    wps = [(0.0, 0.0, 0.5), (2.0, 0.0, 0.5), (4.0, 0.0, 0.5)]
    assert abs(corner_turn_weight(wps, 0)) < 1e-9
    assert abs(corner_turn_weight(wps, 1) - 1.0) < 1e-9  # final WP still brakes

    cfg = GuidanceParams3d()
    tr = PointTracker3d(wps)
    tr.step(0.0, 0.0, 0.5, 0.0, 0.1, cfg)  # start at WP0
    # 0.5 m before middle waypoint (well inside corner_slow_dist=1.5 m): keeps full u_cruise.
    out = tr.step(1.5, 0.0, 0.5, 0.0, 0.1, cfg)
    assert out is not None and out.speed_ref is not None
    assert abs(out.speed_ref[0] - cfg.u_cruise) < 1e-9


def test_ninety_degree_corner_still_brakes_fully():
    wps = [(0.0, 0.0, 0.5), (2.0, 0.0, 0.5), (2.0, 2.0, 0.5)]
    w = corner_turn_weight(wps, 0)
    assert abs(w - 1.0) < 1e-9
    u = surge_for_turn(0.18, 0.04, 0.0, 0.45, math.radians(25), math.radians(55), 1.5, w)
    assert abs(u - 0.18 * (0.45 / 1.5)) < 1e-9


def test_depth_error_slows_surge_without_stopping_inside_the_lost_gate():
    cfg = GuidanceParams3d(u_cruise=0.50, depth_gate=0.20, depth_lost_gate=0.45)
    tr = PointTracker3d([(0.0, 0.0, 1.0), (4.0, 0.0, 1.0)])
    on_depth = tr.step(0.0, 0.0, 1.0, 0.0, 0.1, cfg)
    assert on_depth is not None and on_depth.speed_ref is not None
    assert abs(on_depth.speed_ref[0] - 0.50) < 1e-9

    # 0.30 m shallow: still moving, but slower than cruise.
    slowed = tr.step(0.4, 0.0, 0.70, 0.0, 0.1, cfg)
    assert slowed is not None and slowed.xy_enable and slowed.speed_ref is not None
    expected = 0.50 * (0.45 - 0.30) / (0.45 - 0.20)
    assert abs(slowed.speed_ref[0] - expected) < 1e-9
    assert 0.0 < slowed.speed_ref[0] < 0.50

    # Depth lost: stop and recover depth in place.
    stopped = tr.step(0.6, 0.0, 0.40, 0.0, 0.1, cfg)
    assert stopped is not None and not stopped.xy_enable
    assert stopped.speed_ref is not None and abs(stopped.speed_ref[0]) < 1e-9

    # Back inside the gate: speed returns gradually, not in one jump.
    recovering = tr.step(0.6, 0.0, 1.0, 0.0, 0.1, cfg)
    assert recovering is not None and recovering.xy_enable and recovering.speed_ref is not None
    assert 0.0 < recovering.speed_ref[0] < 0.50


def test_custom_glide_heave_speed_scales_sloped_leg():
    cfg = GuidanceParams3d(u_cruise=0.25, glide_heave_speed=0.08)
    tr = PointTracker3d([(0.0, 0.0, 0.2), (1.0, 0.0, 1.2)])
    out = tr.step(0.0, 0.0, 0.2, 0.0, 0.1, cfg)
    assert out is not None and out.speed_ref is not None
    assert abs(out.speed_ref[0] - 0.08) < 1e-9


def test_ilos_anti_windup_damps_large_capture_error_only():
    # Far off-track (e_y = 3*lookahead): windup rate damped 10x vs naive e_y * dt.
    z_far = update_ilos_integrator(0.0, e_y=4.2, dt=0.1, lookahead=1.4, ilos_ki=0.05, ilos_int_limit=2.0)
    assert abs(z_far - 0.1 * 4.2 / 10.0) < 1e-6

    # Near the line (e_y = 0.05 m): behaves like standard integrator (~e_y * dt).
    z_near = update_ilos_integrator(0.0, e_y=0.05, dt=0.1, lookahead=1.4, ilos_ki=0.05, ilos_int_limit=2.0)
    assert abs(z_near - 0.005) / 0.005 < 0.01


def test_starting_far_from_wp0_transits_to_wp0_first():
    cfg = GuidanceParams3d()
    # Vehicle starts at (2.5, -1.0, 0.0) ahead of WP0=(0,0,0.5) -> WP1=(2,0,0.5).
    # Without lead-in, e_x=2.5 would immediately skip leg 0->1 on tick 1.
    tr = PointTracker3d([(0.0, 0.0, 0.5), (2.0, 0.0, 0.5)])
    first = tr.step(2.5, -1.0, 0.0, 0.0, 0.1, cfg)
    assert first is not None
    assert not tr.done
    assert len(tr.waypoints) == 3
    assert tr.waypoints[0] == (2.5, -1.0, 0.5)
    assert not first.xy_enable  # dives to 0.5 m in place before transiting to WP0

    # Once at depth 0.5 m, drives toward WP0=(0, 0, 0.5).
    moving = tr.step(2.5, -1.0, 0.5, math.atan2(1.0, -2.5), 0.1, cfg)
    assert moving is not None and moving.xy_enable
    assert moving.speed_ref is not None and moving.speed_ref[0] > 0.0
    assert "lead->1/2" in moving.status


def test_station_keeping_approach_speed_ramps_only_after_xy_enable():
    # While diving (xy_enable=False), XY reference stays anchored at the vehicle.
    held = step_xy_approach(None, x=1.0, y=-2.0, tx=4.0, ty=-2.0, approach_speed=0.15, dt=0.1, xy_enable=False)
    assert held == (1.0, -2.0)

    # Once xy_enable=True, advances at approach_speed * dt toward target and clamps at target.
    ref1 = step_xy_approach(None, x=1.0, y=-2.0, tx=4.0, ty=-2.0, approach_speed=0.15, dt=0.1, xy_enable=True)
    assert abs(ref1[0] - 1.015) < 1e-9 and abs(ref1[1] - (-2.0)) < 1e-9
    ref_done = step_xy_approach((3.995, -2.0), x=3.9, y=-2.0, tx=4.0, ty=-2.0, approach_speed=0.15, dt=0.1, xy_enable=True)
    assert ref_done == (4.0, -2.0)


def test_depth_control_dive_speed_ramps_smoothly_to_target():
    z1 = step_depth_ramp(None, z=0.10, target_depth=1.00, dive_speed=0.15, dt=0.1)
    assert abs(z1 - 0.115) < 1e-9
    z2 = step_depth_ramp(z1, z=0.11, target_depth=1.00, dive_speed=0.15, dt=0.1)
    assert abs(z2 - 0.130) < 1e-9
    z_done = step_depth_ramp(0.99, z=0.95, target_depth=1.00, dive_speed=0.15, dt=0.1)
    assert abs(z_done - 1.00) < 1e-9
    # Very high dive_speed cannot run z_ref more than 0.30 m ahead of actual z.
    z_capped = step_depth_ramp(0.35, z=0.10, target_depth=2.00, dive_speed=0.60, dt=0.5)
    assert abs(z_capped - 0.40) < 1e-9


def test_normalize_attitudes_converts_deg_and_pads_missing():
    atts = normalize_attitudes([10.0], [-5.0, 2.0], [90.0], 3)
    assert abs(atts[0][0] - math.radians(10.0)) < 1e-9
    assert abs(atts[0][1] - math.radians(-5.0)) < 1e-9
    assert abs(atts[0][2] - math.radians(90.0)) < 1e-9
    # Missing roll -> 0, pitch given for WP1, yaw missing -> None (keep LOS heading).
    assert atts[1] == (0.0, math.radians(2.0), None)
    assert atts[2] == (0.0, 0.0, None)


def test_roll_pitch_flythrough_when_waypoints_have_no_yaw():
    cfg = GuidanceParams3d()
    wps = [(0.0, 0.0, 0.5), (2.0, 0.0, 0.5), (4.0, 0.0, 0.5)]
    atts = normalize_attitudes([0.0, 10.0, 20.0], [0.0, 5.0, -5.0], [], 3)  # no yaw -> not exact
    tr = PointTracker3d(wps, attitudes=atts)

    # Leg 0->1 heads to WP1: depth_ref carries WP1 roll/pitch, yaw is the LOS heading.
    leg0 = tr.step(0.0, 0.0, 0.5, 0.0, 0.1, cfg)
    assert leg0 is not None and leg0.speed_ref is not None
    assert abs(leg0.depth_ref[1] - math.radians(10.0)) < 1e-9
    assert abs(leg0.depth_ref[2] - math.radians(5.0)) < 1e-9

    # Fly through WP1 (no stop) and take WP2's roll/pitch on the next leg.
    tr.step(1.7, 0.0, 0.5, 0.0, 0.1, cfg)
    leg1 = tr.step(2.1, 0.0, 0.5, 0.0, 0.1, cfg)
    assert leg1 is not None and tr.leg_index == 1 and leg1.speed_ref is not None
    assert abs(leg1.depth_ref[1] - math.radians(20.0)) < 1e-9
    assert abs(leg1.depth_ref[2] - math.radians(-5.0)) < 1e-9


def test_exact_pose_waypoint_holds_full_pose_until_settled_then_continues():
    cfg = GuidanceParams3d(pose_settle_s=0.3)
    wps = [(0.0, 0.0, 0.5), (2.0, 0.0, 0.5), (4.0, 0.0, 0.5)]
    atts = normalize_attitudes([0.0, 10.0, 0.0], [0.0, 5.0, 0.0], [0.0, 45.0, 90.0], 3)
    tr = PointTracker3d(wps, attitudes=atts)

    # Starting on P1: its pose (yaw 0) is settled first, held as a pose reference.
    first = tr.step(0.0, 0.0, 0.5, 0.0, 0.1, cfg, roll=0.0, pitch=0.0)
    assert first is not None and first.speed_ref is None and first.pose_ref is not None
    for _ in range(4):
        out = tr.step(0.0, 0.0, 0.5, 0.0, 0.1, cfg, roll=0.0, pitch=0.0)
    assert out is not None and out.speed_ref is not None and tr.leg_index == 0

    # Reaching WP1 with the wrong heading: hold the exact pose (roll/pitch/yaw), do not advance.
    tr.step(1.7, 0.0, 0.5, 0.0, 0.1, cfg, roll=0.0, pitch=0.0)
    for _ in range(6):
        held = tr.step(2.0, 0.0, 0.5, 0.0, 0.1, cfg, roll=0.0, pitch=0.0)
        assert held is not None and held.speed_ref is None and held.pose_ref is not None
        assert tr.leg_index == 0
    assert abs(held.pose_ref[0] - 2.0) < 1e-9 and abs(held.pose_ref[1]) < 1e-9
    assert abs(held.pose_ref[3] - math.radians(10.0)) < 1e-9
    assert abs(held.pose_ref[4] - math.radians(5.0)) < 1e-9
    assert abs(held.pose_ref[5] - math.radians(45.0)) < 1e-9
    assert abs(held.depth_ref[3] - math.radians(45.0)) < 1e-9

    # Once the pose is reached and stays within tolerance, it continues on the next leg.
    yaw45, r10, p5 = math.radians(45.0), math.radians(10.0), math.radians(5.0)
    for _ in range(5):
        out = tr.step(2.0, 0.0, 0.5, yaw45, 0.1, cfg, roll=r10, pitch=p5)
    assert tr.leg_index == 1
    assert out is not None and out.speed_ref is not None


def test_exact_pose_gives_up_after_timeout_instead_of_hanging():
    cfg = GuidanceParams3d(pose_settle_s=1.0, pose_timeout_s=0.5)
    atts = normalize_attitudes([0.0, 0.0], [0.0, 0.0], [0.0, 90.0], 2)
    tr = PointTracker3d([(0.0, 0.0, 0.5), (2.0, 0.0, 0.5)], attitudes=atts)
    for _ in range(6):  # settle P1 at the start (already there)
        tr.step(0.0, 0.0, 0.5, 0.0, 0.1, cfg)
    tr.step(1.7, 0.0, 0.5, 0.0, 0.1, cfg)
    for _ in range(10):  # yaw never reaches 90 deg, so it must time out and finish
        tr.step(2.0, 0.0, 0.5, 0.0, 0.1, cfg)
    assert tr.done


def test_lead_in_leg_uses_first_waypoint_attitude():
    cfg = GuidanceParams3d()
    wps = [(5.0, 0.0, 0.5), (8.0, 0.0, 0.5)]
    atts = normalize_attitudes([15.0, 0.0], [0.0, 0.0], [], 2)
    tr = PointTracker3d(wps, attitudes=atts)
    out = tr.step(0.0, 0.0, 0.5, 0.0, 0.1, cfg)  # starts far from WP0 -> lead-in to P1
    assert out is not None and tr.waypoints[0][0] == 0.0
    assert abs(out.depth_ref[1] - math.radians(15.0)) < 1e-9


def test_final_hold_finishes_after_hold_time():
    cfg = GuidanceParams3d(final_hold_s=0.5, acceptance_radius=0.60)
    tr = PointTracker3d([(0.0, 0.0, 0.5), (1.0, 0.0, 0.5)])
    tr.step(0.0, 0.0, 0.5, 0.0, 0.1, cfg)
    out = None
    for _ in range(12):
        out = tr.step(1.0, 0.0, 0.5, 0.0, 0.1, cfg)
        if tr.done:
            break
    assert tr.done and out is not None
    assert not tr.finished
    assert "holding final waypoint" in out.status

    # Still inside the hold, but the 0.5 s hold has not elapsed yet.
    for _ in range(3):
        out = tr.step(1.0, 0.0, 0.5, 0.0, 0.1, cfg)
    assert out is not None and not tr.finished
    assert "holding final waypoint" in out.status

    for _ in range(4):
        out = tr.step(1.0, 0.0, 0.5, 0.0, 0.1, cfg)
    assert tr.finished
    assert out is not None and "finished" in out.status
    assert out.pose_ref is not None


def test_final_hold_keeps_counting_if_vehicle_leaves_the_hold():
    cfg = GuidanceParams3d(final_hold_s=1.0, acceptance_radius=0.40)
    tr = PointTracker3d([(0.0, 0.0, 0.5), (1.0, 0.0, 0.5)])
    tr.step(0.0, 0.0, 0.5, 0.0, 0.1, cfg)
    started = None
    for _ in range(12):
        started = tr.step(1.0, 0.0, 0.5, 0.0, 0.1, cfg)
        if tr.done:
            break
    assert tr.done and started is not None
    assert "holding final waypoint" in started.status
    # Leave the waypoint. The fixed hold timer keeps running and the pose stays commanded.
    left = tr.step(0.2, 0.0, 0.5, 0.0, 0.1, cfg)
    assert left is not None and not tr.finished
    assert "holding final waypoint" in left.status
    assert left.pose_ref is not None and abs(left.pose_ref[0] - 1.0) < 1e-9
    out = left
    for _ in range(12):
        out = tr.step(0.2, 0.0, 0.5, 0.0, 0.1, cfg)
        if tr.finished:
            break
    assert tr.finished
    assert out is not None and "finished" in out.status
    assert out.pose_ref is not None and abs(out.pose_ref[0] - 1.0) < 1e-9


def test_no_attitudes_keeps_level_and_path_heading():
    cfg = GuidanceParams3d()
    tr = PointTracker3d([(0.0, 0.0, 0.5), (2.0, 0.0, 0.5)])
    mid = tr.step(0.0, 0.0, 0.5, 0.0, 0.1, cfg)
    assert mid is not None and mid.depth_ref[1] == 0.0 and mid.depth_ref[2] == 0.0
    end = tr.step(1.9, 0.0, 0.5, 0.0, 0.1, cfg)
    assert end is not None and end.pose_ref is not None
    assert end.pose_ref[3] == 0.0 and end.pose_ref[4] == 0.0
    assert abs(end.pose_ref[5]) < 1e-9  # path heading (0 rad) kept
