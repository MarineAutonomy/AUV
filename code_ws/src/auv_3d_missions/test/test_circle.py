import math

from auv_3d_missions.circle.circle import CircleParams, CircleTracker3d


def _cfg(**kw) -> CircleParams:
    base = dict(radius=2.0, depth=1.0, ilos_ki=0.0)
    base.update(kw)
    return CircleParams(**base)


def test_heading_is_tangent_on_the_circle_cw_and_ccw():
    # North point of the circle: clockwise travels east (+90 deg), counter-clockwise west.
    cw = CircleTracker3d().step(2.0, 0.0, 1.0, 0.0, 0.1, _cfg())
    ccw = CircleTracker3d().step(2.0, 0.0, 1.0, 0.0, 0.1, _cfg(direction=-1.0))
    assert abs(cw.speed_ref[2] - math.pi / 2) < 1e-9
    assert abs(ccw.speed_ref[2] + math.pi / 2) < 1e-9
    # Facing the wrong way (90 deg off): turn first, no surge.
    assert cw.xy_enable and cw.speed_ref[0] == 0.0
    # Already aligned with the circle: full cruise.
    aligned = CircleTracker3d().step(2.0, 0.0, 1.0, math.pi / 2, 0.1, _cfg())
    assert aligned.speed_ref[0] == _cfg().u_cruise


def test_steers_back_towards_the_circle_from_both_sides():
    cfg = _cfg()
    # Clockwise at the north point: the centre is to the right (south-ish).
    outside = CircleTracker3d().step(3.0, 0.0, 1.0, 0.0, 0.1, cfg).speed_ref[2]
    inside = CircleTracker3d().step(1.0, 0.0, 1.0, 0.0, 0.1, cfg).speed_ref[2]
    assert outside > math.pi / 2  # turn right, towards the centre
    assert inside < math.pi / 2  # turn left, away from the centre


def test_waits_for_depth_before_moving():
    out = CircleTracker3d().step(2.0, 0.0, 0.0, 0.0, 0.1, _cfg())  # 1 m above the target depth
    assert not out.xy_enable
    assert out.speed_ref[0] == 0.0
    assert abs(out.depth_ref[0] - 1.0) < 1e-9


def test_surge_is_limited_by_yaw_rate_on_small_circles():
    cfg = _cfg(radius=0.5, u_cruise=0.30)
    out = CircleTracker3d().step(0.5, 0.0, 1.0, math.pi / 2, 0.1, cfg)
    assert out.speed_ref[0] <= math.radians(cfg.max_yaw_rate_dps) * 0.5 + 1e-9


def test_near_the_centre_it_drives_straight_out():
    out = CircleTracker3d().step(0.05, 0.0, 1.0, 0.7, 0.1, _cfg())
    assert abs(out.speed_ref[2] - 0.7) < 1e-9
    assert out.speed_ref[0] > 0.0


def _drive_on_circle(tracker, cfg, laps_deg, d=1.0, start_deg=30.0):
    """Perfect tracking: place the vehicle on the circle and advance it by 1 deg per step."""
    last = None
    for k in range(int(laps_deg)):
        th = math.radians(start_deg) + d * math.radians(k)
        x = cfg.center_x + cfg.radius * math.cos(th)
        y = cfg.center_y + cfg.radius * math.sin(th)
        yaw = th + d * math.pi / 2
        last = tracker.step(x, y, cfg.depth, yaw, 0.1, cfg)
        if tracker.done:
            return last, k
    return last, None


def test_one_lap_completes_then_holds_the_join_point():
    cfg = _cfg(center_x=1.0, center_y=-2.0, laps=1.0)
    tr = CircleTracker3d()
    last, k = _drive_on_circle(tr, cfg, 400)
    assert tr.done and k is not None and 358 <= k <= 361
    assert last.speed_ref is None and last.pose_ref is not None
    th0 = math.radians(30.0)
    assert abs(last.pose_ref[0] - (1.0 + 2.0 * math.cos(th0))) < 1e-6
    assert abs(last.pose_ref[1] - (-2.0 + 2.0 * math.sin(th0))) < 1e-6
    assert abs(last.pose_ref[2] - 1.0) < 1e-9
    assert abs(last.pose_ref[5] - (th0 + math.pi / 2)) < 1e-6  # heading along the circle
    assert "completed" in last.status or "finishing" in last.status


def test_counter_clockwise_laps_and_two_laps():
    cfg = _cfg(direction=-1.0, laps=2.0)
    tr = CircleTracker3d()
    _, k = _drive_on_circle(tr, cfg, 800, d=-1.0)
    assert tr.done and 718 <= k <= 721


def test_laps_zero_never_finishes():
    cfg = _cfg(laps=0.0)
    tr = CircleTracker3d()
    _, k = _drive_on_circle(tr, cfg, 1000)
    assert not tr.done and k is None
    assert tr.laps_done > 2.5


def test_lap_counting_starts_only_on_the_circle():
    cfg = _cfg()
    tr = CircleTracker3d()
    tr.step(0.0, 5.0, 1.0, 0.0, 0.1, cfg)  # far outside, at depth
    assert not tr.captured
    tr.step(2.0, 0.0, 1.0, 0.0, 0.1, cfg)  # joins the circle
    assert tr.captured and tr.laps_done == 0.0
