"""SonarInterface angle_center: a partial sector is centred on a head angle (0 = cable side)."""
import math

from ping360_sonar.sonar_interface import SonarInterface


def _sonar():
    # Emulated sonar (no hardware): connection fails, fallback_emulated=True.
    s = SonarInterface("/dev/null-ping360", 115200, True, "serial", "0.0.0.0", 12345)
    s.configureTransducer(0, 740, 1500, 5)
    return s


def _sweep_head_angles_deg(s, n):
    out = []
    for _ in range(n):
        s.read()
        out.append(math.degrees(s.currentAngle()))
    return out


def test_default_center_matches_upstream_sector_around_cable_side():
    s = _sonar()
    s.configureAngles(60, 1, True)  # center_deg defaults to 0
    angles = _sweep_head_angles_deg(s, 200)
    assert min(angles) > -31.0 and max(angles) < 31.0
    assert abs(math.degrees(s.angleMin()) + 30.0) < 1.0 and abs(math.degrees(s.angleMax()) - 30.0) < 1.0


def test_center_180_sweeps_front_plus_minus_30_for_sector_60():
    s = _sonar()
    s.configureAngles(60, 1, True, 180)
    angles = _sweep_head_angles_deg(s, 400)
    assert min(angles) > 149.0 and max(angles) < 211.0
    assert min(angles) < 152.0 and max(angles) > 208.0  # actually reaches the edges
    assert abs(math.degrees(s.angleMin()) - 150.0) < 1.0 and abs(math.degrees(s.angleMax()) - 210.0) < 1.0
    # hardware command angle is the true head angle wrapped to 0..399 gradians
    s.angle = s.angle_min
    assert 0 <= s.headAngle() % 400 < 400
    assert abs(s.headAngle() % 400 - 167) <= 1


def test_center_wraps_through_zero_for_hardware_command():
    s = _sonar()
    s.configureAngles(120, 1, True, 0)
    s.angle = s.angle_min  # -67 grad in sector frame -> 333 on the wire
    assert s.headAngle() % 400 == 400 + s.angle_min


def test_full_scan_still_covers_every_head_angle_with_center():
    s = _sonar()
    s.configureAngles(360, 2, False, 180)
    angles = {round(a) % 360 for a in _sweep_head_angles_deg(s, 400)}
    assert len(angles) > 150  # all-round coverage


def test_angle_count_and_index_stay_valid_when_the_sector_reverses():
    """Regression: angleCount() must not go negative on the return sweep (crashed publishScan)."""
    for sector, step, center in [(60, 1, 180), (60, 10, 180), (120, 4, 180), (60, 10, 0)]:
        s = _sonar()
        s.configureAngles(sector, step, True, center)
        count = s.angleCount()
        assert count > 0
        saw_reverse = False
        for _ in range(300):
            s.read()
            saw_reverse = saw_reverse or s.angle_step < 0
            assert 0 <= s.angleIndex() < count
        assert saw_reverse


def test_full_scan_index_never_exceeds_scan_array():
    """Regression: the last angle of a full rotation indexed one past the end of scan.ranges."""
    for step, center in [(1, 0), (6, 180), (20, 180)]:
        s = _sonar()
        s.configureAngles(360, step, True, center)
        count = s.angleCount()
        seen = set()
        for _ in range(3 * count):
            s.read()
            seen.add(s.angleIndex())
        assert seen == set(range(count))  # every slot used, none out of range
