from auv_3d_fossen_control.cascade import VerticalCascade


def test_cascade_dive_requests_down_force():
    c = VerticalCascade()
    Fz, Mx, My, w_d = c.step(
        z=0.05,
        z_d=0.6,
        w=0.0,
        roll=0.0,
        pitch=0.0,
        p=0.0,
        q=0.0,
        dt=0.05,
    )
    assert w_d > 0  # want to go deeper (NED +z)
    assert Fz < 0  # Fz>0 is UP in allocator ⇒ dive needs negative Fz


def test_cascade_levels_attitude():
    c = VerticalCascade()
    Fz, Mx, My, w_d = c.step(
        z=0.1,
        z_d=0.1,
        w=0.0,
        roll=0.15,
        pitch=-0.1,
        p=0.0,
        q=0.0,
        roll_d=0.0,
        pitch_d=0.0,
        dt=0.05,
        use_external_w_d=0.0,
    )
    assert Mx < 0  # positive roll error → negative moment toward 0
    assert My > 0
