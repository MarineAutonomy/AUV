import numpy as np

from navigation.nav_depth_altitude import (
    altitude_to_depth,
    corrected_altitude,
    floor_cov,
    tilt_cos_correction,
    tilt_magnitude_rad,
)


def test_floating_depth_zero():
    alt0 = 2.40
    assert abs(altitude_to_depth(alt0, alt0)) < 1e-12


def test_deeper_positive_z():
    # Smaller altitude ⇒ larger depth
    assert abs(altitude_to_depth(2.4, 1.8) - 0.6) < 1e-12


def test_tilt_cos_reduces_altitude():
    r = 2.0
    a0 = corrected_altitude(r, 0.0, 0.0, use_cos=True)
    a1 = corrected_altitude(r, 0.3, 0.2, use_cos=True)
    assert a0 == r
    assert a1 < a0
    assert tilt_cos_correction(0.0, 0.0) == 1.0


def test_tilt_gate_helper():
    assert tilt_magnitude_rad(0.1, 0.0) == 0.1


def test_floor_cov():
    R = np.diag([1e-12, 0.5, 0.5])
    Rf = floor_cov(R, 1e-4)
    assert Rf[0, 0] >= 1e-4
    assert abs(Rf[1, 1] - 0.5) < 1e-12


def test_body_z_matches_altitude_delta():
    """Float origin: diving 0.6 m (alt drop) ⇒ body z = 0.6, not lever-arm depth."""
    alt0 = 2.40
    alt = 1.80
    z_body = altitude_to_depth(alt0, alt)
    assert abs(z_body - 0.6) < 1e-12
