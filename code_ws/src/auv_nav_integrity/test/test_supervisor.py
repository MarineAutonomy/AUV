"""Unit tests for NavIntegritySupervisor (no ROS)."""
from __future__ import annotations

import math

from auv_nav_integrity.supervisor import (
    NavIntegrityConfig,
    NavIntegritySupervisor,
    OdomSample,
    quat_to_rpy,
)


def _sample(t: float, x: float = 0.0, y: float = 0.0, z: float = 0.0, **kw) -> OdomSample:
    return OdomSample(
        t=t,
        x=x,
        y=y,
        z=z,
        roll=kw.get("roll", 0.0),
        pitch=kw.get("pitch", 0.0),
        yaw=kw.get("yaw", 0.0),
        vx=kw.get("vx", 0.0),
        vy=kw.get("vy", 0.0),
        vz=kw.get("vz", 0.0),
        wx=kw.get("wx", 0.0),
        wy=kw.get("wy", 0.0),
        wz=kw.get("wz", 0.0),
    )


def test_quat_identity():
    r, p, y = quat_to_rpy(0.0, 0.0, 0.0, 1.0)
    assert abs(r) < 1e-9 and abs(p) < 1e-9 and abs(y) < 1e-9


def test_fail_closed_without_ready():
    sup = NavIntegritySupervisor(NavIntegrityConfig(settle_s=0.0, latch_fault=False))
    st = sup.tick(0.0, _sample(0.0), filter_ready=False, filter_stage="waiting_dvl_lock")
    assert not st.nav_ok
    assert st.reason == "waiting_dvl_lock"


def test_ok_only_after_ready():
    sup = NavIntegritySupervisor(NavIntegrityConfig(settle_s=0.0, latch_fault=False))
    assert not sup.tick(0.0, _sample(0.0), filter_ready=False).nav_ok
    st = sup.tick(0.1, _sample(0.1, x=0.05), filter_ready=True)
    assert st.nav_ok and st.reason in ("ok", "settle")


def test_ok_sequence():
    sup = NavIntegritySupervisor(NavIntegrityConfig(settle_s=0.0, latch_fault=False))
    assert sup.tick(0.0, _sample(0.0), filter_ready=True).nav_ok
    assert sup.tick(0.1, _sample(0.1, x=0.05), filter_ready=True).nav_ok


def test_nan_faults_and_latches():
    cfg = NavIntegrityConfig(settle_s=0.0, latch_fault=True)
    sup = NavIntegritySupervisor(cfg)
    bad = _sample(0.0, x=float("nan"))
    st = sup.tick(0.0, bad, filter_ready=True)
    assert not st.nav_ok and "nan" in st.reason
    st2 = sup.tick(1.0, _sample(1.0), filter_ready=True)
    assert not st2.nav_ok and st2.latched


def test_pose_jump():
    cfg = NavIntegrityConfig(settle_s=0.0, max_pose_jump_m=1.0, latch_fault=False)
    sup = NavIntegritySupervisor(cfg)
    sup.tick(0.0, _sample(0.0, x=0.0), filter_ready=True)
    st = sup.tick(0.1, _sample(0.1, x=5.0), filter_ready=True)
    assert not st.nav_ok and "pose_jump" in st.reason


def test_default_jump_limit_allows_two_meter_spike_and_rejects_larger():
    cfg = NavIntegrityConfig(settle_s=0.0, latch_fault=False)
    assert cfg.max_pose_jump_m == 2.5
    sup = NavIntegritySupervisor(cfg)
    assert sup.tick(0.0, _sample(0.0, x=0.3, z=1.1), filter_ready=True).nav_ok
    spike = sup.tick(0.06, _sample(0.06, x=1.86, y=0.47, z=2.17), filter_ready=True)
    assert spike.nav_ok
    back = sup.tick(0.12, _sample(0.12, x=0.30, z=1.11), filter_ready=True)
    assert back.nav_ok
    big = NavIntegritySupervisor(cfg)
    assert big.tick(0.0, _sample(0.0), filter_ready=True).nav_ok
    st = big.tick(0.06, _sample(0.06, x=3.0), filter_ready=True)
    assert not st.nav_ok and "pose_jump" in st.reason


def test_stale_odom():
    cfg = NavIntegrityConfig(settle_s=0.0, odom_timeout_s=0.5, latch_fault=False)
    sup = NavIntegritySupervisor(cfg)
    sup.tick(0.0, _sample(0.0), filter_ready=True)
    st = sup.tick(1.0, None, filter_ready=True)
    assert not st.nav_ok and "stale" in st.reason


def test_stale_retained_sample():
    cfg = NavIntegrityConfig(settle_s=0.0, odom_timeout_s=0.5, latch_fault=False)
    sup = NavIntegritySupervisor(cfg)
    s = _sample(0.0)
    assert sup.tick(0.0, s, filter_ready=True).nav_ok
    st = sup.tick(1.0, s, filter_ready=True)
    assert not st.nav_ok and "stale" in st.reason


def test_speed_limit():
    cfg = NavIntegrityConfig(settle_s=0.0, max_linear_speed_mps=1.0, latch_fault=False)
    sup = NavIntegritySupervisor(cfg)
    st = sup.tick(0.0, _sample(0.0, vx=3.0), filter_ready=True)
    assert not st.nav_ok and "linear_speed" in st.reason


def test_roll_limit():
    cfg = NavIntegrityConfig(settle_s=0.0, max_roll_rad=math.radians(30), latch_fault=False)
    sup = NavIntegritySupervisor(cfg)
    st = sup.tick(0.0, _sample(0.0, roll=math.radians(60)), filter_ready=True)
    assert not st.nav_ok and "roll" in st.reason


def test_settle_skips_jump_after_ready():
    cfg = NavIntegrityConfig(settle_s=2.0, max_pose_jump_m=0.2, latch_fault=False)
    sup = NavIntegritySupervisor(cfg)
    assert not sup.tick(0.0, _sample(0.0), filter_ready=False).nav_ok
    assert sup.tick(0.0, _sample(0.0), filter_ready=True).nav_ok
    # Large jump during post-ready settle → still ok
    assert sup.tick(0.1, _sample(0.1, x=10.0), filter_ready=True).nav_ok


def test_ready_drop_holds_then_recovers():
    cfg = NavIntegrityConfig(settle_s=0.0, latch_fault=True, fault_on_ready_drop=True)
    sup = NavIntegritySupervisor(cfg)
    assert sup.tick(0.0, _sample(0.0), filter_ready=True).nav_ok
    st = sup.tick(
        1.0,
        _sample(1.0),
        filter_ready=False,
        filter_stage="waiting_dvl_lock",
    )
    assert not st.nav_ok and not st.latched
    assert "dvl_lock" in st.reason
    st2 = sup.tick(2.0, _sample(2.0), filter_ready=True)
    assert st2.nav_ok and not st2.latched


def test_ready_drop_restarts_settle_before_ok():
    cfg = NavIntegrityConfig(settle_s=2.0, latch_fault=True, fault_on_ready_drop=True)
    sup = NavIntegritySupervisor(cfg)
    first = sup.tick(0.0, _sample(0.0), filter_ready=True)
    assert first.nav_ok and first.reason == "settle"
    ready = sup.tick(2.0, _sample(2.0), filter_ready=True)
    assert ready.nav_ok and ready.reason == "ok"
    dropped = sup.tick(
        2.5,
        _sample(2.5),
        filter_ready=False,
        filter_stage="waiting_dvl_lock",
    )
    assert not dropped.nav_ok and not dropped.latched
    settling = sup.tick(3.0, _sample(3.0), filter_ready=True)
    assert settling.nav_ok and settling.reason == "settle"
    recovered = sup.tick(5.0, _sample(5.0), filter_ready=True)
    assert recovered.nav_ok and recovered.reason == "ok" and not recovered.latched


def test_hard_fault_stays_latched_across_ready_drop():
    cfg = NavIntegrityConfig(settle_s=0.0, latch_fault=True, max_pose_jump_m=1.0)
    sup = NavIntegritySupervisor(cfg)
    assert sup.tick(0.0, _sample(0.0), filter_ready=True).nav_ok
    fault = sup.tick(0.1, _sample(0.1, x=5.0), filter_ready=True)
    assert not fault.nav_ok and fault.latched and "pose_jump" in fault.reason
    dropped = sup.tick(
        1.0,
        _sample(1.0, x=5.0),
        filter_ready=False,
        filter_stage="waiting_dvl_lock",
    )
    assert not dropped.nav_ok and dropped.latched
    still = sup.tick(2.0, _sample(2.0, x=5.0), filter_ready=True)
    assert not still.nav_ok and still.latched


def test_waiting_odom_fail_closed_during_settle():
    cfg = NavIntegrityConfig(settle_s=2.0, latch_fault=False)
    sup = NavIntegritySupervisor(cfg)
    st = sup.tick(0.0, None, filter_ready=True)
    assert not st.nav_ok
    assert st.reason == "waiting_odom"
