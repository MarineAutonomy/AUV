"""Unit tests for filter readiness aggregator (no ROS)."""
from __future__ import annotations

from navigation.filter_ready import (
    FilterReadyConfig,
    FilterReadyFlags,
    dvl_lock_fresh,
    evaluate_filter_ready,
)


def test_not_ready_until_all_stages():
    flags, status = evaluate_filter_ready(
        imu_init=True,
        gyro_bias=True,
        last_dvl_lock_t=1.0,
        dr_handshake=False,
        depth_seed=True,
        now=1.5,
        cfg=FilterReadyConfig(dvl_lock_timeout_s=2.0),
    )
    assert not flags.ready
    assert flags.waiting_stage() == "waiting_dr_handshake"
    assert "dr_handshake=false" in status
    assert "ready=false" in status


def test_ready_when_all_true():
    flags, status = evaluate_filter_ready(
        imu_init=True,
        gyro_bias=True,
        last_dvl_lock_t=10.0,
        dr_handshake=True,
        depth_seed=True,
        now=10.5,
        cfg=FilterReadyConfig(dvl_lock_timeout_s=2.0),
    )
    assert flags.ready
    assert flags.waiting_stage() == "ready"
    assert "ready=true" in status


def test_dvl_lock_expires():
    cfg = FilterReadyConfig(dvl_lock_timeout_s=2.0)
    assert dvl_lock_fresh(5.0, 4.0, cfg.dvl_lock_timeout_s)
    assert not dvl_lock_fresh(7.0, 4.0, cfg.dvl_lock_timeout_s)
    flags, _ = evaluate_filter_ready(
        imu_init=True,
        gyro_bias=True,
        last_dvl_lock_t=4.0,
        dr_handshake=True,
        depth_seed=True,
        now=7.0,
        cfg=cfg,
    )
    assert not flags.ready
    assert flags.waiting_stage() == "waiting_dvl_lock"


def test_stage_order():
    f = FilterReadyFlags()
    assert f.waiting_stage() == "waiting_imu_init"
    f.imu_init = True
    assert f.waiting_stage() == "waiting_gyro_bias"
    f.gyro_bias = True
    assert f.waiting_stage() == "waiting_dvl_lock"
    f.dvl_lock = True
    assert f.waiting_stage() == "waiting_dr_handshake"
    f.dr_handshake = True
    assert f.waiting_stage() == "waiting_depth_seed"
    f.depth_seed = True
    assert f.waiting_stage() == "ready"
