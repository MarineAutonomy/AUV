"""Deep offline simulations: moving-vehicle Ping360 unwarp, pose slop, fusion edge cases,
filter-ready → integrity → control gate policy.
"""
from __future__ import annotations

import math
from typing import List, Tuple

import numpy as np
import pytest

from auv_perception.agnostic import AgnosticConfig, detect_agnostic_targets_rgb8
from auv_perception.frontscan import FrontScanConfig, FrontScanFeatures, FrontScanProcessor
from auv_perception.ping360 import Ping360Config, Ping360WorldCloud, SonarCluster
from auv_perception.pose_sync import (
    PoseHistoryBuffer,
    SensorExtrinsics,
    TimedPose,
    sensor_origin_ned,
    wrap_to_pi,
)
from auv_perception.vision import CameraConfig, CameraIntrinsics, CameraProjector, Detection2D
from auv_perception.world_tracker import WorldObjectTracker, WorldTrackerConfig

# Navigation / integrity libs (no ROS)
from navigation.filter_ready import FilterReadyConfig, evaluate_filter_ready
from auv_nav_integrity.supervisor import NavIntegrityConfig, NavIntegritySupervisor, OdomSample


def _synth_echo(
    pose: TimedPose,
    cfg: Ping360Config,
    beam_angle_rad: float,
    targets_ne: List[Tuple[float, float, float]],
    max_range_m: float = 10.0,
    num_samples: int = 400,
) -> List[int]:
    intensities = [30] * num_samples
    ox, oy, _ = sensor_origin_ned(pose, cfg.extrinsics)
    bearing_b = cfg.angle_sign * beam_angle_rad
    beam_ned = wrap_to_pi(pose.yaw + math.radians(cfg.extrinsics.yaw_deg) + bearing_b)
    half_beam = math.radians(1.8)
    for tn, te, rad in targets_ne:
        dn, de = tn - ox, te - oy
        dist = math.hypot(dn, de)
        ang_err = abs(wrap_to_pi(math.atan2(de, dn) - beam_ned))
        span = half_beam + math.atan2(rad, max(0.3, dist))
        if ang_err <= span and dist < max_range_m:
            idx_c = int(round((dist / max_range_m) * num_samples)) - 1
            for k in range(max(0, idx_c - 2), min(num_samples, idx_c + 3)):
                val = int(min(250.0, 235.0 * (1.0 - 0.5 * (ang_err / max(span, 1e-4)))))
                if val > intensities[k]:
                    intensities[k] = val
    return intensities


def _project_pt(pose, cam_cfg, pt_ned, img_w=640, img_h=480):
    from auv_perception.pose_sync import mat_t_vec, rot_zyx

    origin = sensor_origin_ned(pose, cam_cfg.extrinsics)
    rel_w = (pt_ned[0] - origin[0], pt_ned[1] - origin[1], pt_ned[2] - origin[2])
    rel_b = mat_t_vec(rot_zyx(pose.roll, pose.pitch, pose.yaw), rel_w)
    p_s = mat_t_vec(cam_cfg.extrinsics.rotation_body_from_sensor(), rel_b)
    assert p_s[0] > 0.1
    fx, fy, cx, cy = cam_cfg.intrinsics.scaled_to(img_w, img_h)
    return cx + fx * (p_s[1] / p_s[0]), cy + fy * (p_s[2] / p_s[0])


def _odom(t, x=0.0, y=0.0, z=1.0, yaw=0.0, **kw) -> OdomSample:
    return OdomSample(
        t=t,
        x=x,
        y=y,
        z=z,
        roll=kw.get("roll", 0.0),
        pitch=kw.get("pitch", 0.0),
        yaw=yaw,
        vx=kw.get("vx", 0.0),
        vy=kw.get("vy", 0.0),
        vz=kw.get("vz", 0.0),
        wx=kw.get("wx", 0.0),
        wy=kw.get("wy", 0.0),
        wz=kw.get("wz", 0.0),
    )


# ── Control gate policy (mirrors controller_pid_node) ─────────────────────────


def control_gate(nav_ok_seen: bool, nav_ok: bool, safety_seen: bool, safety_ok: bool) -> str:
    """Return 'neutral' | 'safety-hold' | 'normal' matching 3D controller policy."""
    if nav_ok_seen and not nav_ok:
        return "neutral"
    if safety_seen and not safety_ok:
        return "safety-hold"
    return "normal"


# ── Ping360 + moving vehicle ──────────────────────────────────────────────────


def test_ping360_clusters_world_fixed_while_vehicle_translates_and_yaws():
    """Fixed world posts must stay near true NED while AUV moves (motion unwarp)."""
    buf = PoseHistoryBuffer(max_slop_s=0.35)
    cfg = Ping360Config(
        extrinsics=SensorExtrinsics(dx=0.25, dz=-0.15, yaw_deg=180.0),
        min_cluster_hits=3,
        cluster_radius_m=0.35,
    )
    cloud = Ping360WorldCloud(cfg)
    posts = [(6.0, 0.0, 0.10)]  # one post ahead in NED
    t0 = 10.0
    for k in range(120):
        t = t0 + 0.025 * k
        # Surge + yaw during sweep
        buf.push(
            TimedPose(
                t=t,
                x=0.15 * (t - t0),
                y=0.05 * math.sin(0.4 * (t - t0)),
                z=1.0,
                roll=0.0,
                pitch=0.0,
                yaw=math.radians(10.0 * math.sin(0.3 * (t - t0))),
            )
        )
    # Forward sector centered like angle_center=180 → head angles around π
    for k in range(100):
        t_p = t0 + 0.02 * k
        ang = math.pi + math.radians(-50.0 + 100.0 * k / 99.0)
        p = buf.at(t_p)
        assert p is not None
        cloud.ingest_echo(t_p, ang, 10.0, _synth_echo(p, cfg, ang, posts), buf)

    clusters = cloud.extract_clusters()
    assert clusters, "expected at least one cluster from fixed post"
    best = min(clusters, key=lambda c: math.hypot(c.n - 6.0, c.e - 0.0))
    assert abs(best.n - 6.0) < 0.25
    assert abs(best.e - 0.0) < 0.25


def test_ping360_drops_echo_when_pose_outside_slop():
    buf = PoseHistoryBuffer(max_slop_s=0.35)
    cfg = Ping360Config(extrinsics=SensorExtrinsics(dx=0.25, yaw_deg=180.0), min_cluster_hits=1)
    cloud = Ping360WorldCloud(cfg)
    buf.push(TimedPose(5.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0))
    # Echo stamped 2s later — outside 0.35s slop
    before = len(cloud._points) if hasattr(cloud, "_points") else None
    added = cloud.ingest_echo(7.0, math.pi, 8.0, [200] * 100 + [30] * 300, buf)
    assert added == 0
    assert cloud.extract_clusters() == []


def test_ping360_yaw_deg_flips_forward_beam_between_north_and_south():
    """Cable-aft mount needs yaw_deg=180 so head angle π maps to +N (forward)."""
    from auv_perception.pose_sync import sensor_ray_to_ned

    pose = TimedPose(1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
    bearing_s = math.pi  # cable-opposite side of head
    dir_good = sensor_ray_to_ned(
        pose, SensorExtrinsics(dx=0.25, yaw_deg=180.0), (math.cos(bearing_s), math.sin(bearing_s), 0.0)
    )[1]
    dir_bad = sensor_ray_to_ned(
        pose, SensorExtrinsics(dx=0.25, yaw_deg=0.0), (math.cos(bearing_s), math.sin(bearing_s), 0.0)
    )[1]
    assert dir_good[0] > 0.9  # forward / +N
    assert dir_bad[0] < -0.9  # aft / -N if misconfigured


def test_forward_sector_pi_covers_north_not_south_with_yaw180():
    buf = PoseHistoryBuffer()
    cfg = Ping360Config(
        extrinsics=SensorExtrinsics(dx=0.25, yaw_deg=180.0),
        min_cluster_hits=2,
    )
    cloud = Ping360WorldCloud(cfg)
    # Target only north (+N); south target should not appear in forward π±40° sweep
    north = [(4.5, 0.0, 0.1)]
    south = [(-4.5, 0.0, 0.1)]
    for k in range(50):
        t = 2.0 + 0.02 * k
        buf.push(TimedPose(t, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0))
        ang = math.pi + math.radians(-40 + 80 * k / 49.0)
        p = buf.at(t)
        cloud.ingest_echo(t, ang, 8.0, _synth_echo(p, cfg, ang, north + south), buf)
    cls = cloud.extract_clusters()
    assert any(c.n > 2.0 for c in cls)
    assert not any(c.n < -2.0 for c in cls)


# ── Fusion edge cases ─────────────────────────────────────────────────────────


def test_agnostic_does_not_associate_across_large_bearing_error():
    tracker = WorldObjectTracker(WorldTrackerConfig(camera_bearing_gate_deg=16.0))
    tracker.update_sonar_clusters(
        1.0,
        [SonarCluster(n=5.0, e=0.0, d=1.0, radius_m=0.15, hits=4, mean_intensity=200.0, weight=50.0)],
    )
    buf = PoseHistoryBuffer()
    buf.push(TimedPose(1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0))
    cam = CameraProjector(
        CameraConfig(
            extrinsics=SensorExtrinsics(dx=0.35, dz=0.05),
            intrinsics=CameraIntrinsics(640, 480, 560.0, 560.0),
        )
    )
    # Detection far to starboard → large bearing error vs track at e=0
    det = Detection2D(
        stamp=1.0,
        class_id=0,
        u_center_px=620.0,
        v_center_px=240.0,
        width_px=40.0,
        height_px=40.0,
        confidence=0.8,
        image_width=640,
        image_height=480,
    )
    ray = cam.project(det, buf)
    assert ray is not None
    before = tracker.tracks[0].camera_hits
    out = tracker.update_camera_ray(ray, cam)
    # Should not stick to the on-axis sonar track (or seed without range)
    if out is not None and out.track_id == tracker.tracks[0].track_id:
        assert tracker.tracks[0].camera_hits == before  # no update
    else:
        assert tracker.tracks[0].camera_hits == before


def test_frontscan_ignores_off_beam_track():
    tracker = WorldObjectTracker()
    tracker.update_sonar_clusters(
        1.0,
        [SonarCluster(n=5.0, e=2.5, d=1.0, radius_m=0.15, hits=4, mean_intensity=200.0, weight=50.0)],
    )
    pose = TimedPose(1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)  # beam along +N
    feat = FrontScanFeatures(1.0, 5.0, 5.0, 20.0, -45.0, False)
    assert tracker.update_frontscan(feat, pose, SensorExtrinsics(dx=0.35)) is None
    assert tracker.tracks[0].frontscan_hits == 0


def test_yolo_promotes_unknown_after_agnostic_confirmed():
    tracker = WorldObjectTracker(WorldTrackerConfig(known_class_widths_m={2: 0.3}))
    tracker.update_sonar_clusters(
        1.0,
        [SonarCluster(n=4.8, e=0.0, d=1.0, radius_m=0.15, hits=5, mean_intensity=200.0, weight=80.0)],
    )
    assert tracker.tracks[0].class_id == 0
    buf = PoseHistoryBuffer()
    for t in (1.0, 1.1, 1.2):
        buf.push(TimedPose(t, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0))
    cam = CameraProjector(
        CameraConfig(
            extrinsics=SensorExtrinsics(dx=0.35, dz=0.05),
            intrinsics=CameraIntrinsics(640, 480, 560.0, 560.0),
        )
    )
    # Agnostic confirm
    det0 = Detection2D(1.05, 0, 320.0, 250.0, 50.0, 50.0, 0.7, image_width=640, image_height=480)
    tracker.update_camera_ray(cam.project(det0, buf), cam)
    assert tracker.tracks[0].class_id == 0
    # YOLO class 2 on same bearing
    det2 = Detection2D(1.15, 2, 320.0, 250.0, 50.0, 50.0, 0.95, image_width=640, image_height=480)
    tracker.update_camera_ray(cam.project(det2, buf), cam)
    assert tracker.tracks[0].class_id == 2


def test_moving_vehicle_full_fusion_pipeline_sim():
    """Translate while scanning; fuse agnostic cam + frontscan; track stays near world object."""
    buf = PoseHistoryBuffer()
    cfg = Ping360Config(
        extrinsics=SensorExtrinsics(dx=0.25, yaw_deg=180.0),
        min_cluster_hits=3,
    )
    cloud = Ping360WorldCloud(cfg)
    true_obj = (5.5, 0.3, 1.1)
    posts = [(true_obj[0], true_obj[1], 0.1)]
    tracker = WorldObjectTracker(WorldTrackerConfig(nominal_depth_m=1.0))
    cam_cfg = CameraConfig(
        extrinsics=SensorExtrinsics(dx=0.35, dz=0.05),
        intrinsics=CameraIntrinsics(640, 480, 560.0, 560.0),
    )
    proj = CameraProjector(cam_cfg)

    for k in range(80):
        t = 40.0 + 0.03 * k
        buf.push(
            TimedPose(
                t=t,
                x=0.08 * (t - 40.0),
                y=0.0,
                z=1.0,
                roll=0.0,
                pitch=0.0,
                yaw=math.radians(5.0),
            )
        )
        ang = math.pi + math.radians(-45 + 90 * (k % 40) / 39.0)
        p = buf.at(t)
        cloud.ingest_echo(t, ang, 10.0, _synth_echo(p, cfg, ang, posts), buf)

    clusters = cloud.extract_clusters()
    assert clusters
    tracker.update_sonar_clusters(42.0, clusters)
    assert any(tr.class_id == 0 for tr in tracker.tracks)

    # Image blob at projected location from latest pose
    p = buf.latest
    assert p is not None
    u, v = _project_pt(p, cam_cfg, true_obj)
    img = np.full((480, 640, 3), (40, 85, 105), dtype=np.uint8)
    ui, vi = int(round(u)), int(round(v))
    img[max(0, vi - 30) : min(480, vi + 30), max(0, ui - 25) : min(640, ui + 25)] = (10, 15, 20)
    dets = detect_agnostic_targets_rgb8(
        img.tobytes(),
        640,
        480,
        stamp=p.t,
        cfg=AgnosticConfig(min_area_px=150, contrast_thresh=15.0),
        backend="numpy",
    )
    assert dets
    ray = proj.project(dets[0], buf)
    assert ray is not None
    tracker.update_camera_ray(ray, proj)

    # FrontScan along heading
    fs = FrontScanProcessor(FrontScanConfig())
    yaw = p.yaw
    true_r = math.hypot(
        true_obj[0] - (p.x + 0.35 * math.cos(yaw)),
        true_obj[1] - (p.y + 0.35 * math.sin(yaw)),
    )
    prof = [-45.0] * 500
    bi = max(0, min(499, int(round((true_r / 5.0) * 500))))
    prof[bi] = -10.0
    feat = fs.process_profile(p.t, 0, 5000, prof)
    assert feat is not None
    tracker.update_frontscan(feat, p, SensorExtrinsics(dx=0.35))

    tr = tracker.best_track(class_id=0)
    assert tr is not None
    assert tr.sonar_hits >= 1 and tr.camera_hits >= 1
    assert math.hypot(tr.n - true_obj[0], tr.e - true_obj[1]) < 0.6


# ── Filter ready → integrity → control ────────────────────────────────────────


def test_chain_filter_ready_integrity_control_gates():
    # Not ready → integrity waiting → control should stay neutral only after nav_ok seen false
    flags, _ = evaluate_filter_ready(
        imu_init=True,
        gyro_bias=True,
        last_dvl_lock_t=None,
        dr_handshake=False,
        depth_seed=False,
        now=1.0,
        cfg=FilterReadyConfig(),
    )
    assert not flags.ready
    stage = flags.waiting_stage()

    integ = NavIntegritySupervisor(NavIntegrityConfig(settle_s=0.0, latch_fault=True))
    st = integ.tick(1.0, _odom(1.0), filter_ready=False, filter_stage=stage)
    assert not st.nav_ok
    assert control_gate(True, st.nav_ok, True, True) == "neutral"

    # Ready + good odom → nav_ok → normal
    flags2, _ = evaluate_filter_ready(
        imu_init=True,
        gyro_bias=True,
        last_dvl_lock_t=10.0,
        dr_handshake=True,
        depth_seed=True,
        now=10.5,
        cfg=FilterReadyConfig(dvl_lock_timeout_s=2.0),
    )
    assert flags2.ready
    integ2 = NavIntegritySupervisor(NavIntegrityConfig(settle_s=0.0, latch_fault=True))
    st2 = integ2.tick(10.5, _odom(10.5, x=0.1), filter_ready=True, filter_stage="ready")
    assert st2.nav_ok
    assert control_gate(True, True, True, True) == "normal"

    # Safety trip while nav ok → XY hold (not full neutral)
    assert control_gate(True, True, True, False) == "safety-hold"

    # Nav fault dominates safety
    assert control_gate(True, False, True, False) == "neutral"


def test_dvl_lock_expiry_drops_ready_and_latches_integrity():
    cfg = FilterReadyConfig(dvl_lock_timeout_s=2.0)
    flags, _ = evaluate_filter_ready(
        imu_init=True,
        gyro_bias=True,
        last_dvl_lock_t=1.0,
        dr_handshake=True,
        depth_seed=True,
        now=1.5,
        cfg=cfg,
    )
    assert flags.ready
    integ = NavIntegritySupervisor(
        NavIntegrityConfig(settle_s=0.0, latch_fault=True, fault_on_ready_drop=True)
    )
    assert integ.tick(1.5, _odom(1.5), filter_ready=True).nav_ok
    # Lock expires
    flags2, _ = evaluate_filter_ready(
        imu_init=True,
        gyro_bias=True,
        last_dvl_lock_t=1.0,
        dr_handshake=True,
        depth_seed=True,
        now=4.0,
        cfg=cfg,
    )
    assert not flags2.ready
    st = integ.tick(
        4.0, _odom(4.0), filter_ready=False, filter_stage=flags2.waiting_stage()
    )
    assert not st.nav_ok and st.latched
    assert control_gate(True, False, True, True) == "neutral"


def test_integrity_pose_jump_after_ready_neutrals_control():
    integ = NavIntegritySupervisor(
        NavIntegrityConfig(settle_s=0.0, max_pose_jump_m=1.0, latch_fault=True)
    )
    assert integ.tick(0.0, _odom(0.0, x=0.0), filter_ready=True).nav_ok
    st = integ.tick(0.1, _odom(0.1, x=5.0), filter_ready=True)
    assert not st.nav_ok and "pose_jump" in st.reason
    assert control_gate(True, False, True, True) == "neutral"


def test_pose_buffer_interpolates_during_motion_for_echo_stamp():
    buf = PoseHistoryBuffer(max_slop_s=0.35)
    buf.push(TimedPose(1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0))
    buf.push(TimedPose(2.0, 2.0, 0.0, 1.0, 0.0, 0.0, math.radians(20.0)))
    mid = buf.at(1.5)
    assert mid is not None
    assert abs(mid.x - 1.0) < 1e-6
    assert abs(math.degrees(mid.yaw) - 10.0) < 0.1
