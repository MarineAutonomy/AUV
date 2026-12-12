import math
from typing import List, Tuple

import numpy as np
import pytest

from auv_perception.frontscan import (
    FrontScanConfig,
    FrontScanFeatures,
    FrontScanProcessor,
    make_range_ray,
)
from auv_perception.ping360 import Ping360Config, Ping360WorldCloud, SonarCluster
from auv_perception.pose_sync import (
    PoseHistoryBuffer,
    SensorExtrinsics,
    TimedPose,
    mat_t_vec,
    rot_zyx,
    sensor_origin_ned,
    timed_pose_from_odometry,
    wrap_to_pi,
)
from auv_perception.vision import (
    opencv_available,
    CameraConfig,
    CameraIntrinsics,
    CameraProjector,
    Detection2D,
    HsvClassSpec,
    _label_components,
    detect_hsv_targets_rgb8,
)
from auv_perception.wire import (
    decode_detections_2d,
    decode_frontscan_features,
    decode_camera_rays,
    decode_range_ray,
    decode_sonar_clusters,
    decode_tracked_objects,
    encode_detections_2d,
    encode_frontscan_features,
    encode_camera_rays,
    encode_range_ray,
    encode_sonar_clusters,
    encode_tracked_objects,
)
from auv_perception.world_tracker import WorldObjectTracker, WorldTrackerConfig

BACKENDS = ["numpy"] + (["opencv"] if opencv_available() else [])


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


def _project_pt(
    pose: TimedPose,
    cam_cfg: CameraConfig,
    pt_ned: Tuple[float, float, float],
    img_w: int = 640,
    img_h: int = 480,
) -> Tuple[float, float]:
    origin = sensor_origin_ned(pose, cam_cfg.extrinsics)
    rel_w = (pt_ned[0] - origin[0], pt_ned[1] - origin[1], pt_ned[2] - origin[2])
    rel_b = mat_t_vec(rot_zyx(pose.roll, pose.pitch, pose.yaw), rel_w)
    p_s = mat_t_vec(cam_cfg.extrinsics.rotation_body_from_sensor(), rel_b)
    assert p_s[0] > 0.1
    fx, fy, cx, cy = cam_cfg.intrinsics.scaled_to(img_w, img_h)
    return cx + fx * (p_s[1] / p_s[0]), cy + fy * (p_s[2] / p_s[0])


def test_pose_sync_wrapped_yaw_interpolation():
    buf = PoseHistoryBuffer()
    buf.push(TimedPose(10.0, 0.0, 0.0, 1.0, 0.0, 0.0, math.radians(176.0)))
    buf.push(TimedPose(11.0, 2.0, -1.0, 1.4, 0.0, 0.0, math.radians(-176.0)))
    mid = buf.at(10.5)
    assert mid is not None
    assert abs(mid.x - 1.0) < 1e-9
    assert abs(abs(math.degrees(mid.yaw)) - 180.0) < 1e-6


def test_ping360_motion_unwarp_clusters_and_wall_rejection():
    buf = PoseHistoryBuffer()
    cfg = Ping360Config(extrinsics=SensorExtrinsics(dx=0.25, dz=-0.15, yaw_deg=180.0), min_cluster_hits=3)
    cloud = Ping360WorldCloud(cfg)

    posts = [(6.0, -0.35, 0.08), (6.0, 1.15, 0.08)]
    t0 = 50.0
    for k in range(96):
        t = t0 + 0.025 * k
        buf.push(
            TimedPose(
                t=t,
                x=0.20 * (t - t0),
                y=-0.15 * (t - t0),
                z=1.0,
                roll=math.radians(2.0),
                pitch=math.radians(-3.0),
                yaw=math.radians(22.0 - 20.0 * (t - t0)),
            )
        )

    for k in range(91):
        t_p = t0 + 0.022 * k
        ang = math.pi + math.radians(-45.0 + 90.0 * k / 90.0)  # sweep the FRONT (raw 200 grad +/-45)
        p_true = buf.at(t_p)
        assert p_true is not None
        cloud.ingest_echo(t_p, ang, 10.0, _synth_echo(p_true, cfg, ang, posts), buf)

    clusters = cloud.extract_clusters()
    assert len(clusters) == 2
    ns = sorted(c.n for c in clusters)
    es = sorted(c.e for c in clusters)
    assert all(abs(n - 6.0) < 0.12 for n in ns)
    assert abs(es[0] - (-0.35)) < 0.12 and abs(es[1] - 1.15) < 0.12

    # A solid wall must not split into two well-separated post-like clusters:
    cloud.clear()
    p_static = TimedPose(90.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
    buf.push(p_static)
    buf.push(TimedPose(93.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0))
    wall = [(4.5, -0.75 + 0.15 * i, 0.09) for i in range(11)]
    for k in range(81):
        t_p = 90.0 + 0.02 * k
        ang = math.pi + math.radians(-35.0 + 70.0 * k / 80.0)  # FRONT sweep
        cloud.ingest_echo(t_p, ang, 8.0, _synth_echo(p_static, cfg, ang, wall, 8.0), buf)
    wall_clusters = cloud.extract_clusters()
    assert len(wall_clusters) >= 3  # dense wall: many adjacent clusters, no empty gap


@pytest.mark.parametrize("backend", BACKENDS)
def test_hsv_detector_single_buoy_and_two_post_gate(backend):
    w, h = 320, 240
    img = np.zeros((h, w, 3), dtype=np.uint8)
    img[:, :] = (10, 45, 70)  # blue-green pool background
    # Two orange vertical posts at x=90..104 and x=210..224:
    img[50:190, 90:104] = (240, 110, 15)
    img[50:190, 210:224] = (240, 110, 15)
    # One red buoy at (160, 120):
    img[108:132, 148:172] = (230, 20, 25)

    specs = [
        HsvClassSpec(class_id=1, hue_min_deg=15.0, hue_max_deg=38.0, pair_posts_mode=True),
        HsvClassSpec(class_id=2, hue_min_deg=345.0, hue_max_deg=12.0, pair_posts_mode=False),
    ]
    dets = detect_hsv_targets_rgb8(img.tobytes(), w, h, stamp=5.0, specs=specs, downsample=2, backend=backend)
    by_cls = {d.class_id: d for d in dets}
    assert 1 in by_cls and 2 in by_cls
    gate_d = by_cls[1]
    assert gate_d.u_left_px is not None and gate_d.u_right_px is not None
    assert abs(gate_d.u_left_px - 97.0) < 4.0
    assert abs(gate_d.u_right_px - 217.0) < 4.0
    buoy_d = by_cls[2]
    assert abs(buoy_d.u_center_px - 160.0) < 3.0
    assert abs(buoy_d.v_center_px - 120.0) < 3.0


def test_general_world_object_tracker_fuses_sonar_camera_800x600_and_frontscan():
    buf = PoseHistoryBuffer()
    cam_cfg = CameraConfig(
        extrinsics=SensorExtrinsics(dx=0.35, dz=0.05),
        intrinsics=CameraIntrinsics(calib_width=640, calib_height=480, fx=560.0, fy=560.0),
    )
    proj = CameraProjector(cam_cfg)
    fs_proc = FrontScanProcessor(FrontScanConfig())
    tracker = WorldObjectTracker(
        WorldTrackerConfig(nominal_depth_m=0.80, known_class_widths_m={2: 0.30})
    )

    # True spherical buoy (diameter 0.30 m, class_id=2) at (N=4.80, E=-0.35, D=1.55):
    true_buoy = (4.80, -0.35, 1.55)
    for k in range(30):
        t = 20.0 + 0.05 * k
        buf.push(
            TimedPose(
                t=t,
                x=1.0,
                y=0.0,
                z=1.0,
                roll=math.radians(-4.0),
                pitch=math.radians(5.0),
                yaw=math.radians(-5.0),
            )
        )

    # 1. Unclassified Ping360 cluster with +0.20 m range bias & unknown depth:
    tracker.update_sonar_clusters(
        20.1,
        [
            SonarCluster(
                n=5.00, e=-0.50, d=0.85, radius_m=0.14, hits=6, mean_intensity=210.0, weight=200.0
            )
        ],
    )
    assert tracker.tracks[0].class_id == 0

    # 2. Delayed 800x600 camera detections (automatic intrinsic scaling from 640x480!):
    for step_i in range(6):
        t_shutter = 20.2 + 0.12 * step_i
        p_s = buf.at(t_shutter)
        assert p_s is not None
        u_c, v_c = _project_pt(p_s, cam_cfg, true_buoy, img_w=800, img_h=600)
        u_l, _ = _project_pt(
            p_s, cam_cfg, (true_buoy[0], true_buoy[1] - 0.15, true_buoy[2]), 800, 600
        )
        u_r, _ = _project_pt(
            p_s, cam_cfg, (true_buoy[0], true_buoy[1] + 0.15, true_buoy[2]), 800, 600
        )
        det = Detection2D(
            stamp=t_shutter,
            class_id=2,
            u_center_px=u_c,
            v_center_px=v_c,
            width_px=abs(u_r - u_l),
            height_px=abs(u_r - u_l),
            confidence=0.95,
            image_width=800,
            image_height=600,
        )
        ray = proj.project(det, buf)
        assert ray is not None and ray.unclipped_width
        tracker.update_camera_ray(ray, proj)

    # 3. Aim nose directly at buoy and fuse Frontscan radial range:
    aim_yaw = math.atan2(true_buoy[1] - 1.0, true_buoy[0] - 1.0)
    p_aim = TimedPose(21.1, 1.0, 0.0, 1.55, 0.0, 0.0, aim_yaw)
    true_fs_r = math.hypot(
        true_buoy[0] - (1.0 + 0.35 * math.cos(aim_yaw)), true_buoy[1] - 0.35 * math.sin(aim_yaw)
    )
    prof = [-45.0] * 500
    bin_idx = int(round((true_fs_r / 5.0) * 500))
    prof[bin_idx] = -12.0
    feat = fs_proc.process_profile(21.1, 0, 5000, prof)
    assert feat is not None
    tracker.update_frontscan(feat, p_aim, SensorExtrinsics(dx=0.35))

    tr = tracker.best_track(class_id=2)
    assert tr is not None
    assert tr.class_id == 2  # promoted from unclassified sonar (0) -> class 2!
    assert abs(tr.n - true_buoy[0]) < 0.08
    assert abs(tr.e - true_buoy[1]) < 0.05
    assert abs(tr.d - true_buoy[2]) < 0.06


def test_frontscan_refines_track_closest_to_beam_axis():
    """Two tracks inside the 4.5 deg half-beam: the range goes to the one on the axis."""
    def cl(n, e):
        return SonarCluster(n=n, e=e, d=1.0, radius_m=0.15, hits=6, mean_intensity=200.0, weight=50.0)

    tracker = WorldObjectTracker(WorldTrackerConfig(association_gate_m=0.3))
    tracker.update_sonar_clusters(10.0, [cl(5.0, 0.30), cl(5.2, 0.0)])  # off-axis listed first
    off_axis, on_axis = tracker.tracks
    pose = TimedPose(10.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
    feat = FrontScanFeatures(10.0, 5.0, 5.0, 20.0, -45.0, False)
    assert tracker.update_frontscan(feat, pose) is on_axis
    assert on_axis.frontscan_hits == 1 and off_axis.frontscan_hits == 0
    assert on_axis.n < 5.2


def test_timed_pose_from_odometry_reads_ned_pose_and_stamp():
    from types import SimpleNamespace as NS

    yaw = math.radians(30.0)
    msg = NS(
        header=NS(stamp=NS(sec=12, nanosec=500_000_000)),
        pose=NS(pose=NS(
            position=NS(x=1.0, y=-2.0, z=0.8),
            orientation=NS(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)),
        )),
    )
    p = timed_pose_from_odometry(msg, fallback_t=99.0)
    assert abs(p.t - 12.5) < 1e-9 and (p.x, p.y, p.z) == (1.0, -2.0, 0.8)
    assert abs(p.yaw - yaw) < 1e-9 and abs(p.roll) < 1e-12 and abs(p.pitch) < 1e-12
    msg.header.stamp = NS(sec=0, nanosec=0)
    assert timed_pose_from_odometry(msg, fallback_t=99.0).t == 99.0


def test_wire_codecs_round_trip():
    from auv_perception.world_tracker import TrackedObject

    t_cl, cl_out = decode_sonar_clusters(
        encode_sonar_clusters(
            12.5, [SonarCluster(4.1, -0.3, 1.0, 0.12, 5, 205.0, 180.0)]
        )
    )
    assert abs(t_cl - 12.5) < 1e-6 and len(cl_out) == 1 and cl_out[0].hits == 5

    fs_in = FrontScanFeatures(12.6, 2.4, 2.45, 18.5, -44.0, False)
    fs_out = decode_frontscan_features(encode_frontscan_features(fs_in))
    assert fs_out is not None and abs(fs_out.strongest_range_m - 2.45) < 1e-6

    dets_out = decode_detections_2d(
        encode_detections_2d(
            12.7,
            800,
            600,
            [Detection2D(12.7, 1, 400.0, 300.0, 120.0, 90.0, 0.9, 340.0, 460.0, 800, 600)],
        )
    )
    assert len(dets_out) == 1 and dets_out[0].image_width == 800

    t_tr, tr_out = decode_tracked_objects(
        encode_tracked_objects(
            12.8, [TrackedObject(3, 2, 5.0, 0.4, 1.3, 0.05, -0.02, 0.15, 0.88)]
        )
    )
    assert abs(t_tr - 12.8) < 1e-6 and tr_out[0].track_id == 3 and tr_out[0].class_id == 2

    from auv_perception.vision import CameraWorldRay

    ray = CameraWorldRay(
        t=13.0,
        class_id=1,
        origin_ned=(1.0, 0.1, 1.05),
        dir_ned=(0.98, 0.1, 0.17),
        bearing_ned=0.10,
        vertical_slope=0.17,
        unclipped_width=True,
        subtended_width_rad=0.25,
        confidence=0.9,
    )
    rays_out = decode_camera_rays(encode_camera_rays(13.0, [ray]))
    assert len(rays_out) == 1 and rays_out[0].class_id == 1
    assert rays_out[0].unclipped_width and abs(rays_out[0].subtended_width_rad - 0.25) < 1e-9

    rr_in = make_range_ray(
        FrontScanFeatures(13.1, 2.4, 2.45, 18.5, -44.0, False),
        TimedPose(13.1, 1.0, 0.0, 1.0, 0.0, 0.0, math.radians(90.0)),
        SensorExtrinsics(dx=0.35),
    )
    rr_out = decode_range_ray(encode_range_ray(rr_in))
    assert rr_out is not None and abs(rr_out.strongest_range_m - 2.45) < 1e-9
    # Beam points East (yaw 90 deg) and starts 0.35 m ahead of the vehicle:
    assert abs(rr_out.dir_ned[1] - 1.0) < 1e-9 and abs(rr_out.origin_ned[1] - 0.35) < 1e-9


def test_world_tracker_late_measurement_does_not_rewind_clock():
    """Sonar clusters carry capture times that can be seconds old. A late stamp must not move
    the tracker clock backwards, or the next update re-integrates velocity over the lag."""
    def cl(n):
        return SonarCluster(n=n, e=0.0, d=1.0, radius_m=0.15, hits=6, mean_intensity=200.0, weight=50.0)

    on_time = WorldObjectTracker(WorldTrackerConfig())
    with_late = WorldObjectTracker(WorldTrackerConfig())
    for k in range(6):  # target moving north at 0.5 m/s, updates every 0.2 s
        t = 100.0 + 0.2 * k
        on_time.update_sonar_clusters(t, [cl(5.0 + 0.1 * k)])
        with_late.update_sonar_clusters(t, [cl(5.0 + 0.1 * k)])
    # One stale measurement stamped 2.6 s ago, at the track's current position.
    with_late.update_sonar_clusters(100.2, [cl(5.5)])
    a = on_time.step_time(101.25)[0]
    b = with_late.step_time(101.25)[0]
    assert abs(a.n - b.n) < 0.05, (a.n, b.n)


def test_ping360_gui_range_max_above_max_range_keeps_true_metric_scale():
    """If GUI launches Ping360 with range_max=20m (> cfg.max_range_m=12m), bin_m must use
    20m/1200 rather than 12m/1200, or every target shrinks to 0.6x its real range."""
    buf = PoseHistoryBuffer()
    buf.push(TimedPose(10.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0))
    buf.push(TimedPose(12.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0))
    cfg = Ping360Config(extrinsics=SensorExtrinsics(), max_range_m=12.0, min_cluster_hits=3)
    cloud = Ping360WorldCloud(cfg)

    for k in range(5):
        t = 10.1 + 0.12 * k
        ang = math.radians(-2.0 + 1.0 * k)
        # 1200 samples spanning 20 m: target at 6.0 m (idx ~ 359), far wall at 16.0 m (idx ~ 959)
        intens = [20] * 1200
        for idx in range(357, 362):
            intens[idx] = 220
        for idx in range(957, 962):
            intens[idx] = 240
        cloud.ingest_echo(t, ang, range_max_m=20.0, intensities=intens, pose_buffer=buf, gain=1)

    clusters = cloud.extract_clusters()
    assert len(clusters) == 1
    assert abs(clusters[0].n - 6.0) < 0.15


def test_ping360_gui_gain_levels_and_pulse_dip_merging():
    buf = PoseHistoryBuffer()
    buf.push(TimedPose(20.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0))
    buf.push(TimedPose(25.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0))
    cloud = Ping360WorldCloud(Ping360Config(min_cluster_hits=3, max_peaks_per_beam=2))

    # GUI gain=0 (low): real post echo peaks at 115 over floor 15, plus 1-bin dip inside pulse,
    # plus a second target behind it at 7.5 m. Must NOT split first target into 2 peaks!
    for k in range(4):
        intens = [15] * 1200
        # Target 1 at 4.0 m (480) with intra-pulse dip at 480:
        for idx in (478, 479, 481, 482):
            intens[idx] = 115
        intens[480] = 40
        # Target 2 at 7.5 m (900):
        for idx in range(898, 903):
            intens[idx] = 110
        cloud.ingest_echo(20.1 + 0.13 * k, math.radians(-1.5 + k), 10.0, intens, buf, gain=0)

    clusters = cloud.extract_clusters()
    ns = sorted(c.n for c in clusters)
    assert len(ns) == 2 and abs(ns[0] - 4.0) < 0.15 and abs(ns[1] - 7.5) < 0.15

    # GUI gain=2 (high): noisy floor ~65 with 140 spikes must NOT pass high-gain threshold!
    cloud.clear()
    noisy = [65] * 1200
    for idx in range(150, 900, 40):
        noisy[idx] = 140
        noisy[idx + 1] = 140
    added = cloud.ingest_echo(21.0, 0.0, 10.0, noisy, buf, gain=2)
    assert added == 0


def test_ping360_coarse_angle_step_and_slow_sweep_clusters():
    """With 115200 baud (~8 Hz) and GUI angle_step=4 deg (~3.6 deg), two posts survive."""
    buf = PoseHistoryBuffer()
    buf.push(TimedPose(30.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0))
    buf.push(TimedPose(42.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0))
    cfg = Ping360Config(extrinsics=SensorExtrinsics(dx=0.25, dz=-0.15, yaw_deg=180.0), min_cluster_hits=3)
    cloud = Ping360WorldCloud(cfg)
    posts = [(6.0, -0.75, 0.25), (6.0, 0.75, 0.25)]
    # Forward and return sector sweep (+/- 60 deg at 4 deg step, ~0.13 s/ping = 7.8 s total):
    angles_deg = [-60.0 + 4.0 * k for k in range(31)] + [60.0 - 4.0 * k for k in range(31)]
    for k, ang_d in enumerate(angles_deg):
        t = 30.1 + 0.13 * k
        ang = math.pi + math.radians(ang_d)  # sweep the FRONT (angle 0 is aft)
        cloud.ingest_echo(t, ang, 10.0, _synth_echo(buf.at(t), cfg, ang, posts, 10.0, 1200), buf, gain=1)
    clusters = cloud.extract_clusters()
    assert len(clusters) == 2


def test_frontscan_emergency_debounce_and_scan_window_bounds():
    proc = FrontScanProcessor(FrontScanConfig(emergency_stop_m=0.40, emergency_confirm_pings=2))
    # 1. Single-bin glitch inside 0.40 m on one ping must NOT emergency stop:
    prof_glitch = [-55.0] * 600
    prof_glitch[45] = -10.0  # 0.379 m at 5 m / 600 bins
    f1 = proc.process_profile(1.0, 0, 5000, prof_glitch)
    assert f1 is not None and not f1.emergency_blocked
    assert abs(f1.scan_min_m - 0.35) < 1e-6 and abs(f1.scan_max_m - 5.0) < 1e-6

    # 2. Persistent multi-bin obstacle at 0.38 m over 2 pings DOES trigger emergency stop:
    prof_real = [-55.0] * 600
    prof_real[45] = -12.0
    prof_real[46] = -14.0
    f2 = proc.process_profile(1.04, 0, 5000, prof_real)
    f3 = proc.process_profile(1.08, 0, 5000, prof_real)
    assert f2 is not None and not f2.emergency_blocked
    assert f3 is not None and f3.emergency_blocked


@pytest.mark.parametrize("backend", BACKENDS)
def test_hsv_single_wide_close_post_does_not_fake_gate_pair(backend):
    w, h = 640, 480
    img = np.zeros((h, w, 3), dtype=np.uint8)
    img[:, :] = (10, 45, 70)
    # Single wide close orange post (36 px wide, NO middle gap!):
    img[80:400, 300:336] = (240, 120, 15)
    specs = [HsvClassSpec(class_id=1, hue_min_deg=14.0, hue_max_deg=36.0, pair_posts_mode=True)]
    dets = detect_hsv_targets_rgb8(img.tobytes(), w, h, stamp=5.0, specs=specs, downsample=2, backend=backend)
    assert len(dets) == 1
    assert dets[0].u_left_px is None and dets[0].u_right_px is None
    assert dets[0].confidence <= 0.30

    # Distant gate (~8 m away: only ~70 px tall = < 20% of 480 px image height) still splits!
    img_far = np.zeros((h, w, 3), dtype=np.uint8)
    img_far[:, :] = (10, 45, 70)
    img_far[200:270, 260:270] = (240, 120, 15)
    img_far[200:270, 370:380] = (240, 120, 15)
    dets_far = detect_hsv_targets_rgb8(
        img_far.tobytes(), w, h, stamp=6.0, specs=specs, downsample=2, backend=backend
    )
    assert len(dets_far) == 1
    assert dets_far[0].u_left_px is not None and dets_far[0].u_right_px is not None
    assert abs(dets_far[0].u_left_px - 264.0) < 4.0 and abs(dets_far[0].u_right_px - 374.0) < 4.0


# --- Same-colour objects must stay separate detections --------------------------------------

_WATER = (10, 45, 70)
_RED = (230, 20, 25)
_ORANGE = (240, 110, 15)
_RED_SPEC = HsvClassSpec(class_id=2, hue_min_deg=345.0, hue_max_deg=12.0, pair_posts_mode=False)
_GATE_SPEC = HsvClassSpec(class_id=1, hue_min_deg=14.0, hue_max_deg=36.0, pair_posts_mode=True)


def _scene(w=640, h=480):
    img = np.zeros((h, w, 3), dtype=np.uint8)
    img[:, :] = _WATER
    return img


def _disc(img, cu, cv, r, color):
    yy, xx = np.mgrid[0:img.shape[0], 0:img.shape[1]]
    img[(xx - cu) ** 2 + (yy - cv) ** 2 <= r * r] = color


def _detect(img, spec, backend, ds=2):
    h, w = img.shape[:2]
    return detect_hsv_targets_rgb8(
        img.tobytes(), w, h, stamp=1.0, specs=[spec], downsample=ds, backend=backend
    )


def test_label_components_matches_flood_fill_reference():
    from collections import deque

    def reference(m, conn8):
        h, w = m.shape
        lab = np.zeros((h, w), int)
        n = 0
        nb = [(dy, dx) for dy in (-1, 0, 1) for dx in (-1, 0, 1)
              if (dy or dx) and (conn8 or not (dy and dx))]
        for y in range(h):
            for x in range(w):
                if m[y, x] and not lab[y, x]:
                    n += 1
                    lab[y, x] = n
                    q = deque([(y, x)])
                    while q:
                        cy, cx = q.popleft()
                        for dy, dx in nb:
                            ny, nx = cy + dy, cx + dx
                            if 0 <= ny < h and 0 <= nx < w and m[ny, nx] and not lab[ny, nx]:
                                lab[ny, nx] = n
                                q.append((ny, nx))
        return lab, n

    rng = np.random.default_rng(7)
    for slack, conn8 in ((1, True), (0, False)):
        for _ in range(150):
            m = rng.random((int(rng.integers(3, 40)), int(rng.integers(3, 50)))) < rng.choice(
                [0.1, 0.3, 0.5, 0.7]
            )
            ref, n_ref = reference(m, conn8)
            mine, n = _label_components(m, slack=slack)
            assert n == n_ref
            # identical partition, labels may be numbered differently
            assert len(set(zip(ref.ravel().tolist(), mine.ravel().tolist()))) == n_ref + 1


@pytest.mark.parametrize("backend", BACKENDS)
def test_two_same_colour_buoys_are_two_detections_not_one_midpoint(backend):
    img = _scene()
    _disc(img, 160, 240, 18, _RED)
    _disc(img, 480, 250, 18, _RED)
    dets = _detect(img, _RED_SPEC, backend)
    assert len(dets) == 2
    us = sorted(d.u_center_px for d in dets)
    assert abs(us[0] - 160.0) < 3.0 and abs(us[1] - 480.0) < 3.0
    assert all(d.width_px < 50.0 for d in dets)  # each box wraps ONE buoy, not both
    assert not any(abs(d.u_center_px - 320.0) < 100.0 for d in dets)  # nothing at the midpoint


@pytest.mark.parametrize("backend", BACKENDS)
def test_two_buoy_camera_rays_point_at_each_buoy(backend):
    """End to end: a ray per buoy, each along that buoy's true bearing (not between them)."""
    img = _scene()
    _disc(img, 160, 240, 18, _RED)
    _disc(img, 480, 240, 18, _RED)
    buf = PoseHistoryBuffer()
    buf.push(TimedPose(1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0))
    buf.push(TimedPose(2.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0))
    proj = CameraProjector(CameraConfig(intrinsics=CameraIntrinsics(fx=560.0, fy=560.0)))
    rays = [proj.project(d, buf) for d in _detect(img, _RED_SPEC, backend)]
    assert len(rays) == 2 and all(r is not None for r in rays)
    bearings = sorted(math.degrees(r.bearing_ned) for r in rays)
    for got, u in zip(bearings, (160.0, 480.0)):
        assert abs(got - math.degrees(math.atan((u - 320.0) / 560.0))) < 1.0
    # symmetric about the optical axis, ~31.9 deg apart; nothing along the axis between them
    assert abs(bearings[0] + bearings[1]) < 1.0 and bearings[1] - bearings[0] > 30.0


@pytest.mark.parametrize("backend", BACKENDS)
def test_blob_below_min_area_is_ignored_and_big_one_kept(backend):
    img = _scene()
    _disc(img, 200, 200, 20, _RED)
    img[400:403, 500:503] = _RED  # 3x3 speck, well under min_area_px
    dets = _detect(img, _RED_SPEC, backend)
    assert len(dets) == 1 and abs(dets[0].u_center_px - 200.0) < 3.0


@pytest.mark.parametrize("backend", BACKENDS)
def test_gate_mode_does_not_mistake_two_round_buoys_for_a_gate(backend):
    img = _scene()
    _disc(img, 150, 240, 20, _ORANGE)
    _disc(img, 480, 240, 20, _ORANGE)
    dets = _detect(img, _GATE_SPEC, backend)
    assert len(dets) == 2
    assert all(d.u_left_px is None and d.u_right_px is None for d in dets)
    assert all(d.confidence <= 0.30 for d in dets)
    assert not any(abs(d.u_center_px - 315.0) < 80.0 for d in dets)  # no fake gate centre


@pytest.mark.parametrize("backend", BACKENDS)
def test_gate_posts_pair_but_orange_buoy_between_them_stays_separate(backend):
    img = _scene()
    img[50:190, 90:104] = _ORANGE
    img[50:190, 210:224] = _ORANGE
    _disc(img, 157, 150, 14, _ORANGE)  # round buoy of the same colour in the gap
    dets = sorted(_detect(img, _GATE_SPEC, backend), key=lambda d: -d.confidence)
    gate, rest = dets[0], dets[1:]
    assert gate.confidence > 0.5
    assert abs(gate.u_left_px - 97.0) < 4.0 and abs(gate.u_right_px - 217.0) < 4.0
    assert len(rest) == 1 and rest[0].confidence <= 0.30
    assert abs(rest[0].u_center_px - 157.0) < 4.0


@pytest.mark.parametrize("backend", BACKENDS)
def test_gate_frame_with_crossbar_still_splits_into_posts(backend):
    img = _scene()
    img[50:190, 90:104] = _ORANGE
    img[50:190, 210:224] = _ORANGE
    img[50:60, 90:224] = _ORANGE  # crossbar joins the posts into ONE connected blob
    dets = _detect(img, _GATE_SPEC, backend)
    assert len(dets) == 1
    d = dets[0]
    assert d.u_left_px is not None and d.u_right_px is not None and d.confidence > 0.5
    assert abs(d.u_left_px - 97.0) < 4.0 and abs(d.u_right_px - 217.0) < 4.0


@pytest.mark.parametrize("backend", BACKENDS)
def test_two_separate_gates_in_view_give_two_pairs(backend):
    img = _scene(800, 480)
    for x0 in (60, 180, 520, 700):
        img[100:300, x0:x0 + 12] = _ORANGE
    dets = _detect(img, _GATE_SPEC, backend)
    full = [d for d in dets if d.confidence > 0.5]
    assert len(full) == 2
    centres = sorted(0.5 * (d.u_left_px + d.u_right_px) for d in full)
    assert abs(centres[0] - 126.0) < 4.0 and abs(centres[1] - 612.0) < 4.0


def test_thin_gap_inside_one_buoy_is_closed_into_one_detection():
    """A 2 px dark band (rope / reflection) across one buoy must not make two detections."""
    img = _scene()
    _disc(img, 300, 240, 24, _RED)
    img[238:240, 270:330] = _WATER
    for backend in BACKENDS:
        assert len(_detect(img, _RED_SPEC, backend)) == 1
        h, w = img.shape[:2]
        no_close = detect_hsv_targets_rgb8(
            img.tobytes(), w, h, 1.0, [_RED_SPEC], 2, close_px=0, backend=backend
        )
        assert len(no_close) == 2  # the gap really splits the mask without closing


@pytest.mark.skipif(not opencv_available(), reason="cv2 not importable in this Python env")
def test_opencv_and_numpy_backends_agree():
    rng = np.random.default_rng(3)
    specs = [_GATE_SPEC, _RED_SPEC]
    for trial in range(25):
        img = _scene()
        img[rng.random((480, 640)) < 0.01] = _RED  # speckle
        for _ in range(int(rng.integers(1, 4))):
            _disc(img, int(rng.integers(40, 600)), int(rng.integers(40, 440)), int(rng.integers(8, 30)), _RED)
        for _ in range(int(rng.integers(0, 3))):
            x0, y0 = int(rng.integers(20, 560)), int(rng.integers(20, 200))
            img[y0:y0 + int(rng.integers(80, 240)), x0:x0 + int(rng.integers(6, 20))] = _ORANGE
        args = (img.tobytes(), 640, 480, 1.0, specs)
        a = detect_hsv_targets_rgb8(*args, backend="numpy")
        b = detect_hsv_targets_rgb8(*args, backend="opencv")
        key = lambda d: (d.class_id, round(d.u_center_px, 3), round(d.v_center_px, 3))
        assert sorted(map(key, a)) == sorted(map(key, b)), trial
        for da, db in zip(sorted(a, key=key), sorted(b, key=key)):
            assert (da.width_px, da.height_px, da.u_left_px, da.u_right_px) == (
                db.width_px, db.height_px, db.u_left_px, db.u_right_px)
            assert abs(da.confidence - db.confidence) < 1e-9


def test_yolo_boxes_map_class_names_clip_and_threshold():
    from auv_perception.yolo import boxes_to_detections

    names = {0: "gate", 1: "buoy", 2: "person"}
    xyxy = [[100, 50, 300, 250], [-10, 400, 40, 520], [10, 10, 20, 20], [5, 5, 50, 50]]
    dets = boxes_to_detections(
        xyxy, [0.9, 0.8, 0.95, 0.2], [0, 1, 2, 1], names, {"gate": 1, "buoy": 2},
        stamp=4.0, width=640, height=480, min_conf=0.35,
    )
    assert [d.class_id for d in dets] == [1, 2]  # person dropped, 0.2-conf buoy dropped
    g, b = dets
    assert (g.u_center_px, g.v_center_px, g.width_px, g.height_px) == (200.0, 150.0, 200.0, 200.0)
    assert (b.u_center_px, b.width_px, b.height_px) == (20.0, 40.0, 80.0)  # clipped to image
    assert g.u_left_px is None and g.image_width == 640 and g.stamp == 4.0
    # unmapped model classes are dropped (the registry always lists what a model may publish)
    assert boxes_to_detections(xyxy[:1], [0.9], [2], names, {"gate": 1}, 0.0, 640, 480) == []


def test_yolo_image_msg_to_bgr_handles_rgb_bgr_and_row_padding():
    from auv_perception.yolo import image_msg_to_bgr

    rgb = np.zeros((2, 3, 3), np.uint8)
    rgb[..., 0], rgb[..., 2] = 200, 7  # R=200, B=7
    padded = np.zeros((2, 3 * 3 + 4), np.uint8)  # step 13 > 9
    padded[:, :9] = rgb.reshape(2, 9)
    bgr = image_msg_to_bgr(padded.tobytes(), 3, 2, 13, "rgb8")
    assert bgr.shape == (2, 3, 3) and bgr[0, 0, 0] == 7 and bgr[0, 0, 2] == 200
    same = image_msg_to_bgr(rgb.tobytes(), 3, 2, 9, "bgr8")
    assert same[0, 0, 0] == 200
    assert image_msg_to_bgr(rgb.tobytes(), 3, 2, 9, "mono8") is None
    assert image_msg_to_bgr(rgb.tobytes()[:5], 3, 2, 9, "rgb8") is None


@pytest.mark.parametrize("backend", BACKENDS)
def test_agnostic_detector_finds_unknown_blob(backend):
    from auv_perception.agnostic import AgnosticConfig, detect_agnostic_targets_rgb8

    w, h = 640, 480
    img = np.full((h, w, 3), (40, 90, 110), dtype=np.uint8)  # flat water
    # Dark unknown object mid-frame (no YOLO class):
    img[180:300, 280:360] = (15, 25, 30)
    dets = detect_agnostic_targets_rgb8(
        img.tobytes(),
        w,
        h,
        stamp=1.0,
        cfg=AgnosticConfig(min_area_px=200, contrast_thresh=18.0),
        backend=backend,
    )
    assert dets, "expected at least one class-agnostic detection"
    assert all(d.class_id == 0 for d in dets)
    best = max(dets, key=lambda d: d.confidence)
    assert abs(best.u_center_px - 320.0) < 40.0
    assert abs(best.v_center_px - 240.0) < 50.0


def test_sim_unknown_object_sonar_agnostic_cam_frontscan_agree():
    """Offline simulation: Ping360 seeds unknown track; agnostic cam confirms; FrontScan ranges."""
    from auv_perception.agnostic import AgnosticConfig, detect_agnostic_targets_rgb8

    buf = PoseHistoryBuffer()
    cam_cfg = CameraConfig(
        extrinsics=SensorExtrinsics(dx=0.35, dz=0.05),
        intrinsics=CameraIntrinsics(calib_width=640, calib_height=480, fx=560.0, fy=560.0),
    )
    proj = CameraProjector(cam_cfg)
    fs_proc = FrontScanProcessor(FrontScanConfig())
    tracker = WorldObjectTracker(WorldTrackerConfig(nominal_depth_m=1.0))

    true_obj = (5.0, 0.2, 1.2)  # NED unknown object ahead
    for k in range(20):
        t = 30.0 + 0.05 * k
        buf.push(TimedPose(t=t, x=0.0, y=0.0, z=1.0, roll=0.0, pitch=0.0, yaw=0.0))

    # 1) Ping360 unclassified cluster near true object:
    tracker.update_sonar_clusters(
        30.2,
        [
            SonarCluster(
                n=5.15, e=0.05, d=1.0, radius_m=0.18, hits=5, mean_intensity=200.0, weight=100.0
            )
        ],
    )
    assert len(tracker.tracks) == 1
    assert tracker.tracks[0].class_id == 0

    # 2) Synthetic front image with a dark blob at the projected pixel (no YOLO):
    w, h = 640, 480
    img = np.full((h, w, 3), (35, 80, 100), dtype=np.uint8)
    p = buf.at(30.4)
    assert p is not None
    u, v = _project_pt(p, cam_cfg, true_obj, w, h)
    u_i, v_i = int(round(u)), int(round(v))
    img[max(0, v_i - 35) : min(h, v_i + 35), max(0, u_i - 28) : min(w, u_i + 28)] = (12, 18, 22)

    dets = detect_agnostic_targets_rgb8(
        img.tobytes(),
        w,
        h,
        stamp=30.4,
        cfg=AgnosticConfig(min_area_px=180, contrast_thresh=16.0),
        backend="numpy",
    )
    assert dets
    assert dets[0].class_id == 0
    ray = proj.project(dets[0], buf)
    assert ray is not None
    updated = tracker.update_camera_ray(ray, proj)
    assert updated is not None
    assert updated.class_id == 0  # stays unknown (no YOLO promotion)
    assert updated.camera_hits >= 1

    # 3) Nose-on FrontScan:
    aim_yaw = math.atan2(true_obj[1] - 0.0, true_obj[0] - 0.0)
    p_aim = TimedPose(30.6, 0.0, 0.0, 1.2, 0.0, 0.0, aim_yaw)
    true_fs_r = math.hypot(
        true_obj[0] - 0.35 * math.cos(aim_yaw),
        true_obj[1] - 0.35 * math.sin(aim_yaw),
    )
    prof = [-45.0] * 500
    bin_idx = int(round((true_fs_r / 5.0) * 500))
    bin_idx = max(0, min(499, bin_idx))
    prof[bin_idx] = -12.0
    feat = fs_proc.process_profile(30.6, 0, 5000, prof)
    assert feat is not None
    tracker.update_frontscan(feat, p_aim, SensorExtrinsics(dx=0.35))

    tr = tracker.best_track(class_id=0)
    assert tr is not None
    assert tr.sonar_hits >= 1 and tr.camera_hits >= 1 and tr.frontscan_hits >= 1
    assert abs(tr.n - true_obj[0]) < 0.35
    assert abs(tr.e - true_obj[1]) < 0.35
    assert tr.confidence > 0.35
