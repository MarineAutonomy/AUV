import math
from typing import List, Tuple

import numpy as np

from auv_perception.frontscan import (
    FrontScanConfig,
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
    wrap_to_pi,
)
from auv_perception.vision import (
    CameraConfig,
    CameraIntrinsics,
    CameraProjector,
    Detection2D,
    HsvClassSpec,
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


def test_hsv_detector_single_buoy_and_two_post_gate():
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
    dets = detect_hsv_targets_rgb8(img.tobytes(), w, h, stamp=5.0, specs=specs, downsample=2)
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
    fs_proc = FrontScanProcessor(FrontScanConfig(extrinsics=SensorExtrinsics(dx=0.35)))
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
    from auv_perception.ping360 import SonarCluster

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
    true_fs_r = math.hypot(true_buoy[0] - (1.0 + 0.35 * math.cos(aim_yaw)), true_buoy[1] - 0.35 * math.sin(aim_yaw))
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


def test_wire_codecs_round_trip():
    from auv_perception.frontscan import FrontScanFeatures
    from auv_perception.ping360 import SonarCluster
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


def test_hsv_single_wide_close_post_does_not_fake_gate_pair():
    w, h = 640, 480
    img = np.zeros((h, w, 3), dtype=np.uint8)
    img[:, :] = (10, 45, 70)
    # Single wide close orange post (36 px wide, NO middle gap!):
    img[80:400, 300:336] = (240, 120, 15)
    specs = [HsvClassSpec(class_id=1, hue_min_deg=14.0, hue_max_deg=36.0, pair_posts_mode=True)]
    dets = detect_hsv_targets_rgb8(img.tobytes(), w, h, stamp=5.0, specs=specs, downsample=2)
    assert len(dets) == 1
    assert dets[0].u_left_px is None and dets[0].u_right_px is None
    assert dets[0].confidence <= 0.30

    # Distant gate (~8 m away: only ~70 px tall = < 20% of 480 px image height) still splits!
    img_far = np.zeros((h, w, 3), dtype=np.uint8)
    img_far[:, :] = (10, 45, 70)
    img_far[200:270, 260:270] = (240, 120, 15)
    img_far[200:270, 370:380] = (240, 120, 15)
    dets_far = detect_hsv_targets_rgb8(img_far.tobytes(), w, h, stamp=6.0, specs=specs, downsample=2)
    assert len(dets_far) == 1
    assert dets_far[0].u_left_px is not None and dets_far[0].u_right_px is not None
    assert abs(dets_far[0].u_left_px - 264.0) < 4.0 and abs(dets_far[0].u_right_px - 374.0) < 4.0

