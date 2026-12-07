import math

from auv_3d_missions.gate.mission_core import GateMissionCore, GateMissionParams
from auv_3d_missions.object_tracking.mission_core import (
    ObjectTrackMissionCore,
    ObjectTrackMissionParams,
)
from auv_3d_missions.gate.assembler import (
    GateAssembler,
    GateAssemblerConfig,
    GatePairCandidate,
    find_gate_pair_in_clusters,
)
from auv_perception.frontscan import FrontScanFeatures, make_range_ray
from auv_perception.ping360 import Ping360Config, Ping360WorldCloud, SonarCluster
from auv_perception.pose_sync import (
    PoseHistoryBuffer,
    SensorExtrinsics,
    TimedPose,
    sensor_origin_ned,
    wrap_to_pi,
)
from auv_perception.vision import CameraWorldRay
from auv_perception.wire import (
    decode_camera_rays,
    decode_range_ray,
    decode_tracked_objects,
    encode_camera_rays,
    encode_range_ray,
    encode_tracked_objects,
)
from auv_perception.world_tracker import WorldObjectTracker, WorldTrackerConfig


def test_gate_mission_end_to_end_over_auv_perception_wire():
    assembler = GateAssembler(GateAssemblerConfig(gate_width_m=1.50, nominal_depth_m=1.0))
    params = GateMissionParams(
        search_depth_m=1.0,
        standoff_distance_m=2.4,
        approach_speed_mps=0.40,
        transit_speed_mps=0.40,
        dive_speed_mps=0.35,
        exit_distance_m=1.6,
        align_settle_s=0.6,
    )
    mission = GateMissionCore(params)

    x, y, z, yaw = 0.0, -0.5, 0.10, 0.0
    dt = 0.1
    t = 0.0
    visited = set()

    for _ in range(450):
        t += dt
        pose = TimedPose(t=t, x=x, y=y, z=z, roll=0.0, pitch=0.0, yaw=yaw)

        # Simulate blind zone inside 1.35 m of the gate:
        dist_gate = math.hypot(6.0 - x, 0.5 - y)
        if mission.phase != "DIVE" and dist_gate > 1.35:
            assembler.update_pair_candidate(
                GatePairCandidate(
                    t=t,
                    center_n=6.0,
                    center_e=0.5,
                    normal_yaw=0.0,
                    left_post_ne=(6.0, -0.25),
                    right_post_ne=(6.0, 1.25),
                    measured_width_m=1.50,
                    confidence=0.90,
                ),
                pose,
            )
            assembler._d = 1.20

        # Generic perception outputs cross the wire; gate logic stays in the mission package:
        if mission.phase != "DIVE":
            ray = CameraWorldRay(
                t=t,
                class_id=1,
                origin_ned=(x + 0.35, y, z + 0.05),
                dir_ned=(1.0, 0.0, 0.0),
                bearing_ned=0.0,
                vertical_slope=0.0,
                unclipped_width=False,
                subtended_width_rad=None,
                confidence=0.0,
            )
            decode_camera_rays(encode_camera_rays(t, [ray]))
            rr = decode_range_ray(
                encode_range_ray(
                    make_range_ray(
                        FrontScanFeatures(t, None, None, 0.0, -45.0, False),
                        pose,
                        SensorExtrinsics(dx=0.35),
                    )
                )
            )
            assert rr is not None
            assembler.update_range_ray(rr, pose)
        est_live = assembler.step_time(t, pose)
        step = mission.step(pose, est_live, dt)
        visited.add(step.phase)

        rx, ry, rz, _, _, ryaw = step.pose_ref
        if step.xy_enable:
            x += 0.35 * (rx - x)
            y += 0.35 * (ry - y)
        z += 0.35 * (rz - z)
        yaw = wrap_to_pi(yaw + 0.40 * wrap_to_pi(ryaw - yaw))
        if step.phase == "COMPLETE":
            break

    assert visited >= {
        "DIVE",
        "SEARCH",
        "APPROACH_STANDOFF",
        "ALIGN",
        "TRANSIT",
        "COMPLETE",
    }
    assert mission.phase == "COMPLETE"
    assert assembler.frozen is True
    assert x > 7.35
    assert abs(y - 0.50) < 0.08
    assert abs(z - 1.20) < 0.05


def test_gate_mission_reacquires_after_dropout():
    assembler = GateAssembler(GateAssemblerConfig(confidence_decay_per_s=0.50))
    mission = GateMissionCore(GateMissionParams(search_depth_m=1.0))

    p0 = TimedPose(0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
    mission.step(p0, None, 0.1)  # DIVE -> SEARCH

    for t_acq in (0.2, 0.5):
        assembler.update_pair_candidate(
            GatePairCandidate(
                t=t_acq,
                center_n=5.0,
                center_e=0.0,
                normal_yaw=0.0,
                left_post_ne=(5.0, -0.75),
                right_post_ne=(5.0, 0.75),
                measured_width_m=1.50,
                confidence=0.95,
            ),
            p0,
        )
    mission.step(TimedPose(0.5, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0), assembler.estimate(0.5), 0.1)
    assert mission.phase == "APPROACH_STANDOFF"

    for k in range(25):
        t = 0.6 + 0.1 * k
        pose = TimedPose(t, 0.5, 0.0, 1.0, 0.0, 0.0, 0.0)
        mission.step(pose, assembler.step_time(t, pose), 0.1)
    assert mission.phase == "REACQUIRE"

    for t_re in (3.2, 3.4):
        p_re = TimedPose(t_re, 0.5, 0.0, 1.0, 0.0, 0.0, 0.1)
        assembler.update_pair_candidate(
            GatePairCandidate(
                t=t_re,
                center_n=5.0,
                center_e=0.0,
                normal_yaw=0.0,
                left_post_ne=(5.0, -0.75),
                right_post_ne=(5.0, 0.75),
                measured_width_m=1.50,
                confidence=0.95,
            ),
            p_re,
        )
    mission.step(p_re, assembler.estimate(3.4), 0.1)
    assert mission.phase == "APPROACH_STANDOFF"


def test_general_object_tracking_mission_approaches_and_follows_moving_target():
    tracker = WorldObjectTracker(WorldTrackerConfig(nominal_depth_m=1.30))
    mission = ObjectTrackMissionCore(
        ObjectTrackMissionParams(
            target_class_id=-1,
            search_depth_m=1.0,
            standoff_distance_m=1.80,
            approach_speed_mps=0.45,
            dive_speed_mps=0.35,
            hold_duration_s=1.0,
        )
    )

    x, y, z, yaw = 0.0, 0.0, 0.15, 0.0
    dt = 0.1
    t = 0.0
    visited = set()

    for _ in range(350):
        t += dt
        pose = TimedPose(t=t, x=x, y=y, z=z, roll=0.0, pitch=0.0, yaw=yaw)
        # Slowly drifting target starting at (4.5, 1.0) moving East at 0.03 m/s:
        obj_n = 4.5
        obj_e = 1.0 + 0.03 * t
        if mission.phase != "DIVE":
            tracker.update_sonar_clusters(
                t,
                [
                    SonarCluster(
                        n=obj_n,
                        e=obj_e,
                        d=1.30,
                        radius_m=0.15,
                        hits=5,
                        mean_intensity=215.0,
                        weight=190.0,
                    )
                ],
            )
        live_tracks = tracker.step_time(t)
        _, wire_tracks = decode_tracked_objects(encode_tracked_objects(t, live_tracks))
        step = mission.step(pose, wire_tracks, dt)
        visited.add(step.phase)

        rx, ry, rz, _, _, ryaw = step.pose_ref
        if step.xy_enable:
            x += 0.35 * (rx - x)
            y += 0.35 * (ry - y)
        z += 0.35 * (rz - z)
        yaw = wrap_to_pi(yaw + 0.40 * wrap_to_pi(ryaw - yaw))
        if step.phase == "COMPLETE":
            break

    assert visited >= {"DIVE", "SEARCH", "APPROACH_STANDOFF", "TRACK_STANDOFF", "COMPLETE"}
    assert mission.phase == "COMPLETE"
    final_dist = math.hypot(obj_n - x, obj_e - y)
    assert abs(final_dist - 1.80) < 0.25
    # Verify nose stayed pointed at the target:
    true_bearing = math.atan2(obj_e - y, obj_n - x)
    assert abs(math.degrees(wrap_to_pi(yaw - true_bearing))) < 5.0


def test_gate_pair_found_from_generic_ping360_clusters_and_wall_rejected():
    buf = PoseHistoryBuffer()
    cfg = Ping360Config(extrinsics=SensorExtrinsics(dx=0.25, dz=-0.15, yaw_deg=180.0), min_cluster_hits=3)
    cloud = Ping360WorldCloud(cfg)
    g_cfg = GateAssemblerConfig(gate_width_m=1.50, width_tol_m=0.30)

    def synth(pose, beam, targets, max_r=10.0, n=400):
        out = [30] * n
        ox, oy, _ = sensor_origin_ned(pose, cfg.extrinsics)
        beam_ned = wrap_to_pi(pose.yaw + math.radians(cfg.extrinsics.yaw_deg) + cfg.angle_sign * beam)
        for tn, te, rad in targets:
            dn, de = tn - ox, te - oy
            dist = math.hypot(dn, de)
            err = abs(wrap_to_pi(math.atan2(de, dn) - beam_ned))
            span = math.radians(1.8) + math.atan2(rad, max(0.3, dist))
            if err <= span and dist < max_r:
                c = int(round(dist / max_r * n)) - 1
                for k in range(max(0, c - 2), min(n, c + 3)):
                    out[k] = max(out[k], int(min(250.0, 235.0 * (1.0 - 0.5 * err / span))))
        return out

    posts = [(6.0, -0.35, 0.08), (6.0, 1.15, 0.08)]
    t0 = 50.0
    for k in range(96):
        t = t0 + 0.025 * k
        buf.push(
            TimedPose(
                t, 0.20 * (t - t0), -0.15 * (t - t0), 1.0,
                math.radians(2.0), math.radians(-3.0), math.radians(22.0 - 20.0 * (t - t0)),
            )
        )
    for k in range(91):
        t_p = t0 + 0.022 * k
        ang = math.pi + math.radians(-45.0 + 90.0 * k / 90.0)  # sweep the FRONT (raw 200 grad +/-45)
        cloud.ingest_echo(t_p, ang, 10.0, synth(buf.at(t_p), ang, posts), buf)

    cand = find_gate_pair_in_clusters(
        t0 + 2.0, cloud.extract_clusters(), buf.latest, g_cfg, cfg.extrinsics,
        cloud.segment_fill_ratio,
    )
    assert cand is not None
    assert abs(cand.center_n - 6.0) < 0.12 and abs(cand.center_e - 0.40) < 0.12
    assert abs(math.degrees(wrap_to_pi(cand.normal_yaw))) < 4.0

    cloud.clear()
    p_static = TimedPose(90.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
    buf.push(p_static)
    buf.push(TimedPose(93.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0))
    wall = [(4.5, -0.75 + 0.15 * i, 0.09) for i in range(11)]
    for k in range(81):
        ang = math.pi + math.radians(-35.0 + 70.0 * k / 80.0)  # FRONT sweep
        cloud.ingest_echo(90.0 + 0.02 * k, ang, 8.0, synth(p_static, ang, wall, 8.0), buf)
    wall_clusters = cloud.extract_clusters()
    assert len(wall_clusters) >= 3  # the wall must actually be seen, else the rejection check is vacuous
    assert find_gate_pair_in_clusters(92.0, wall_clusters, p_static, g_cfg) is None


def test_gate_confidence_steady_with_late_sonar_timestamps():
    """Sonar pairs are stamped when the beams were sent (about 2.6 s before the timer tick).
    Confidence must settle near the measured value instead of sawtoothing on each late pair."""
    a = GateAssembler(GateAssemblerConfig(gate_width_m=1.50, width_tol_m=0.35, nominal_depth_m=1.0, gate_class_id=1))
    pose = lambda t: TimedPose(t, 2.0, 0.0, 1.0, 0.0, 0.0, 0.0)
    posts = [
        SonarCluster(n=6.02, e=0.75, d=1.0, radius_m=0.15, hits=6, mean_intensity=200.0, weight=50.0),
        SonarCluster(n=6.02, e=-0.75, d=1.0, radius_m=0.15, hits=6, mean_intensity=200.0, weight=50.0),
    ]
    now = 100.0
    lows = []
    for k in range(200):
        now += 0.05
        a.step_time(now, pose(now))
        if k % 4 == 0:
            a.update_clusters(now - 2.6, posts, pose(now - 2.6))
        if k > 40:
            lows.append(a.estimate(now).confidence)
    assert min(lows) > 0.8, min(lows)


def _corridor_assembler(center_e: float):
    a = GateAssembler(GateAssemblerConfig(gate_width_m=1.50, width_tol_m=0.35, nominal_depth_m=1.0, gate_class_id=1))
    pose = TimedPose(100.0, 3.5, 0.0, 1.0, 0.0, 0.0, 0.0)
    cand = GatePairCandidate(
        t=100.0, center_n=6.0, center_e=center_e, normal_yaw=0.0,
        left_post_ne=(6.0, center_e - 0.75), right_post_ne=(6.0, center_e + 0.75),
        measured_width_m=1.50, confidence=1.0,
    )
    assert a.update_pair_candidate(cand, pose)
    return a


def _boresight_ray(
    t: float,
    first_obstacle_m,
    scan_min_m: float = 0.35,
    scan_max_m: float = 10.0,
    origin_n: float = 3.85,
):
    from auv_perception.frontscan import RangeRay

    return RangeRay(
        t=t, origin_ned=(origin_n, 0.0, 1.0), dir_ned=(1.0, 0.0, 0.0),
        first_obstacle_m=first_obstacle_m, strongest_range_m=first_obstacle_m,
        strongest_snr_db=25.0, emergency_blocked=False,
        scan_min_m=scan_min_m, scan_max_m=scan_max_m,
    )


def test_gate_corridor_not_reported_clear_without_evidence():
    """Estimate 0.35 m off-axis, real obstacle on boresight: the beam never covers the gap
    centre, so the assembler must not report the corridor as clear."""
    a = _corridor_assembler(center_e=0.35)
    for k in range(60):
        t = 100.0 + 0.1 * k
        a.update_range_ray(_boresight_ray(t, 2.15), TimedPose(t, 3.5, 0.0, 1.0, 0.0, 0.0, 0.0))
    assert not a.estimate(106.0).corridor_clear


def test_gate_corridor_not_reported_clear_when_frontscan_range_too_short():
    """With GUI default length_mm=5000 (5.0 m), a gate at 5.6 m (scan needs >= 6.05 m)
    is beyond Frontscan's window and must NOT mark corridor_clear=True."""
    a = GateAssembler(GateAssemblerConfig(gate_width_m=1.50, width_tol_m=0.35, nominal_depth_m=1.0))
    pose = TimedPose(100.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
    a.update_pair_candidate(
        GatePairCandidate(
            t=100.0, center_n=5.95, center_e=0.0, normal_yaw=0.0,
            left_post_ne=(5.95, -0.75), right_post_ne=(5.95, 0.75),
            measured_width_m=1.50, confidence=1.0,
        ),
        pose,
    )
    for k in range(20):
        t = 100.0 + 0.1 * k
        a.update_range_ray(
            _boresight_ray(t, None, scan_min_m=0.35, scan_max_m=5.0, origin_n=0.35),
            TimedPose(t, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0),
        )
    assert not a.estimate(102.0).corridor_clear


def test_gate_corridor_clear_after_open_readings():
    a = _corridor_assembler(center_e=0.0)
    for k in range(10):
        t = 100.0 + 0.1 * k
        a.update_range_ray(_boresight_ray(t, None), TimedPose(t, 3.5, 0.0, 1.0, 0.0, 0.0, 0.0))
    assert a.estimate(101.0).corridor_clear
