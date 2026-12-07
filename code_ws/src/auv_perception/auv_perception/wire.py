"""Shared wire codecs between typed perception dataclasses and Float64MultiArray topics.

Using explicit, typed codecs over std_msgs/Float64MultiArray keeps every perception
topic inspectable via `ros2 topic echo` and avoids requiring a separate CMake interface
package build step, while giving producers (`auv_perception`) and consumers
(`auv_3d_missions`) a single shared schema.

Topic schemas:
  1. /perception/sonar_clusters:
     [stamp, count, (n, e, d, radius_m, hits, mean_intensity, weight) * count]
  2. /perception/frontscan_features:
     [stamp, first_obs_m (-1 if None), peak_range_m (-1 if None), snr_db, noise_db,
      emergency_blocked (0/1), scan_min_m, scan_max_m]
  3. /perception/camera_detections_2d:
     [stamp, img_w, img_h, count,
      (class_id, u_c, v_c, w_px, h_px, u_left (-1 if None), u_right (-1 if None), conf) * count]
  4. /perception/tracked_objects:
     [stamp, count,
      (track_id, class_id, n, e, d, vn, ve, radius_m, confidence) * count]
  5. /perception/camera_rays:
     [stamp, count,
      (t, class_id, ox, oy, oz, dn, de, dd, bearing, vertical_slope, unclipped (0/1),
       subtended_rad (-1 if None), confidence) * count]
  6. /perception/range_rays:
     [t, ox, oy, oz, dn, de, dd, first_obstacle_m (-1 if None),
      strongest_range_m (-1 if None), snr_db, emergency_blocked (0/1), scan_min_m, scan_max_m]

Decoders accept the older payloads without the trailing scan window (defaults 0..10 m).
"""

from __future__ import annotations

import math
from typing import List, Optional, Sequence, Tuple

from .frontscan import FrontScanFeatures, RangeRay
from .ping360 import SonarCluster
from .vision import CameraWorldRay, Detection2D
from .world_tracker import TrackedObject


def _opt_to_wire(val: Optional[float]) -> float:
    return float(val) if (val is not None and math.isfinite(val)) else -1.0


def _wire_to_opt(val: float) -> Optional[float]:
    f = float(val)
    return f if (math.isfinite(f) and f >= 0.0) else None


# --- 1. Sonar clusters ---

_CLUSTER_STRIDE = 7


def encode_sonar_clusters(stamp: float, clusters: Sequence[SonarCluster]) -> List[float]:
    out: List[float] = [float(stamp), float(len(clusters))]
    for c in clusters:
        out.extend(
            [
                float(c.n),
                float(c.e),
                float(c.d),
                float(c.radius_m),
                float(c.hits),
                float(c.mean_intensity),
                float(c.weight),
            ]
        )
    return out


def decode_sonar_clusters(data: Sequence[float]) -> Tuple[float, List[SonarCluster]]:
    if len(data) < 2:
        return 0.0, []
    stamp = float(data[0])
    count = max(0, int(round(float(data[1]))))
    clusters: List[SonarCluster] = []
    offset = 2
    for _ in range(count):
        if offset + _CLUSTER_STRIDE > len(data):
            break
        clusters.append(
            SonarCluster(
                n=float(data[offset]),
                e=float(data[offset + 1]),
                d=float(data[offset + 2]),
                radius_m=float(data[offset + 3]),
                hits=int(round(float(data[offset + 4]))),
                mean_intensity=float(data[offset + 5]),
                weight=float(data[offset + 6]),
            )
        )
        offset += _CLUSTER_STRIDE
    return stamp, clusters


# --- 2. Frontscan features ---


def encode_frontscan_features(feat: FrontScanFeatures) -> List[float]:
    return [
        float(feat.t),
        _opt_to_wire(feat.first_obstacle_m),
        _opt_to_wire(feat.strongest_range_m),
        float(feat.strongest_snr_db),
        float(feat.noise_floor_db),
        1.0 if feat.emergency_blocked else 0.0,
        float(feat.scan_min_m),
        float(feat.scan_max_m),
    ]


def decode_frontscan_features(data: Sequence[float]) -> Optional[FrontScanFeatures]:
    if len(data) < 6:
        return None
    scan_min_m = float(data[6]) if len(data) >= 8 else 0.0
    scan_max_m = float(data[7]) if len(data) >= 8 else 10.0
    return FrontScanFeatures(
        t=float(data[0]),
        first_obstacle_m=_wire_to_opt(data[1]),
        strongest_range_m=_wire_to_opt(data[2]),
        strongest_snr_db=float(data[3]),
        noise_floor_db=float(data[4]),
        emergency_blocked=(float(data[5]) >= 0.5),
        scan_min_m=scan_min_m,
        scan_max_m=scan_max_m,
    )


# --- 3. Camera 2D detections ---

_DET2D_STRIDE = 8


def encode_detections_2d(
    stamp: float,
    image_width: int,
    image_height: int,
    detections: Sequence[Detection2D],
) -> List[float]:
    out: List[float] = [
        float(stamp),
        float(image_width),
        float(image_height),
        float(len(detections)),
    ]
    for d in detections:
        out.extend(
            [
                float(d.class_id),
                float(d.u_center_px),
                float(d.v_center_px),
                float(d.width_px),
                float(d.height_px),
                _opt_to_wire(d.u_left_px),
                _opt_to_wire(d.u_right_px),
                float(d.confidence),
            ]
        )
    return out


def decode_detections_2d(data: Sequence[float]) -> List[Detection2D]:
    if len(data) < 4:
        return []
    stamp = float(data[0])
    img_w = max(1, int(round(float(data[1]))))
    img_h = max(1, int(round(float(data[2]))))
    count = max(0, int(round(float(data[3]))))
    dets: List[Detection2D] = []
    offset = 4
    for _ in range(count):
        if offset + _DET2D_STRIDE > len(data):
            break
        dets.append(
            Detection2D(
                stamp=stamp,
                class_id=int(round(float(data[offset]))),
                u_center_px=float(data[offset + 1]),
                v_center_px=float(data[offset + 2]),
                width_px=float(data[offset + 3]),
                height_px=float(data[offset + 4]),
                u_left_px=_wire_to_opt(data[offset + 5]),
                u_right_px=_wire_to_opt(data[offset + 6]),
                confidence=float(data[offset + 7]),
                image_width=img_w,
                image_height=img_h,
            )
        )
        offset += _DET2D_STRIDE
    return dets


# --- 4. Tracked 3D world objects ---

_TRACK_STRIDE = 9


def encode_tracked_objects(stamp: float, tracks: Sequence[TrackedObject]) -> List[float]:
    out: List[float] = [float(stamp), float(len(tracks))]
    for tr in tracks:
        out.extend(
            [
                float(tr.track_id),
                float(tr.class_id),
                float(tr.n),
                float(tr.e),
                float(tr.d),
                float(tr.vn),
                float(tr.ve),
                float(tr.radius_m),
                float(tr.confidence),
            ]
        )
    return out


def decode_tracked_objects(data: Sequence[float]) -> Tuple[float, List[TrackedObject]]:
    if len(data) < 2:
        return 0.0, []
    stamp = float(data[0])
    count = max(0, int(round(float(data[1]))))
    tracks: List[TrackedObject] = []
    offset = 2
    for _ in range(count):
        if offset + _TRACK_STRIDE > len(data):
            break
        tracks.append(
            TrackedObject(
                track_id=int(round(float(data[offset]))),
                class_id=int(round(float(data[offset + 1]))),
                n=float(data[offset + 2]),
                e=float(data[offset + 3]),
                d=float(data[offset + 4]),
                vn=float(data[offset + 5]),
                ve=float(data[offset + 6]),
                radius_m=float(data[offset + 7]),
                confidence=float(data[offset + 8]),
                last_update_t=stamp,
            )
        )
        offset += _TRACK_STRIDE
    return stamp, tracks


# --- 5. Camera world rays ---

_RAY_STRIDE = 13


def encode_camera_rays(stamp: float, rays: Sequence[CameraWorldRay]) -> List[float]:
    out: List[float] = [float(stamp), float(len(rays))]
    for r in rays:
        out.extend(
            [
                float(r.t),
                float(r.class_id),
                float(r.origin_ned[0]),
                float(r.origin_ned[1]),
                float(r.origin_ned[2]),
                float(r.dir_ned[0]),
                float(r.dir_ned[1]),
                float(r.dir_ned[2]),
                float(r.bearing_ned),
                float(r.vertical_slope),
                1.0 if r.unclipped_width else 0.0,
                _opt_to_wire(r.subtended_width_rad),
                float(r.confidence),
            ]
        )
    return out


def decode_camera_rays(data: Sequence[float]) -> List[CameraWorldRay]:
    if len(data) < 2:
        return []
    count = max(0, int(round(float(data[1]))))
    rays: List[CameraWorldRay] = []
    offset = 2
    for _ in range(count):
        if offset + _RAY_STRIDE > len(data):
            break
        d = data[offset : offset + _RAY_STRIDE]
        rays.append(
            CameraWorldRay(
                t=float(d[0]),
                class_id=int(round(float(d[1]))),
                origin_ned=(float(d[2]), float(d[3]), float(d[4])),
                dir_ned=(float(d[5]), float(d[6]), float(d[7])),
                bearing_ned=float(d[8]),
                vertical_slope=float(d[9]),
                unclipped_width=(float(d[10]) >= 0.5),
                subtended_width_rad=_wire_to_opt(d[11]),
                confidence=float(d[12]),
            )
        )
        offset += _RAY_STRIDE
    return rays


# --- 6. Frontscan range rays ---


def encode_range_ray(rr: RangeRay) -> List[float]:
    return [
        float(rr.t),
        float(rr.origin_ned[0]),
        float(rr.origin_ned[1]),
        float(rr.origin_ned[2]),
        float(rr.dir_ned[0]),
        float(rr.dir_ned[1]),
        float(rr.dir_ned[2]),
        _opt_to_wire(rr.first_obstacle_m),
        _opt_to_wire(rr.strongest_range_m),
        float(rr.strongest_snr_db),
        1.0 if rr.emergency_blocked else 0.0,
        float(rr.scan_min_m),
        float(rr.scan_max_m),
    ]


def decode_range_ray(data: Sequence[float]) -> Optional[RangeRay]:
    if len(data) < 11:
        return None
    scan_min_m = float(data[11]) if len(data) >= 13 else 0.0
    scan_max_m = float(data[12]) if len(data) >= 13 else 10.0
    return RangeRay(
        t=float(data[0]),
        origin_ned=(float(data[1]), float(data[2]), float(data[3])),
        dir_ned=(float(data[4]), float(data[5]), float(data[6])),
        first_obstacle_m=_wire_to_opt(data[7]),
        strongest_range_m=_wire_to_opt(data[8]),
        strongest_snr_db=float(data[9]),
        emergency_blocked=(float(data[10]) >= 0.5),
        scan_min_m=scan_min_m,
        scan_max_m=scan_max_m,
    )
