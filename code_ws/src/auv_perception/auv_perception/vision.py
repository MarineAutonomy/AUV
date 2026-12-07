"""General 2D visual detection representation, HSV blob detector, and 3D NED ray projector.

Works for any underwater target class (buoy, flare, bin, dock marker, or gate):
  - `Detection2D` carries class_id, bounding box `(u_c, v_c, w, h)`, optional left/right
    post keypoints `(u_left_px, u_right_px)`, and frame dimensions `(image_width, image_height)`.
  - `CameraProjector` automatically rescales intrinsics if the live stream resolution
    differs from calibration (e.g. 800x600 vs 640x480), compensates vehicle roll/pitch/yaw
    at exact shutter timestamp via `PoseHistoryBuffer`, and produces `CameraWorldRay`.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple

import numpy as np

from .pose_sync import PoseHistoryBuffer, SensorExtrinsics, sensor_ray_to_ned, wrap_to_pi


@dataclass(frozen=True)
class CameraIntrinsics:
    calib_width: int = 640
    calib_height: int = 480
    fx: float = 560.0
    fy: float = 560.0
    cx: float = 320.0
    cy: float = 240.0

    def scaled_to(self, width: int, height: int) -> Tuple[float, float, float, float]:
        if width <= 0 or height <= 0:
            return self.fx, self.fy, self.cx, self.cy
        sx = float(width) / float(max(1, self.calib_width))
        sy = float(height) / float(max(1, self.calib_height))
        return self.fx * sx, self.fy * sy, self.cx * sx, self.cy * sy


@dataclass
class CameraConfig:
    extrinsics: SensorExtrinsics = SensorExtrinsics()
    intrinsics: CameraIntrinsics = CameraIntrinsics()
    border_margin_px: float = 16.0


@dataclass(frozen=True)
class Detection2D:
    stamp: float
    class_id: int
    u_center_px: float
    v_center_px: float
    width_px: float = 0.0
    height_px: float = 0.0
    confidence: float = 1.0
    u_left_px: Optional[float] = None
    u_right_px: Optional[float] = None
    image_width: int = 640
    image_height: int = 480


@dataclass(frozen=True)
class CameraWorldRay:
    t: float
    class_id: int
    origin_ned: Tuple[float, float, float]
    dir_ned: Tuple[float, float, float]  # unit vector (dn, de, dd) in NED
    bearing_ned: float  # horizontal azimuth atan2(de, dn)
    vertical_slope: float  # dd / hypot(dn, de)
    unclipped_width: bool
    subtended_width_rad: Optional[float]
    confidence: float


class CameraProjector:
    """Projects 2D image detections into roll/pitch-compensated 3D NED rays."""

    def __init__(self, cfg: Optional[CameraConfig] = None) -> None:
        self.cfg = cfg or CameraConfig()

    @staticmethod
    def _pixel_ray(
        u_px: float, v_px: float, fx: float, fy: float, cx: float, cy: float
    ) -> Tuple[float, float, float]:
        return (1.0, (float(u_px) - cx) / fx, (float(v_px) - cy) / fy)

    def project(
        self, det: Detection2D, pose_buffer: PoseHistoryBuffer
    ) -> Optional[CameraWorldRay]:
        if det.confidence <= 0.0:
            return None
        pose = pose_buffer.at(det.stamp)
        if pose is None:
            return None

        fx, fy, cx, cy = self.cfg.intrinsics.scaled_to(det.image_width, det.image_height)
        origin_ned, dir_ned = sensor_ray_to_ned(
            pose,
            self.cfg.extrinsics,
            self._pixel_ray(det.u_center_px, det.v_center_px, fx, fy, cx, cy),
        )
        horiz = math.hypot(dir_ned[0], dir_ned[1])
        if horiz < 1e-4:
            return None

        bearing_ned = math.atan2(dir_ned[1], dir_ned[0])
        v_slope = dir_ned[2] / horiz

        # Use explicit left/right post pixels if provided; otherwise fall back to bbox edges.
        u_l = det.u_left_px
        u_r = det.u_right_px
        if (u_l is None or u_r is None) and det.width_px > 6.0:
            u_l = det.u_center_px - 0.5 * det.width_px
            u_r = det.u_center_px + 0.5 * det.width_px

        unclipped = False
        subtended: Optional[float] = None
        margin = self.cfg.border_margin_px
        if (
            u_l is not None
            and u_r is not None
            and math.isfinite(u_l)
            and math.isfinite(u_r)
            and u_l >= margin
            and u_r <= (det.image_width - margin)
            and (u_r - u_l) >= 6.0
        ):
            _, dir_l = sensor_ray_to_ned(
                pose,
                self.cfg.extrinsics,
                self._pixel_ray(u_l, det.v_center_px, fx, fy, cx, cy),
            )
            _, dir_r = sensor_ray_to_ned(
                pose,
                self.cfg.extrinsics,
                self._pixel_ray(u_r, det.v_center_px, fx, fy, cx, cy),
            )
            dot_lr = max(
                -1.0,
                min(1.0, dir_l[0] * dir_r[0] + dir_l[1] * dir_r[1] + dir_l[2] * dir_r[2]),
            )
            ang = math.acos(dot_lr)
            if ang > math.radians(1.5):
                unclipped = True
                subtended = ang

        return CameraWorldRay(
            t=det.stamp,
            class_id=det.class_id,
            origin_ned=origin_ned,
            dir_ned=dir_ned,
            bearing_ned=bearing_ned,
            vertical_slope=v_slope,
            unclipped_width=unclipped,
            subtended_width_rad=subtended,
            confidence=float(max(0.0, min(1.0, det.confidence))),
        )

    @staticmethod
    def estimate_slant_range(
        ray: CameraWorldRay,
        known_width_m: float,
        planar_normal_yaw: Optional[float] = None,
    ) -> Optional[float]:
        """Monocular 3D slant distance from apparent angular width.

        - For symmetric 3D objects (buoy, flare, cylindrical bin), leave
          `planar_normal_yaw=None`.
        - For planar frames (gate, flat panel), pass `planar_normal_yaw` to compensate
          cos(incidence) foreshortening.
        """
        if not ray.unclipped_width or ray.subtended_width_rad is None or known_width_m <= 0.0:
            return None
        cos_aspect = 1.0
        if planar_normal_yaw is not None:
            cos_aspect = max(
                0.35, abs(math.cos(wrap_to_pi(planar_normal_yaw - ray.bearing_ned)))
            )
        half_tan = math.tan(0.5 * ray.subtended_width_rad)
        if half_tan <= 1e-4:
            return None
        return 0.5 * (float(known_width_m) * cos_aspect) / half_tan


# ---------------------------------------------------------------------------
# Lightweight pure-NumPy RGB->HSV color detector (no OpenCV/cv_bridge needed)
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class HsvClassSpec:
    """HSV color threshold spec (hue in [0, 360), sat/val in [0, 1])."""

    class_id: int
    hue_min_deg: float
    hue_max_deg: float  # supports wrap-around (e.g. red: hue_min=345, hue_max=15)
    sat_min: float = 0.35
    val_min: float = 0.25
    min_area_px: int = 120
    pair_posts_mode: bool = False  # if True, splits left/right vertical bars into a frame


def _rgb_to_hsv_np(rgb: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    arr = rgb.astype(np.float32) / 255.0
    r, g, b = arr[..., 0], arr[..., 1], arr[..., 2]
    cmax = np.maximum(np.maximum(r, g), b)
    cmin = np.minimum(np.minimum(r, g), b)
    delta = cmax - cmin

    hue = np.zeros_like(cmax)
    nz = delta > 1e-5
    r_max = nz & (cmax == r)
    g_max = nz & (cmax == g)
    b_max = nz & (cmax == b)
    hue[r_max] = (60.0 * ((g[r_max] - b[r_max]) / delta[r_max])) % 360.0
    hue[g_max] = 60.0 * (((b[g_max] - r[g_max]) / delta[g_max]) + 2.0)
    hue[b_max] = 60.0 * (((r[b_max] - g[b_max]) / delta[b_max]) + 4.0)

    sat = np.where(cmax > 1e-5, delta / np.maximum(cmax, 1e-5), 0.0)
    return hue, sat, cmax


def detect_hsv_targets_rgb8(
    rgb_bytes: bytes,
    width: int,
    height: int,
    stamp: float,
    specs: Sequence[HsvClassSpec],
    downsample: int = 2,
) -> List[Detection2D]:
    """Fast HSV detector on raw `rgb8` bytes (works for single colored objects or post pairs)."""
    if not specs or width <= 0 or height <= 0 or len(rgb_bytes) < width * height * 3:
        return []

    ds = max(1, int(downsample))
    img = np.frombuffer(rgb_bytes, dtype=np.uint8, count=width * height * 3).reshape(
        (height, width, 3)
    )
    sub = img[::ds, ::ds, :]
    hue, sat, val = _rgb_to_hsv_np(sub)
    out: List[Detection2D] = []

    for spec in specs:
        if spec.hue_min_deg <= spec.hue_max_deg:
            h_ok = (hue >= spec.hue_min_deg) & (hue <= spec.hue_max_deg)
        else:
            h_ok = (hue >= spec.hue_min_deg) | (hue <= spec.hue_max_deg)
        mask = h_ok & (sat >= spec.sat_min) & (val >= spec.val_min)
        area_sub = int(np.count_nonzero(mask))
        min_sub = max(4, spec.min_area_px // (ds * ds))
        if area_sub < min_sub:
            continue

        ys, xs = np.nonzero(mask)
        v_min, v_max = float(ys.min() * ds), float((ys.max() + 1) * ds)
        u_min, u_max = float(xs.min() * ds), float((xs.max() + 1) * ds)

        if spec.pair_posts_mode:
            # Find left and right vertical column peaks for two-post structures (gates):
            col_counts = mask.sum(axis=0)
            bbox_h_sub = max(1, int(ys.max() - ys.min() + 1))
            col_thresh = max(3, int(0.35 * bbox_h_sub))
            active_cols = np.nonzero(col_counts >= col_thresh)[0]
            u_l: Optional[float] = None
            u_r: Optional[float] = None
            if len(active_cols) >= 2 and (active_cols[-1] - active_cols[0]) * ds >= 30:
                span_cols = int(active_cols[-1] - active_cols[0])
                # Require a genuine low-density interior gap between the two posts so one
                # wide close-up post does not split itself into fake left/right edges!
                c_lo = int(active_cols[0]) + max(1, span_cols // 5)
                c_hi = int(active_cols[-1]) - max(1, span_cols // 5)
                if c_hi > c_lo:
                    mid_band = col_counts[c_lo : c_hi + 1]
                    gap_rel = int(np.argmin(mid_band))
                    split_col = c_lo + gap_rel
                    left_cols = active_cols[active_cols < split_col]
                    right_cols = active_cols[active_cols > split_col]
                    gap_px = (
                        int(right_cols[0] - left_cols[-1]) * ds
                        if (len(left_cols) > 0 and len(right_cols) > 0)
                        else 0
                    )
                    if (
                        len(left_cols) > 0
                        and len(right_cols) > 0
                        and col_counts[split_col] < max(2, int(0.5 * col_thresh))
                        and gap_px >= max(8, int(0.25 * span_cols * ds))
                    ):
                        u_l = float(np.average(left_cols, weights=col_counts[left_cols]) * ds)
                        u_r = float(np.average(right_cols, weights=col_counts[right_cols]) * ds)

            if u_l is not None and u_r is not None:
                u_c = 0.5 * (u_l + u_r)
                conf = min(1.0, area_sub / float(4 * min_sub))
            else:
                # Single-post or partially visible frame: lower confidence so one post
                # cannot pull an established gate center sideways onto itself.
                u_c = float(xs.mean() * ds)
                conf = min(0.30, 0.25 * (area_sub / float(4 * min_sub)))
            v_c = float(ys.mean() * ds)
            out.append(
                Detection2D(
                    stamp=stamp,
                    class_id=spec.class_id,
                    u_center_px=u_c,
                    v_center_px=v_c,
                    width_px=u_max - u_min,
                    height_px=v_max - v_min,
                    confidence=conf,
                    u_left_px=u_l,
                    u_right_px=u_r,
                    image_width=width,
                    image_height=height,
                )
            )
        else:
            u_c = float(xs.mean() * ds)
            v_c = float(ys.mean() * ds)
            conf = min(1.0, area_sub / float(3 * min_sub))
            out.append(
                Detection2D(
                    stamp=stamp,
                    class_id=spec.class_id,
                    u_center_px=u_c,
                    v_center_px=v_c,
                    width_px=u_max - u_min,
                    height_px=v_max - v_min,
                    confidence=conf,
                    image_width=width,
                    image_height=height,
                )
            )

    return out
