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
from typing import List, Optional, Protocol, Sequence, Tuple

import numpy as np

from .pose_sync import PoseHistoryBuffer, SensorExtrinsics, sensor_ray_to_ned, wrap_to_pi

_CV2_UNSET = object()
_cv2_mod = _CV2_UNSET


def opencv_module():
    """cv2, or None if absent / built for another NumPy ABI. Imported on first use only, so the
    sonar and tracker nodes (which import this module via `wire`) never load OpenCV."""
    global _cv2_mod
    if _cv2_mod is _CV2_UNSET:
        try:
            import cv2 as mod
        except Exception:  # ImportError, or AttributeError from a NumPy-ABI mismatch
            mod = None
        _cv2_mod = mod
    return _cv2_mod


def opencv_available() -> bool:
    return opencv_module() is not None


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


class IntrinsicsSource(Protocol):
    """Anything that gives (fx, fy, cx, cy) for a live image size: one `CameraIntrinsics`
    (rescaled) or a per-resolution `CameraIntrinsicsSet` (exact entry when calibrated)."""

    def scaled_to(self, width: int, height: int) -> Tuple[float, float, float, float]: ...


@dataclass
class CameraConfig:
    extrinsics: SensorExtrinsics = SensorExtrinsics()
    intrinsics: IntrinsicsSource = CameraIntrinsics()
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
# HSV colour blob detector. OpenCV (C++) when importable, otherwise an equivalent pure-NumPy
# path, so it also runs on machines whose cv2 is missing or broken.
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


def _class_mask_np(hue: np.ndarray, sat: np.ndarray, val: np.ndarray, spec: HsvClassSpec) -> np.ndarray:
    if spec.hue_min_deg <= spec.hue_max_deg:
        h_ok = (hue >= spec.hue_min_deg) & (hue <= spec.hue_max_deg)
    else:
        h_ok = (hue >= spec.hue_min_deg) | (hue <= spec.hue_max_deg)
    return h_ok & (sat >= spec.sat_min) & (val >= spec.val_min)


def _class_mask_cv2(hsv8: np.ndarray, spec: HsvClassSpec) -> np.ndarray:
    """Same test on OpenCV 8-bit HSV (H = deg / 2 in 0..179, S and V in 0..255)."""
    cv2 = opencv_module()
    h_lo = min(179, int(round(spec.hue_min_deg / 2.0)))
    h_hi = min(179, int(round(spec.hue_max_deg / 2.0)))
    s_lo = min(255, int(math.ceil(spec.sat_min * 255.0 - 1e-6)))
    v_lo = min(255, int(math.ceil(spec.val_min * 255.0 - 1e-6)))
    if spec.hue_min_deg <= spec.hue_max_deg:
        m = cv2.inRange(hsv8, (h_lo, s_lo, v_lo), (h_hi, 255, 255))
    else:
        m = cv2.inRange(hsv8, (h_lo, s_lo, v_lo), (179, 255, 255)) | cv2.inRange(
            hsv8, (0, s_lo, v_lo), (h_hi, 255, 255)
        )
    return m > 0


def _morph_np(mask: np.ndarray, k: int, erode: bool) -> np.ndarray:
    """k x k square erosion/dilation with OpenCV's default border (no effect at the edge)."""
    r = k // 2
    h, w = mask.shape
    padded = np.pad(mask, r, constant_values=erode)
    out = padded[0:h, 0:w].copy()
    for dy in range(k):
        for dx in range(k):
            win = padded[dy : dy + h, dx : dx + w]
            out = (out & win) if erode else (out | win)
    return out


def _clean_mask(mask: np.ndarray, open_px: int, close_px: int, use_cv2: bool) -> np.ndarray:
    """Optional opening (drops specks thinner than open_px), then closing (re-joins one object
    split by gaps narrower than close_px). Sizes are in downsampled pixels, forced odd."""
    cv2 = opencv_module() if use_cv2 else None
    for k, is_open in ((open_px, True), (close_px, False)):
        k = int(k) | 1
        if k <= 1:
            continue
        if use_cv2:
            op = cv2.MORPH_OPEN if is_open else cv2.MORPH_CLOSE
            mask = cv2.morphologyEx(mask.view(np.uint8), op, np.ones((k, k), np.uint8)) > 0
        elif is_open:
            mask = _morph_np(_morph_np(mask, k, True), k, False)
        else:
            mask = _morph_np(_morph_np(mask, k, False), k, True)
    return mask


def _label_components(mask: np.ndarray, slack: int = 1) -> Tuple[np.ndarray, int]:
    """8-connected labelling of a boolean mask: 0 = background, blobs numbered 1..n.

    Works on horizontal runs, so cost scales with the number of runs, not pixels. Runs in
    adjacent rows join when their column ranges overlap or touch diagonally (`slack=1`, i.e.
    8-connectivity; `slack=0` gives 4-connectivity). Values above 1 are not supported by the
    two-pointer scan below.
    """
    h, w = mask.shape
    labels = np.zeros((h, w), dtype=np.int32)
    if h == 0 or w == 0 or not mask.any():
        return labels, 0

    padded = np.zeros((h, w + 2), dtype=np.int8)
    padded[:, 1:-1] = mask
    edges = np.diff(padded, axis=1)  # edges[r, c] = mask[r, c] - mask[r, c - 1]
    rows, starts = np.nonzero(edges == 1)
    _, stops = np.nonzero(edges == -1)
    rows_l, s_l, e_l = rows.tolist(), starts.tolist(), (stops - 1).tolist()
    n_runs = len(rows_l)
    parent = list(range(n_runs))

    def find(i: int) -> int:
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    row_ptr = np.searchsorted(rows, np.arange(h + 1)).tolist()
    for r in range(1, h):
        i, i_end = row_ptr[r - 1], row_ptr[r]
        j, j_end = row_ptr[r], row_ptr[r + 1]
        while i < i_end and j < j_end:
            if s_l[i] <= e_l[j] + slack and s_l[j] <= e_l[i] + slack:
                ri, rj = find(i), find(j)
                if ri != rj:
                    parent[max(ri, rj)] = min(ri, rj)
            if e_l[i] < e_l[j]:
                i += 1
            else:
                j += 1

    root_label: dict = {}
    for k in range(n_runs):
        lab = root_label.setdefault(find(k), len(root_label) + 1)
        labels[rows_l[k], s_l[k] : e_l[k] + 1] = lab
    return labels, len(root_label)


@dataclass(frozen=True)
class _Blob:
    """One connected region of a colour mask, in full-resolution pixel units."""

    area_sub: int  # mask pixels in the downsampled image
    u_min: float
    u_max: float
    v_min: float
    v_max: float
    u_c: float
    v_c: float
    posts: Optional[Tuple[float, float]] = None  # (u_left, u_right) if this blob is a whole frame

    @property
    def width(self) -> float:
        return self.u_max - self.u_min

    @property
    def height(self) -> float:
        return self.v_max - self.v_min

    @property
    def post_like(self) -> bool:
        """Tall and thin like a gate post; round buoys are not."""
        return self.height >= 2.0 * max(self.width, 1.0)


def _frame_posts(xs: np.ndarray, ys: np.ndarray, ds: int) -> Optional[Tuple[float, float]]:
    """Left/right post columns of ONE connected frame (two posts joined by a crossbar)."""
    col_counts = np.bincount(xs)
    bbox_h_sub = max(1, int(ys.max() - ys.min() + 1))
    col_thresh = max(3, int(0.35 * bbox_h_sub))
    active_cols = np.nonzero(col_counts >= col_thresh)[0]
    if len(active_cols) < 2 or (active_cols[-1] - active_cols[0]) * ds < 30:
        return None
    span_cols = int(active_cols[-1] - active_cols[0])
    # Require a genuine low-density interior gap between the two posts so one wide close-up
    # post does not split itself into fake left/right edges.
    c_lo = int(active_cols[0]) + max(1, span_cols // 5)
    c_hi = int(active_cols[-1]) - max(1, span_cols // 5)
    if c_hi <= c_lo:
        return None
    split_col = c_lo + int(np.argmin(col_counts[c_lo : c_hi + 1]))
    left_cols = active_cols[active_cols < split_col]
    right_cols = active_cols[active_cols > split_col]
    if len(left_cols) == 0 or len(right_cols) == 0:
        return None
    gap_px = int(right_cols[0] - left_cols[-1]) * ds
    if col_counts[split_col] < max(2, int(0.5 * col_thresh)) and gap_px >= max(
        8, int(0.25 * span_cols * ds)
    ):
        return (
            float(np.average(left_cols, weights=col_counts[left_cols]) * ds),
            float(np.average(right_cols, weights=col_counts[right_cols]) * ds),
        )
    return None


def _find_blobs(
    mask: np.ndarray,
    ds: int,
    keep_sub: int,
    max_blobs: int,
    split_frames: bool,
    use_cv2: bool = False,
) -> List[_Blob]:
    """Separate connected blobs (largest first), each at least `keep_sub` downsampled pixels."""
    if use_cv2:
        cv2 = opencv_module()
        n_all, labels = cv2.connectedComponents(mask.view(np.uint8), connectivity=8, ltype=cv2.CV_32S)
        n = n_all - 1
    else:
        labels, n = _label_components(mask)
    if n == 0:
        return []
    areas = np.bincount(labels.ravel(), minlength=n + 1)
    order = [int(k) + 1 for k in np.argsort(-areas[1:], kind="stable")]
    blobs: List[_Blob] = []
    for k in order:
        if areas[k] < keep_sub or len(blobs) >= max_blobs:
            break
        ys, xs = np.nonzero(labels == k)
        blobs.append(
            _Blob(
                area_sub=int(areas[k]),
                u_min=float(xs.min() * ds),
                u_max=float((xs.max() + 1) * ds),
                v_min=float(ys.min() * ds),
                v_max=float((ys.max() + 1) * ds),
                u_c=float(xs.mean() * ds),
                v_c=float(ys.mean() * ds),
                posts=_frame_posts(xs, ys, ds) if split_frames else None,
            )
        )
    return blobs


def _pair_posts(posts: Sequence[_Blob]) -> List[Tuple[_Blob, _Blob]]:
    """Match separate tall blobs of similar height and level into left/right gate posts."""
    cands = []
    for i in range(len(posts)):
        for j in range(i + 1, len(posts)):
            a, b = (posts[i], posts[j]) if posts[i].u_c <= posts[j].u_c else (posts[j], posts[i])
            max_h = max(a.height, b.height)
            if min(a.height, b.height) < 0.6 * max_h or abs(a.v_c - b.v_c) > 0.5 * max_h:
                continue
            gap = b.u_min - a.u_max
            if gap < 8.0 or gap > 8.0 * max_h:
                continue
            cands.append(((abs(a.height - b.height) + abs(a.v_c - b.v_c)) / max_h, i, j, a, b))
    cands.sort(key=lambda c: c[0])
    used = set()
    pairs: List[Tuple[_Blob, _Blob]] = []
    for _, i, j, a, b in cands:
        if i not in used and j not in used:
            used.update((i, j))
            pairs.append((a, b))
    return pairs


def detect_hsv_targets_rgb8(
    rgb_bytes: bytes,
    width: int,
    height: int,
    stamp: float,
    specs: Sequence[HsvClassSpec],
    downsample: int = 2,
    max_blobs_per_class: int = 6,
    close_px: int = 3,
    open_px: int = 0,
    backend: str = "auto",
) -> List[Detection2D]:
    """Fast HSV detector on raw `rgb8` bytes.

    Every connected blob of a class becomes its own detection, so two buoys of the same
    colour give two detections, never one at their midpoint. Before labelling, the mask can be
    opened (`open_px`, removes specks; off by default because it also erases far thin posts)
    and closed (`close_px`, re-joins one object cut by a thin rope or reflection). Both sizes
    are in downsampled pixels.

    `backend`: "auto" (OpenCV if importable, else NumPy), "opencv", or "numpy". The two give
    the same blobs; OpenCV hue is quantised to 2 deg, so pixels within 1 deg of a hue limit
    can differ.

    `pair_posts_mode` classes (gates) report a full-confidence detection with
    `u_left_px`/`u_right_px` only for (a) one connected frame with a gap between two posts, or
    (b) two separate tall, thin, level blobs of similar height. Anything else (a lone post, or
    round blobs such as buoys) is reported per blob at confidence <= 0.30.
    """
    if backend not in ("auto", "opencv", "numpy"):
        raise ValueError(f"unknown backend {backend!r}")
    cv2 = opencv_module() if backend != "numpy" else None
    if backend == "opencv" and cv2 is None:
        raise RuntimeError("backend='opencv' requested but cv2 cannot be imported")
    use_cv2 = cv2 is not None
    if not specs or width <= 0 or height <= 0 or len(rgb_bytes) < width * height * 3:
        return []

    ds = max(1, int(downsample))
    img = np.frombuffer(rgb_bytes, dtype=np.uint8, count=width * height * 3).reshape(
        (height, width, 3)
    )
    sub = img[::ds, ::ds, :]
    if use_cv2:
        hsv8 = cv2.cvtColor(np.ascontiguousarray(sub), cv2.COLOR_RGB2HSV)
    else:
        hue, sat, val = _rgb_to_hsv_np(sub)
    out: List[Detection2D] = []

    def det(blob_u_c, blob_v_c, w_px, h_px, conf, u_l=None, u_r=None) -> Detection2D:
        return Detection2D(
            stamp=stamp,
            class_id=spec.class_id,
            u_center_px=blob_u_c,
            v_center_px=blob_v_c,
            width_px=w_px,
            height_px=h_px,
            confidence=conf,
            u_left_px=u_l,
            u_right_px=u_r,
            image_width=width,
            image_height=height,
        )

    for spec in specs:
        mask = _class_mask_cv2(hsv8, spec) if use_cv2 else _class_mask_np(hue, sat, val, spec)
        min_sub = max(4, spec.min_area_px // (ds * ds))
        if int(np.count_nonzero(mask)) < min_sub:
            continue
        mask = _clean_mask(mask, open_px, close_px, use_cv2)

        if not spec.pair_posts_mode:
            for b in _find_blobs(mask, ds, min_sub, max_blobs_per_class, False, use_cv2):
                conf = min(1.0, b.area_sub / float(3 * min_sub))
                out.append(det(b.u_c, b.v_c, b.width, b.height, conf))
            continue

        # Gate mode. Thin far-away posts may each be under min_sub, so keep smaller blobs
        # here and require min_sub for the frame / pair / lone post as a whole.
        blobs = _find_blobs(mask, ds, max(4, min_sub // 2), max_blobs_per_class, True, use_cv2)
        loose: List[_Blob] = []
        for b in blobs:
            if b.posts is not None and b.area_sub >= min_sub:
                u_l, u_r = b.posts
                conf = min(1.0, b.area_sub / float(4 * min_sub))
                out.append(det(0.5 * (u_l + u_r), b.v_c, b.width, b.height, conf, u_l, u_r))
            else:
                loose.append(b)

        paired = []
        for a, b in _pair_posts([b for b in loose if b.post_like]):
            area = a.area_sub + b.area_sub
            if area < min_sub:
                continue
            paired.extend((a, b))
            v_c = (a.v_c * a.area_sub + b.v_c * b.area_sub) / float(area)
            out.append(
                det(
                    0.5 * (a.u_c + b.u_c),
                    v_c,
                    b.u_max - a.u_min,
                    max(a.v_max, b.v_max) - min(a.v_min, b.v_min),
                    min(1.0, area / float(4 * min_sub)),
                    a.u_c,
                    b.u_c,
                )
            )

        for b in loose:
            if any(b is p for p in paired) or b.area_sub < min_sub:
                continue
            # Single post / lone blob: low confidence so it cannot pull an established
            # gate centre sideways onto itself.
            conf = min(0.30, 0.25 * (b.area_sub / float(4 * min_sub)))
            out.append(det(b.u_c, b.v_c, b.width, b.height, conf))

    return out
