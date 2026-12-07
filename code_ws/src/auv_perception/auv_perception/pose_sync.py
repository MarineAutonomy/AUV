"""Time-synchronized NED pose history and sensor-to-world frame transforms.

All world coordinates use the AUV's magnetic NED navigation frame:
  +X = North (m), +Y = East (m), +Z = Down / depth (m)
  ZYX Euler angles (roll, pitch, yaw), matching auv_3d_pid_control.

Body / sensor local frame convention:
  +X = forward, +Y = starboard (right), +Z = down.
"""

from __future__ import annotations

from bisect import bisect_left
from dataclasses import dataclass
import math
from typing import List, Optional, Tuple


def wrap_to_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def euler_from_quat(x: float, y: float, z: float, w: float) -> Tuple[float, float, float]:
    """ZYX Euler (roll, pitch, yaw) from quaternion, matching controller_pid_node."""
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def rot_zyx(
    roll: float, pitch: float, yaw: float
) -> Tuple[
    Tuple[float, float, float],
    Tuple[float, float, float],
    Tuple[float, float, float],
]:
    """3x3 rotation matrix R (local -> parent) for ZYX intrinsic Euler angles."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def mat_vec(
    R: Tuple[
        Tuple[float, float, float],
        Tuple[float, float, float],
        Tuple[float, float, float],
    ],
    v: Tuple[float, float, float],
) -> Tuple[float, float, float]:
    return (
        R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2],
        R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2],
        R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2],
    )


def mat_t_vec(
    R: Tuple[
        Tuple[float, float, float],
        Tuple[float, float, float],
        Tuple[float, float, float],
    ],
    v: Tuple[float, float, float],
) -> Tuple[float, float, float]:
    """Compute R^T @ v (parent -> local)."""
    return (
        R[0][0] * v[0] + R[1][0] * v[1] + R[2][0] * v[2],
        R[0][1] * v[0] + R[1][1] * v[1] + R[2][1] * v[2],
        R[0][2] * v[0] + R[1][2] * v[1] + R[2][2] * v[2],
    )


@dataclass(frozen=True)
class TimedPose:
    t: float
    x: float
    y: float
    z: float
    roll: float
    pitch: float
    yaw: float


@dataclass(frozen=True)
class SensorExtrinsics:
    """Sensor mounting pose in the AUV body frame (+X fwd, +Y stbd, +Z down)."""

    dx: float = 0.0
    dy: float = 0.0
    dz: float = 0.0
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    yaw_deg: float = 0.0

    def rotation_body_from_sensor(
        self,
    ) -> Tuple[
        Tuple[float, float, float],
        Tuple[float, float, float],
        Tuple[float, float, float],
    ]:
        return rot_zyx(
            math.radians(self.roll_deg),
            math.radians(self.pitch_deg),
            math.radians(self.yaw_deg),
        )


def sensor_origin_ned(pose: TimedPose, extr: SensorExtrinsics) -> Tuple[float, float, float]:
    """World NED position of the sensor origin at the given vehicle pose."""
    R_wb = rot_zyx(pose.roll, pose.pitch, pose.yaw)
    bx, by, bz = mat_vec(R_wb, (extr.dx, extr.dy, extr.dz))
    return (pose.x + bx, pose.y + by, pose.z + bz)


def sensor_point_to_ned(
    pose: TimedPose,
    extr: SensorExtrinsics,
    p_sensor: Tuple[float, float, float],
) -> Tuple[float, float, float]:
    """Transform a 3D point in sensor coordinates into world NED."""
    R_bs = extr.rotation_body_from_sensor()
    px_b, py_b, pz_b = mat_vec(R_bs, p_sensor)
    p_body = (px_b + extr.dx, py_b + extr.dy, pz_b + extr.dz)
    R_wb = rot_zyx(pose.roll, pose.pitch, pose.yaw)
    wx, wy, wz = mat_vec(R_wb, p_body)
    return (pose.x + wx, pose.y + wy, pose.z + wz)


def sensor_ray_to_ned(
    pose: TimedPose,
    extr: SensorExtrinsics,
    ray_sensor: Tuple[float, float, float],
) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
    """Transform a direction vector in sensor coordinates into (origin_ned, unit_dir_ned)."""
    norm = math.sqrt(
        ray_sensor[0] * ray_sensor[0]
        + ray_sensor[1] * ray_sensor[1]
        + ray_sensor[2] * ray_sensor[2]
    )
    if norm < 1e-9:
        raise ValueError("Zero-length sensor ray")
    unit_s = (ray_sensor[0] / norm, ray_sensor[1] / norm, ray_sensor[2] / norm)
    R_bs = extr.rotation_body_from_sensor()
    dir_b = mat_vec(R_bs, unit_s)
    R_wb = rot_zyx(pose.roll, pose.pitch, pose.yaw)
    dir_w = mat_vec(R_wb, dir_b)
    origin_w = sensor_origin_ned(pose, extr)
    return origin_w, dir_w


def stamp_to_sec(stamp_msg, fallback: float) -> float:
    """builtin_interfaces/Time -> seconds; `fallback` when the publisher left the stamp at 0."""
    s = float(getattr(stamp_msg, "sec", 0)) + 1e-9 * float(getattr(stamp_msg, "nanosec", 0))
    return s if s > 0.0 else fallback


def timed_pose_from_odometry(msg, fallback_t: float) -> TimedPose:
    """nav_msgs/Odometry (NED pose, as published by auv_navigation) -> TimedPose."""
    q = msg.pose.pose.orientation
    roll, pitch, yaw = euler_from_quat(float(q.x), float(q.y), float(q.z), float(q.w))
    pos = msg.pose.pose.position
    return TimedPose(
        t=stamp_to_sec(msg.header.stamp, fallback_t),
        x=float(pos.x),
        y=float(pos.y),
        z=float(pos.z),
        roll=roll,
        pitch=pitch,
        yaw=yaw,
    )


class PoseHistoryBuffer:
    """Ring buffer of timestamped NED poses for sensor motion compensation."""

    def __init__(self, max_samples: int = 600, max_slop_s: float = 0.35) -> None:
        self._max_samples = max(2, int(max_samples))
        self._max_slop_s = max(0.0, float(max_slop_s))
        self._times: List[float] = []
        self._poses: List[TimedPose] = []

    def __len__(self) -> int:
        return len(self._poses)

    @property
    def latest(self) -> Optional[TimedPose]:
        return self._poses[-1] if self._poses else None

    def push(self, pose: TimedPose) -> None:
        if self._times and pose.t < self._times[-1] - 5.0:
            self._times.clear()
            self._poses.clear()

        idx = bisect_left(self._times, pose.t)
        if idx < len(self._times) and abs(self._times[idx] - pose.t) < 1e-6:
            self._times[idx] = pose.t
            self._poses[idx] = pose
        else:
            self._times.insert(idx, pose.t)
            self._poses.insert(idx, pose)

        if len(self._poses) > self._max_samples:
            drop = len(self._poses) - self._max_samples
            del self._times[:drop]
            del self._poses[:drop]

    def at(self, t: float) -> Optional[TimedPose]:
        """Interpolate pose at timestamp t (s). Returns None if outside buffer +/- max_slop_s."""
        if not self._poses:
            return None
        if t <= self._times[0]:
            if self._times[0] - t <= self._max_slop_s:
                p = self._poses[0]
                return TimedPose(t, p.x, p.y, p.z, p.roll, p.pitch, p.yaw)
            return None
        if t >= self._times[-1]:
            dt = t - self._times[-1]
            if dt <= self._max_slop_s:
                if len(self._poses) >= 2:
                    p0, p1 = self._poses[-2], self._poses[-1]
                    span = p1.t - p0.t
                    if span > 1e-3:
                        vx = (p1.x - p0.x) / span
                        vy = (p1.y - p0.y) / span
                        vz = (p1.z - p0.z) / span
                        wz = wrap_to_pi(p1.yaw - p0.yaw) / span
                        return TimedPose(
                            t=t,
                            x=p1.x + vx * dt,
                            y=p1.y + vy * dt,
                            z=p1.z + vz * dt,
                            roll=p1.roll,
                            pitch=p1.pitch,
                            yaw=wrap_to_pi(p1.yaw + wz * dt),
                        )
                p = self._poses[-1]
                return TimedPose(t, p.x, p.y, p.z, p.roll, p.pitch, p.yaw)
            return None

        idx = bisect_left(self._times, t)
        p0 = self._poses[idx - 1]
        p1 = self._poses[idx]
        span = p1.t - p0.t
        if span <= 1e-9:
            return p1
        alpha = (t - p0.t) / span
        return TimedPose(
            t=t,
            x=p0.x + alpha * (p1.x - p0.x),
            y=p0.y + alpha * (p1.y - p0.y),
            z=p0.z + alpha * (p1.z - p0.z),
            roll=wrap_to_pi(p0.roll + alpha * wrap_to_pi(p1.roll - p0.roll)),
            pitch=wrap_to_pi(p0.pitch + alpha * wrap_to_pi(p1.pitch - p0.pitch)),
            yaw=wrap_to_pi(p0.yaw + alpha * wrap_to_pi(p1.yaw - p0.yaw)),
        )
