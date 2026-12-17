#!/usr/bin/env python3
"""Kinematic EKF for the AUV: same topics/sensors as auv_navigation; filter core in navigation.*."""

import os
import threading
import time

# Tiny EKF matrices do not benefit from a BLAS thread pool. Leaving the default
# pool enabled starts several spin-wait threads and delays sensor callbacks.
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("NUMEXPR_NUM_THREADS", "1")

import numpy as np
import rclpy
from dvl_msgs.msg import DVL, DVLDR
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sbg_driver.msg import SbgEkfQuat, SbgImuData
from sensor_msgs.msg import Imu, JointState, Range
from std_msgs.msg import Bool, Float64MultiArray, String
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from navigation.ekf_nav import NavEKF
from navigation.filter_ready import FilterReadyConfig, evaluate_filter_ready
from navigation.imu_enu_to_ned import imu_enu_to_ned
from navigation.nav_depth_altitude import (
    altitude_outlier,
    altitude_to_depth,
    corrected_altitude,
    floor_cov,
    tilt_magnitude_rad,
)
from navigation.nav_kinematics import (
    eul_to_rotm,
    eul_to_quat,
    quat_to_eul,
    quat_to_rotm,
    roll_pitch_diverged,
    ssa,
)
from navigation.nav_observations import (
    jacobian_dr_position,
    jacobian_dvl,
    jacobian_encoders,
    jacobian_imu_numerical,
    predict_dr_position,
    predict_dvl_body,
    predict_imu,
)
from navigation.read_config import read_vessel_data


def calculate_threshold(dt, n_actuators):
    th = np.full(15 + n_actuators, np.inf)
    omg_der_var = 0.1 ** 2
    acc_der_var = 0.5 ** 2
    cov = np.zeros((6, 6))
    cov[0:3, 0:3] = omg_der_var * np.eye(3)
    cov[3:6, 3:6] = acc_der_var * np.eye(3)
    return th, cov


def _joint_values_ordered(msg: JointState, names, field: str):
    arr = getattr(msg, field)
    return np.array([arr[msg.name.index(n)] for n in names])


def _imu_covariance_9x9(msg: Imu, sensor: dict) -> np.ndarray:
    if sensor.get("use_custom_covariance"):
        cc = sensor["custom_covariance"]
        R = np.zeros((9, 9))
        R[0:3, 0:3] = np.array(cc["orientation_covariance"]).reshape(3, 3)
        R[3:6, 3:6] = np.array(cc["angular_velocity_covariance"]).reshape(3, 3)
        R[6:9, 6:9] = np.array(cc["linear_acceleration_covariance"]).reshape(3, 3)
        return R
    R = np.zeros((9, 9))
    for block, src, key, default_v in [
        (slice(0, 3), msg.orientation_covariance, "default_orientation_variance", 0.05),
        (slice(3, 6), msg.angular_velocity_covariance, "default_gyro_variance", 0.02),
        (slice(6, 9), msg.linear_acceleration_covariance, "default_accel_variance", 0.1),
    ]:
        arr = np.array(src)
        if len(arr) >= 9 and arr[0] >= 0:
            R[block, block] = arr.reshape(3, 3)
        else:
            v = float(sensor.get(key, default_v))
            R[block, block] = np.eye(3) * v
    return R


class NavigationFilterNode(Node):
    def __init__(self, vessel, ekf: NavEKF, th=None, apply_prefix=False, vessel_file=None):
        super().__init__("navigation")

        self.vessel = vessel
        try:
            assert "agents" in self.vessel and len(self.vessel["agents"]) > 0
            assert "id" in self.vessel["agents"][0]
            assert "name" in self.vessel["agents"][0]
            assert "sensors" in self.vessel["agents"][0]
            assert len(self.vessel["agents"][0]["sensors"]) > 0
        except AssertionError as e:
            self.get_logger().error(f"Vessel configuration error: {e}")
            raise

        self.vessel_id = vessel["agents"][0]["id"]
        self.vessel_name = vessel["agents"][0]["name"]

        if apply_prefix:
            try:
                self.topic_prefix = vessel["agents"][0]["prefix"]
            except Exception:
                self.topic_prefix = None
            if self.topic_prefix is None or str(self.topic_prefix).strip() == "":
                self.topic_prefix = f"{self.vessel_name}_{self.vessel_id:02d}"
            self.get_logger().info(f"Topic prefix: {self.topic_prefix}")
        else:
            self.topic_prefix = ""

        self.ekf = ekf
        self._ekf_lock = threading.Lock()
        self.first_imu_flag = True
        self.first_pos_flag = True
        self.n_state = ekf.n_states

        self._imu_init_yaw = None
        self._imu_latest_yaw = None
        self._imu_latest_eul = None  # [roll, pitch, yaw] rad, magnetic NED
        self._dvl_dr_R_to_ned = None
        self._dvl_dr_origin = None
        self._dvl_dr_initialized = False
        self._dvl_dr_init_time = None
        self._last_dvl_lock_t: float | None = None
        self._depth_seeded = False
        self._filter_ready_cfg = FilterReadyConfig(
            dvl_lock_timeout_s=float(vessel.get("dvl_lock_timeout_s", 2.0))
        )
        self._last_filter_ready = False

        # Live-run KF: capture body gyro bias at IMU init (raw gyro while quat is level).
        self._gyro_bias = None  # np.ndarray shape (3,)
        self._gyro_bias_ready = False
        self._gyro_bias_sum = np.zeros(3)
        self._gyro_bias_count = 0
        self._gyro_bias_samples = int(vessel.get("gyro_bias_samples", 25))

        # Live-run KF: depth from altitude z = alt0 − alt (float ≈ 0).
        # Per-sensor alt0 (Ping vs DVL mount heights differ).
        self._depth_from_altitude = bool(vessel.get("depth_from_altitude", True))
        self._use_dvl_altitude = bool(vessel.get("use_dvl_altitude", True))
        self._alt0_by_sensor: dict[str, float] = {}
        self._altitude_origin_set = False
        self._last_good_z = None
        self._tilt_gate_rad = float(vessel.get("altitude_tilt_gate_deg", 12.0)) * (np.pi / 180.0)
        self._altitude_use_cos = bool(vessel.get("altitude_cos_correction", True))
        self._r_floor_dvl_vel = float(vessel.get("dvl_velocity_r_floor", 1e-4))
        self._r_floor_dvl_dr = float(vessel.get("dvl_dr_r_floor", 1e-3))
        self._dvl_dr_xy_only = bool(vessel.get("dvl_dr_xy_only", True))
        # Zero ∂h/∂Θ on DR so position residuals cannot yank Euler.
        self._dvl_dr_position_only_h = bool(vessel.get("dvl_dr_position_only_h", True))
        self._ungate_dvl_velocity = bool(vessel.get("ungate_dvl_velocity", True))
        # DVL DR XY is position truth in the handshake NED frame — do not gate it away.
        self._ungate_dvl_dr = bool(vessel.get("ungate_dvl_dr", True))
        # Hard-lock KF North/East to transformed DVL_DR (same idea as force_altitude_depth).
        self._force_dvl_dr_xy = bool(vessel.get("force_dvl_dr_xy", True))
        xy_snap = vessel.get("dvl_dr_xy_snap_m", 0.35)
        self._dvl_dr_xy_snap_m = (
            None if xy_snap is None or xy_snap is False else float(xy_snap)
        )
        # SBG/AHRS is attitude truth — never let gated KF leave roll/pitch stuck.
        self._force_imu_attitude = bool(vessel.get("force_imu_attitude", True))
        self._ungate_imu = bool(vessel.get("ungate_imu", True))
        # Altitude→z must not gate-lock (same failure mode as attitude after thrash).
        self._ungate_altitude_depth = bool(vessel.get("ungate_altitude_depth", True))
        self._force_altitude_depth = bool(vessel.get("force_altitude_depth", True))
        z_snap = vessel.get("altitude_depth_snap_m", 0.5)
        self._altitude_depth_snap_m = (
            None if z_snap is None or z_snap is False else float(z_snap)
        )
        # Reject DVL/Ping altitude spikes that previously yanked KF z to ~2.7 m mid-dive.
        self._altitude_max_step_m = float(vessel.get("altitude_max_step_m", 0.35))
        self._altitude_max_rate_mps = float(vessel.get("altitude_max_rate_mps", 0.80))
        self._last_alt_by_sensor: dict[str, float] = {}
        self._last_alt_t_by_sensor: dict[str, float] = {}
        snap_deg = vessel.get("attitude_snap_deg", 20.0)
        self._attitude_snap_rad = (
            None
            if snap_deg is None or snap_deg is False
            else float(snap_deg) * (np.pi / 180.0)
        )

        self._sbg_latest_quat = None
        self._sbg_quat_lock = threading.Lock()
        self._imu_yaw_lock = threading.Lock()

        g = vessel.get("mahalanobis_gate")
        if g is None or g is False or (isinstance(g, str) and g.strip().lower() in ("", "none", "false")):
            self.mahalanobis_gate = None
        else:
            self.mahalanobis_gate = float(g)

        pool_depth = vessel.get("pool_depth")
        dvl_depth = vessel.get("dvl_depth_from_surface")

        if pool_depth is not None and dvl_depth is not None:
            self._dvl_surface_offset = float(dvl_depth)
            self.seabed_z_ned = float(pool_depth) - self._dvl_surface_offset
            self.get_logger().info(
                f"Pool depth={pool_depth}m, DVL submersion={dvl_depth}m "
                f"→ seabed_z_ned={self.seabed_z_ned:.3f}m, "
                f"depth sensor offset={-self._dvl_surface_offset:.3f}m"
            )
        elif vessel.get("seabed_z_ned") is not None:
            self.seabed_z_ned = float(vessel["seabed_z_ned"])
            self._dvl_surface_offset = 0.0
            self.get_logger().info(
                f"Using legacy seabed_z_ned={self.seabed_z_ned}m (no DVL surface offset)"
            )
        else:
            self.seabed_z_ned = None
            self._dvl_surface_offset = 0.0

        self._has_ping_range = any(
            s.get("sensor_type") == "PING_RANGE" for s in self.vessel["agents"][0]["sensors"]
        )
        if self._has_ping_range and self.seabed_z_ned is None and not self._depth_from_altitude:
            raise ValueError(
                "vessel_data.yml: set depth_from_altitude: true, or provide "
                "pool_depth + dvl_depth_from_surface (or legacy seabed_z_ned) for PING_RANGE."
            )
        if self._depth_from_altitude:
            self.get_logger().info(
                "Depth from altitude enabled: body z = alt0 − alt "
                f"(tilt-gated, cos-corrected); use_dvl_altitude={self._use_dvl_altitude}."
            )

        for sensor in self.vessel["agents"][0]["sensors"]:
            st = sensor["sensor_type"]
            topic = self._sensor_topic(sensor, apply_prefix)

            if st == "IMU":
                # SBG publishes ENU on /imu/data (use_enu:=true). Convert here and
                # republish NED on sensor_topic (/imu/data/ned) so echo/plots/EKF all work
                # without a separate imu_enu_to_ned process.
                ned_topic = topic
                enu_topic = str(sensor.get("enu_topic", "/imu/data"))
                if apply_prefix and not enu_topic.startswith("/"):
                    enu_topic = f"/{self.topic_prefix}/{enu_topic}"
                elif apply_prefix and enu_topic.startswith("/"):
                    enu_topic = f"/{self.topic_prefix}{enu_topic}"

                self._imu_ned_pub = self.create_publisher(Imu, ned_topic, 10)

                def imu_enu_cb(msg, s=sensor):
                    ned = imu_enu_to_ned(msg)
                    self._imu_ned_pub.publish(ned)
                    self.imu_callback(ned, s)

                self.create_subscription(Imu, enu_topic, imu_enu_cb, 10)
                self.get_logger().info(f"IMU ENU→NED: {enu_topic} → {ned_topic} (in-process)")

            elif st == "IMU_SBG":
                quat_topic = sensor.get("quat_topic", "/sbg/ekf_quat")
                if apply_prefix:
                    if quat_topic.startswith("/"):
                        quat_topic = f"/{self.topic_prefix}{quat_topic}"
                    else:
                        quat_topic = f"/{self.topic_prefix}/{quat_topic}"

                def sbg_quat_cb(msg):
                    with self._sbg_quat_lock:
                        self._sbg_latest_quat = msg

                self.create_subscription(SbgEkfQuat, quat_topic, sbg_quat_cb, 10)

                def sbg_imu_cb(msg, s=sensor):
                    self.sbg_imu_callback(msg, s)

                self.create_subscription(SbgImuData, topic, sbg_imu_cb, 10)
                self.get_logger().info(
                    f"IMU_SBG: imu_data={topic}, ekf_quat={quat_topic}"
                )

            elif st == "DVL":

                def dvl_msg_cb(msg, s=sensor):
                    self.dvl_a50_callback(msg, s)

                # DVL drivers commonly publish BEST_EFFORT; match QoS to avoid dropping all messages.
                self.create_subscription(DVL, topic, dvl_msg_cb, qos_profile_sensor_data)

            elif st == "DVL_DR":

                def dr_cb(msg, s=sensor):
                    self.dvl_dr_callback(msg, s)

                # DVL DR is also typically BEST_EFFORT.
                self.create_subscription(DVLDR, topic, dr_cb, qos_profile_sensor_data)

            elif st == "encoders":
                field = sensor.get("value_field", "position")

                def enc_cb(msg, s=sensor, f=field):
                    self.encoders_callback(msg, s, f)

                self.create_subscription(JointState, topic, enc_cb, 10)

            elif st == "ARDUINO_DEPTH":
                self.get_logger().warn(
                    "ARDUINO_DEPTH ignored — pressure is not used in the navigation EKF."
                )

            elif st == "PING_RANGE":

                def ping_cb(msg, s=sensor):
                    self.ping_range_callback(msg, s)

                self.create_subscription(Range, topic, ping_cb, 10)

            else:
                self.get_logger().warn(f"Unknown sensor_type '{st}', skipping.")

        odom_name = vessel["agents"][0].get("odometry_topic", "navigation/odometry")
        state_name = vessel["agents"][0].get("state_topic", "navigation/state")
        if apply_prefix:
            self.odom_topic = f"/{self.topic_prefix}/{odom_name}"
            self.state_topic = f"/{self.topic_prefix}/{state_name}"
        else:
            self.odom_topic = odom_name if odom_name.startswith("/") else f"/{odom_name}"
            self.state_topic = state_name if state_name.startswith("/") else f"/{state_name}"

        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 10)
        self.state_pub = self.create_publisher(Float64MultiArray, self.state_topic, 10)

        ready_name = vessel["agents"][0].get("filter_ready_topic", "navigation/filter_ready")
        status_name = vessel["agents"][0].get("nav_status_topic", "navigation/status")
        if apply_prefix:
            self.filter_ready_topic = f"/{self.topic_prefix}/{ready_name}"
            self.nav_status_topic = f"/{self.topic_prefix}/{status_name}"
        else:
            self.filter_ready_topic = (
                ready_name if ready_name.startswith("/") else f"/{ready_name}"
            )
            self.nav_status_topic = (
                status_name if status_name.startswith("/") else f"/{status_name}"
            )
        latch_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.filter_ready_pub = self.create_publisher(Bool, self.filter_ready_topic, latch_qos)
        self.nav_status_pub = self.create_publisher(String, self.nav_status_topic, latch_qos)
        # Fail-closed until stages complete.
        ready0 = Bool()
        ready0.data = False
        self.filter_ready_pub.publish(ready0)
        st0 = String()
        st0.data = "stage=waiting_imu_init ready=false"
        self.nav_status_pub.publish(st0)

        self.create_timer(float(self.vessel["time_step"]), self.update_odometry)

        self.dt = float(self.vessel["time_step"])
        self.th = th
        if vessel_file:
            self.get_logger().info(f"Vessel data file: {vessel_file}")
        self.get_logger().info(f"Publishing odometry: {self.odom_topic}")
        self.get_logger().info(
            f"Filter ready: {self.filter_ready_topic} status: {self.nav_status_topic}"
        )

    def _sensor_topic(self, sensor, apply_prefix):
        if "sensor_topic" not in sensor:
            defaults = {
                "IMU": "/imu/data/ned",
                "IMU_SBG": "/sbg/imu_data",
                "DVL": "/dvl/data",
                "DVL_DR": "/dvl/position",
                "encoders": "/actuator_feedback",
                "PING_RANGE": "/ping1d/range",
            }
            rel = defaults.get(sensor["sensor_type"], "/sensor")
        else:
            rel = sensor["sensor_topic"]
        if not apply_prefix:
            return rel if rel.startswith("/") else f"/{rel}"
        if rel.startswith("/"):
            return f"/{self.topic_prefix}{rel}"
        return f"/{self.topic_prefix}/{rel}"

    def encoders_callback(self, msg, sensor, field: str):
        names = sensor["actuator_names"]
        y_encoders = _joint_values_ordered(msg, names, field)[:, np.newaxis]
        var = sensor.get("default_variance", [0.01] * len(names))
        R_encoders = np.diag(var)
        n_act = len(names)
        H = jacobian_encoders(self.n_state, n_act)
        with self._ekf_lock:
            xv = self.ekf.x.flatten()
            h_x = xv[15 : 15 + n_act].reshape(-1, 1)
            self.ekf.update(
                y_encoders,
                H,
                R_encoders,
                h_x,
                threshold=self.th,
                imu_ssa=False,
                mahalanobis_gate=self.mahalanobis_gate,
            )

    def _accumulate_gyro_bias(self, gyro_raw: np.ndarray) -> None:
        if self._gyro_bias_ready:
            return
        self._gyro_bias_sum += np.asarray(gyro_raw, dtype=float).reshape(3)
        self._gyro_bias_count += 1
        if self._gyro_bias_count >= max(1, self._gyro_bias_samples):
            self._gyro_bias = self._gyro_bias_sum / float(self._gyro_bias_count)
            self._gyro_bias_ready = True
            self.get_logger().info(
                "Gyro bias captured at IMU init: "
                f"[{self._gyro_bias[0]:+.4f}, {self._gyro_bias[1]:+.4f}, {self._gyro_bias[2]:+.4f}] rad/s"
            )

    def _debias_gyro(self, gyro_raw: np.ndarray) -> np.ndarray:
        g = np.asarray(gyro_raw, dtype=float).reshape(3)
        if self._gyro_bias is not None:
            return g - self._gyro_bias
        return g

    def _imu_gate(self):
        """Mahalanobis gate for IMU; None when ungated / AHRS-forced."""
        if self._ungate_imu or self._force_imu_attitude:
            return None
        return self.mahalanobis_gate

    def _lock_attitude_to_imu(self, imu_eul: np.ndarray, imu_omg: np.ndarray) -> None:
        """Write AHRS attitude (+ rates) into the filter so odom cannot stick off IMU."""
        for i in range(3):
            self.ekf.x[3 + i, 0] = ssa(float(imu_eul[i]))
        self.ekf.x[9:12, 0] = np.asarray(imu_omg, dtype=float).reshape(3)

    def _maybe_snap_or_force_attitude(self, imu_eul: np.ndarray, imu_omg: np.ndarray) -> None:
        if self._force_imu_attitude:
            self._lock_attitude_to_imu(imu_eul, imu_omg)
            return
        if roll_pitch_diverged(
            float(self.ekf.x[3, 0]),
            float(self.ekf.x[4, 0]),
            float(imu_eul[0]),
            float(imu_eul[1]),
            self._attitude_snap_rad,
        ):
            self.get_logger().warn(
                "KF roll/pitch diverged from IMU — snapping attitude to AHRS",
                throttle_duration_sec=2.0,
            )
            self._lock_attitude_to_imu(imu_eul, imu_omg)

    def imu_callback(self, msg, sensor):
        imu_quat = np.array([msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z])
        imu_eul = quat_to_eul(imu_quat)
        with self._imu_yaw_lock:
            self._imu_latest_yaw = float(imu_eul[2])
            self._imu_latest_eul = imu_eul.copy()
        imu_acc = np.array(
            [msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z]
        )
        imu_omg_raw = np.array(
            [msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z]
        )
        if self.first_imu_flag or not self._gyro_bias_ready:
            self._accumulate_gyro_bias(imu_omg_raw)
        imu_omg = self._debias_gyro(imu_omg_raw)
        imu_acc = imu_acc - quat_to_rotm(imu_quat).T @ np.array([0, 0, -9.81])
        y_imu = np.concatenate((imu_eul, imu_omg, imu_acc))[:, np.newaxis]

        r_bs_b = np.array(sensor["sensor_location"])
        Theta_bs = np.array(sensor["sensor_orientation"])
        R_imu = floor_cov(_imu_covariance_9x9(msg, sensor), 1e-8)
        with self._ekf_lock:
            xv = self.ekf.x.flatten()
            H = jacobian_imu_numerical(xv, r_bs_b, Theta_bs, self.n_state)

            if self.first_pos_flag or self.first_imu_flag:
                self.ekf.x[3:6] = y_imu[0:3]
                self.ekf.x[9:12] = y_imu[3:6]
                self.ekf.x[12:15] = y_imu[6:9]
                if self.first_imu_flag:
                    self._imu_init_yaw = float(imu_eul[2])
                    self.get_logger().info(
                        f"IMU init yaw (magnetic NED): {np.degrees(self._imu_init_yaw):.1f} deg"
                    )
                    self.first_imu_flag = False
            else:
                h_x = predict_imu(xv, r_bs_b, Theta_bs).reshape(-1, 1)
                self.ekf.update(
                    y_imu,
                    H,
                    R_imu,
                    h_x,
                    threshold=self.th,
                    imu_ssa=True,
                    mahalanobis_gate=self._imu_gate(),
                )
                self._maybe_snap_or_force_attitude(imu_eul, imu_omg)

    def sbg_imu_callback(self, msg: SbgImuData, sensor: dict):
        with self._sbg_quat_lock:
            quat_msg = self._sbg_latest_quat
        if quat_msg is None:
            return

        q = quat_msg.quaternion
        imu_quat = np.array([q.w, q.x, q.y, q.z])
        imu_eul = quat_to_eul(imu_quat)
        with self._imu_yaw_lock:
            self._imu_latest_yaw = float(imu_eul[2])
            self._imu_latest_eul = imu_eul.copy()

        imu_omg_raw = np.array([msg.gyro.x, msg.gyro.y, msg.gyro.z])
        if self.first_imu_flag or not self._gyro_bias_ready:
            self._accumulate_gyro_bias(imu_omg_raw)
        imu_omg = self._debias_gyro(imu_omg_raw)
        imu_acc = np.array([msg.accel.x, msg.accel.y, msg.accel.z])
        imu_acc = imu_acc - quat_to_rotm(imu_quat).T @ np.array([0, 0, -9.81])

        y_imu = np.concatenate((imu_eul, imu_omg, imu_acc))[:, np.newaxis]

        r_bs_b = np.array(sensor["sensor_location"])
        Theta_bs = np.array(sensor["sensor_orientation"])
        R_imu = floor_cov(self._sbg_imu_covariance(quat_msg, sensor), 1e-8)

        with self._ekf_lock:
            xv = self.ekf.x.flatten()
            H = jacobian_imu_numerical(xv, r_bs_b, Theta_bs, self.n_state)

            if self.first_pos_flag or self.first_imu_flag:
                self.ekf.x[3:6] = y_imu[0:3]
                self.ekf.x[9:12] = y_imu[3:6]
                self.ekf.x[12:15] = y_imu[6:9]
                if self.first_imu_flag:
                    self._imu_init_yaw = float(imu_eul[2])
                    self.get_logger().info(
                        f"SBG IMU init yaw (NED): {np.degrees(self._imu_init_yaw):.1f} deg"
                    )
                    self.first_imu_flag = False
            else:
                h_x = predict_imu(xv, r_bs_b, Theta_bs).reshape(-1, 1)
                self.ekf.update(
                    y_imu,
                    H,
                    R_imu,
                    h_x,
                    threshold=self.th,
                    imu_ssa=True,
                    mahalanobis_gate=self._imu_gate(),
                )
                self._maybe_snap_or_force_attitude(imu_eul, imu_omg)

    @staticmethod
    def _sbg_imu_covariance(quat_msg: SbgEkfQuat, sensor: dict) -> np.ndarray:
        if sensor.get("use_custom_covariance"):
            cc = sensor["custom_covariance"]
            R = np.zeros((9, 9))
            R[0:3, 0:3] = np.array(cc["orientation_covariance"]).reshape(3, 3)
            R[3:6, 3:6] = np.array(cc["angular_velocity_covariance"]).reshape(3, 3)
            R[6:9, 6:9] = np.array(cc["linear_acceleration_covariance"]).reshape(3, 3)
            return R
        R = np.zeros((9, 9))
        acc = quat_msg.accuracy
        ori_var = np.array([acc.x, acc.y, acc.z]) ** 2
        R[0:3, 0:3] = np.diag(ori_var)
        gyro_var = float(sensor.get("default_gyro_variance", 0.02))
        R[3:6, 3:6] = np.eye(3) * gyro_var
        accel_var = float(sensor.get("default_accel_variance", 0.1))
        R[6:9, 6:9] = np.eye(3) * accel_var
        return R

    def dvl_a50_callback(self, msg: DVL, sensor: dict):
        # Record bottom lock as soon as a valid velocity report arrives. The
        # altitude and EKF updates below can wait on the filter lock; readiness
        # must not expire just because that work has not finished yet.
        velocity_valid = bool(msg.velocity_valid)
        if velocity_valid:
            self._last_dvl_lock_t = time.monotonic()

        # Altitude→depth only with bottom lock (same report as velocity_valid).
        if (
            self._depth_from_altitude
            and self._use_dvl_altitude
            and velocity_valid
            and np.isfinite(msg.altitude)
            and float(msg.altitude) > 0.05
        ):
            self._altitude_depth_update(
                float(msg.altitude),
                sensor,
                sensor_key="DVL",
                var=float(sensor.get("default_altitude_variance", 0.002)),
            )

        if not velocity_valid:
            return
        y = np.array([[msg.velocity.x], [msg.velocity.y], [msg.velocity.z]])
        r_bs_b = np.array(sensor["sensor_location"])
        Theta_bs = np.array(sensor["sensor_orientation"])
        if len(msg.covariance) >= 9:
            R = np.array(msg.covariance, dtype=float).reshape(3, 3)
        elif sensor.get("use_custom_covariance"):
            R = np.array(sensor["custom_covariance"]["velocity_covariance"]).reshape(3, 3)
        else:
            v = float(sensor.get("default_velocity_variance", 0.05))
            fom_scale = float(sensor.get("fom_variance_scale", 0.0))
            if fom_scale > 0.0 and msg.fom > 0.0:
                v = max(v, fom_scale * float(msg.fom) ** 2)
            R = np.eye(3) * v
        # Live-run: tiny R + Mahalanobis gate rejected DVL forever → free-run Z/vel.
        R = floor_cov(R, self._r_floor_dvl_vel)
        gate = None if self._ungate_dvl_velocity else self.mahalanobis_gate
        with self._ekf_lock:
            xv = self.ekf.x.flatten()
            H = jacobian_dvl(xv, r_bs_b, Theta_bs, self.n_state)
            h_x = predict_dvl_body(xv, r_bs_b, Theta_bs).reshape(-1, 1)
            self.ekf.update(
                y,
                H,
                R,
                h_x,
                threshold=self.th,
                imu_ssa=False,
                mahalanobis_gate=gate,
            )

    def _dvl_dr_to_ned(self, raw: np.ndarray) -> np.ndarray:
        """Rotate DVL DR position from dvl_reset into magnetic NED (GCS) using handshake R."""
        if self._dvl_dr_R_to_ned is None or self._dvl_dr_origin is None:
            return raw
        local = raw - self._dvl_dr_origin
        return self._dvl_dr_R_to_ned @ local

    def dvl_dr_callback(self, msg: DVLDR, sensor: dict):
        y_raw = np.array([msg.position.x, msg.position.y, msg.position.z])
        r_bs_b = np.array(sensor["sensor_location"])
        Theta_bs = np.array(sensor["sensor_orientation"])
        std = float(msg.pos_std)
        base = max(std**2, float(sensor.get("min_position_variance", 1e-4)))
        scale = float(sensor.get("position_variance_scale", 1.0))
        scale = max(scale, 1e-6)
        drift_rate = float(sensor.get("dr_drift_rate", 0.0))
        if self._dvl_dr_init_time is not None and drift_rate > 0:
            elapsed = (self.get_clock().now().nanoseconds - self._dvl_dr_init_time) * 1e-9
            base += drift_rate * elapsed
        R = np.eye(3) * (base * scale)
        if sensor.get("use_custom_covariance"):
            R = np.array(sensor["custom_covariance"]["position_covariance"]).reshape(3, 3)
        R = floor_cov(R, self._r_floor_dvl_dr)

        with self._ekf_lock:
            if not self._dvl_dr_initialized:
                # Defer until IMU attitude + gyro bias are ready (live-run fix).
                if self.first_imu_flag or not self._gyro_bias_ready:
                    self.get_logger().warning(
                        "DVL DR deferred until IMU init + gyro bias are ready.",
                        throttle_duration_sec=2.0,
                    )
                    return
                # DVL DR attitude is body vs dvl_reset (degrees on /dvl/position).
                dvl_eul = np.array(
                    [float(msg.roll), float(msg.pitch), float(msg.yaw)],
                    dtype=float,
                ) * (np.pi / 180.0)
                # Wrap DR yaw relative to IMU yaw to avoid ±180 jumps at handshake.
                with self._imu_yaw_lock:
                    imu_yaw = self._imu_latest_yaw
                if imu_yaw is not None:
                    dvl_eul[2] = float(imu_yaw) + ssa(dvl_eul[2] - float(imu_yaw))
                R_ned_body = None
                with self._sbg_quat_lock:
                    quat_now = self._sbg_latest_quat
                if quat_now is not None:
                    q = quat_now.quaternion
                    sbg_quat = np.array([q.w, q.x, q.y, q.z])
                    R_ned_body = quat_to_rotm(sbg_quat)
                    imu_eul_now = quat_to_eul(sbg_quat)
                else:
                    with self._imu_yaw_lock:
                        imu_eul_now = (
                            None
                            if self._imu_latest_eul is None
                            else self._imu_latest_eul.copy()
                        )
                    if imu_eul_now is not None:
                        R_ned_body = eul_to_rotm(imu_eul_now)
                if R_ned_body is None:
                    self.get_logger().warning(
                        "DVL DR received before IMU attitude; deferring DR init.",
                        throttle_duration_sec=2.0,
                    )
                    return
                R_dr_body = eul_to_rotm(dvl_eul)
                self._dvl_dr_origin = y_raw.copy()
                self._dvl_dr_R_to_ned = R_ned_body @ R_dr_body.T
                imu_eul_deg = np.degrees(imu_eul_now)
                dvl_eul_deg = np.degrees(dvl_eul)
                self.get_logger().info(
                    "DVL DR→NED (XY-only updates): "
                    f"IMU R/P/Y={imu_eul_deg[0]:.1f}/{imu_eul_deg[1]:.1f}/{imu_eul_deg[2]:.1f}°, "
                    f"DVL R/P/Y={dvl_eul_deg[0]:.1f}/{dvl_eul_deg[1]:.1f}/{dvl_eul_deg[2]:.1f}°"
                )
                self._dvl_dr_initialized = True
                self._dvl_dr_init_time = self.get_clock().now().nanoseconds
                y_ned = self._dvl_dr_to_ned(y_raw)
                # Init XY from DR; leave Z to altitude/depth sensors.
                self.ekf.x[0, 0] = float(y_ned[0])
                self.ekf.x[1, 0] = float(y_ned[1])
                if self.first_pos_flag:
                    self.first_pos_flag = False
                self._publish_filter_ready()
            else:
                y_ned = self._dvl_dr_to_ned(y_raw)
                if self._dvl_dr_R_to_ned is not None:
                    Rr = self._dvl_dr_R_to_ned
                    R = floor_cov(Rr @ R @ Rr.T, self._r_floor_dvl_dr)

                # Hard-lock / snap North-East to DVL DR (pool truth in handshake NED).
                xy_err = float(
                    np.hypot(
                        float(self.ekf.x[0, 0]) - float(y_ned[0]),
                        float(self.ekf.x[1, 0]) - float(y_ned[1]),
                    )
                )
                snap_xy = self._force_dvl_dr_xy or (
                    self._dvl_dr_xy_snap_m is not None
                    and xy_err > self._dvl_dr_xy_snap_m
                )
                if snap_xy:
                    # Overwrite North/East with DVL DR; leave velocity to DVL vel updates.
                    self.ekf.x[0, 0] = float(y_ned[0])
                    self.ekf.x[1, 0] = float(y_ned[1])
                    return

                xv = self.ekf.x.flatten()
                H = jacobian_dr_position(
                    xv,
                    r_bs_b,
                    Theta_bs,
                    self.n_state,
                    position_only=self._dvl_dr_position_only_h,
                )
                h_x = predict_dr_position(xv, r_bs_b, Theta_bs).reshape(-1, 1)
                if self._dvl_dr_xy_only:
                    # Live-run: DR Z corrupted depth/attitude → XY position-only H.
                    y = y_ned[0:2].reshape(2, 1)
                    H = H[0:2, :]
                    h_x = h_x[0:2, :]
                    R = R[0:2, 0:2]
                else:
                    y = y_ned.reshape(3, 1)
                gate = None if self._ungate_dvl_dr else self.mahalanobis_gate
                self.ekf.update(
                    y,
                    H,
                    R,
                    h_x,
                    threshold=self.th,
                    imu_ssa=False,
                    mahalanobis_gate=gate,
                )

    def _attitude_for_altitude(self) -> tuple[float, float]:
        with self._imu_yaw_lock:
            eul = None if self._imu_latest_eul is None else self._imu_latest_eul.copy()
        if eul is not None:
            return float(eul[0]), float(eul[1])
        with self._ekf_lock:
            return float(self.ekf.x[3, 0]), float(self.ekf.x[4, 0])

    def _altitude_depth_update(
        self, range_m: float, sensor: dict, *, sensor_key: str, var: float
    ) -> None:
        """Altitude → body NED depth: z_body = alt0[sensor] − alt.

        Observes state x[2] directly (float origin). Do not use sensor lever-arm
        depth here — that fought Ping mount offset after zeroing body z at float.
        """
        if not self._depth_from_altitude:
            return
        _ = sensor  # mount used only for per-sensor alt0 key / future lever-arm models
        roll, pitch = self._attitude_for_altitude()
        tilt = tilt_magnitude_rad(roll, pitch)
        alt = corrected_altitude(range_m, roll, pitch, use_cos=self._altitude_use_cos)
        tilted = tilt > self._tilt_gate_rad

        now = time.monotonic()
        with self._ekf_lock:
            if sensor_key not in self._alt0_by_sensor:
                if tilted or self.first_imu_flag:
                    return
                self._alt0_by_sensor[sensor_key] = float(alt)
                self._last_alt_by_sensor[sensor_key] = float(alt)
                self._last_alt_t_by_sensor[sensor_key] = now
                if not self._altitude_origin_set:
                    self.ekf.x[2, 0] = 0.0
                    self._last_good_z = 0.0
                    self._altitude_origin_set = True
                    self._depth_seeded = True
                    if self.first_pos_flag:
                        self.first_pos_flag = False
                self.get_logger().info(
                    f"Altitude origin [{sensor_key}] alt0={alt:.3f} m "
                    f"(float body depth z≈0 once any altimeter locks)"
                )
                self._publish_filter_ready()
                return

            prev_alt = self._last_alt_by_sensor.get(sensor_key)
            prev_t = self._last_alt_t_by_sensor.get(sensor_key)
            dt = None if prev_t is None else (now - float(prev_t))
            if (not tilted) and altitude_outlier(
                alt,
                prev_alt,
                dt,
                max_step_m=self._altitude_max_step_m,
                max_rate_mps=self._altitude_max_rate_mps,
            ):
                self.get_logger().warn(
                    f"Altitude outlier [{sensor_key}] alt={alt:.3f} "
                    f"(prev={prev_alt:.3f}, dt={0.0 if dt is None else dt:.3f}s) — skipped",
                    throttle_duration_sec=1.0,
                )
                return

            if tilted:
                if self._last_good_z is None:
                    return
                y = np.array([[float(self._last_good_z)]])
                R = np.array([[max(var * 25.0, 0.05)]])
            else:
                z_meas = altitude_to_depth(self._alt0_by_sensor[sensor_key], alt)
                self._last_good_z = float(z_meas)
                self._last_alt_by_sensor[sensor_key] = float(alt)
                self._last_alt_t_by_sensor[sensor_key] = now
                y = np.array([[z_meas]])
                R = np.array([[var]])

            # Body-z observation (matches float zeroing of x[2]).
            z_meas = float(y[0, 0])
            z_err = abs(float(self.ekf.x[2, 0]) - z_meas)
            snap = self._force_altitude_depth or (
                self._altitude_depth_snap_m is not None
                and z_err > self._altitude_depth_snap_m
            )
            if snap:
                # Hard-lock depth to altimeter so gated/free-run Z cannot stick.
                self.ekf.x[2, 0] = z_meas
                self.ekf.x[8, 0] = 0.0  # stop integrating bad heave into depth
                self._depth_seeded = True
                return

            H = np.zeros((1, self.n_state))
            H[0, 2] = 1.0
            h_x = np.array([[float(self.ekf.x[2, 0])]])
            gate = None if self._ungate_altitude_depth else self.mahalanobis_gate
            self.ekf.update(
                y,
                H,
                R,
                h_x,
                threshold=self.th,
                imu_ssa=False,
                mahalanobis_gate=gate,
            )
            self._depth_seeded = True

    def ping_range_callback(self, msg: Range, sensor: dict):
        r = float(msg.range)
        if not np.isfinite(r) or not (float(msg.min_range) <= r <= float(msg.max_range)):
            return
        var = float(sensor.get("default_variance", 0.04))

        # --- Live-run depth origin: z = alt0 − alt (float ≈ 0) ---
        if self._depth_from_altitude:
            self._altitude_depth_update(r, sensor, sensor_key="PING_RANGE", var=var)
            return

        # Legacy seabed − range path (pool_depth configured).
        from navigation.nav_observations import jacobian_range, predict_range

        r_bs_b = np.array(sensor["sensor_location"])
        Theta_bs = np.array(sensor["sensor_orientation"])
        z_sb = float(sensor.get("seabed_z_ned", self.seabed_z_ned))
        y = np.array([[r]])
        R = np.array([[var]])
        with self._ekf_lock:
            xv = self.ekf.x.flatten()

            if self.first_pos_flag or self.first_imu_flag:
                R_nb = eul_to_rotm(
                    np.array([self.ekf.x[3, 0], self.ekf.x[4, 0], self.ekf.x[5, 0]])
                )
                z_sensor = z_sb - r
                z_body = z_sensor - (R_nb @ r_bs_b)[2]
                self.ekf.x[2, 0] = float(z_body)
                self._depth_seeded = True
                if self.first_pos_flag:
                    self.first_pos_flag = False
                self._publish_filter_ready()
            else:
                H = jacobian_range(xv, z_sb, r_bs_b, Theta_bs, self.n_state)
                h_x = np.array([[predict_range(xv, z_sb, r_bs_b, Theta_bs)]])
                self.ekf.update(
                    y,
                    H,
                    R,
                    h_x,
                    threshold=self.th,
                    imu_ssa=False,
                    mahalanobis_gate=self.mahalanobis_gate,
                )
                self._depth_seeded = True

    def _publish_filter_ready(self) -> None:
        flags, status = evaluate_filter_ready(
            imu_init=not self.first_imu_flag,
            gyro_bias=self._gyro_bias_ready,
            last_dvl_lock_t=self._last_dvl_lock_t,
            dr_handshake=self._dvl_dr_initialized,
            depth_seed=self._depth_seeded,
            now=time.monotonic(),
            cfg=self._filter_ready_cfg,
        )
        if flags.ready != self._last_filter_ready:
            self._last_filter_ready = flags.ready
            self.get_logger().info(
                f"filter_ready → {flags.ready} ({flags.waiting_stage()})"
            )
        msg = Bool()
        msg.data = bool(flags.ready)
        self.filter_ready_pub.publish(msg)
        st = String()
        st.data = status
        self.nav_status_pub.publish(st)

    def update_odometry(self):
        u = np.zeros(self.ekf.n_inp)
        with self._ekf_lock:
            self.ekf.predict(u=u, threshold=self.th)

            x = self.ekf.x.flatten().copy()
            P = self.ekf.P.copy()

        odom_msg = Odometry()
        odom_msg.header.stamp = self.get_clock().now().to_msg()
        odom_msg.header.frame_id = "NED"
        odom_msg.child_frame_id = "BODY"
        odom_msg.pose.pose.position.x = float(x[0])
        odom_msg.pose.pose.position.y = float(x[1])
        odom_msg.pose.pose.position.z = float(x[2])
        quat = eul_to_quat(x[3:6])
        odom_msg.pose.pose.orientation = Quaternion(x=quat[1], y=quat[2], z=quat[3], w=quat[0])
        pose_cov = np.zeros(36).reshape(6, 6)
        pose_cov[0:3, 0:3] = P[0:3, 0:3]
        pose_cov[3:6, 3:6] = P[3:6, 3:6]
        odom_msg.pose.covariance = pose_cov.flatten()
        odom_msg.twist.twist.linear.x = float(x[6])
        odom_msg.twist.twist.linear.y = float(x[7])
        odom_msg.twist.twist.linear.z = float(x[8])
        odom_msg.twist.twist.angular.x = float(x[9])
        odom_msg.twist.twist.angular.y = float(x[10])
        odom_msg.twist.twist.angular.z = float(x[11])
        twist_cov = np.zeros(36).reshape(6, 6)
        twist_cov[0:3, 0:3] = P[6:9, 6:9]
        twist_cov[3:6, 3:6] = P[9:12, 9:12]
        odom_msg.twist.covariance = twist_cov.flatten()
        self.odom_pub.publish(odom_msg)

        state_msg = Float64MultiArray()
        state_msg.data = x.tolist()
        self.state_pub.publish(state_msg)

        # Refresh readiness every tick (dvl_lock freshness can expire).
        self._publish_filter_ready()


def main():
    rclpy.init()
    loader = rclpy.create_node("nav_config_loader")
    loader.declare_parameter("vessel_data_file", "")
    vf = loader.get_parameter("vessel_data_file").get_parameter_value().string_value
    loader.destroy_node()

    path = vf.strip() if vf else None
    vessel = read_vessel_data(path)

    dt = float(vessel["time_step"])

    try:
        thrusters = vessel["agents"][0]["thrusters"]
        if thrusters in (None, "None", "none"):
            thrusters = None
    except Exception:
        thrusters = None
    try:
        control_surfaces = vessel["agents"][0].get("control_surfaces")
        if control_surfaces in (None, "None", "none"):
            control_surfaces = None
    except Exception:
        control_surfaces = None

    n_thrusters = len(thrusters) if thrusters else 0
    n_surfaces = len(control_surfaces) if control_surfaces else 0
    n_actuators = n_thrusters + n_surfaces

    th, cov = calculate_threshold(dt, n_actuators)
    ekf = NavEKF(dt, n_states=15 + n_actuators, n_inp=n_actuators, pro_noise_cov=cov)

    # One callback at a time. The default callback group is already mutually
    # exclusive, and a multi-thread executor was leaving DVL callbacks unserved
    # for seconds while /dvl/data kept publishing valid bottom lock.
    executor = SingleThreadedExecutor()
    apply_prefix = vessel["agents"][0].get("apply_prefix", False)
    nav = NavigationFilterNode(
        vessel,
        ekf,
        th=th,
        apply_prefix=apply_prefix,
        vessel_file=path,
    )
    executor.add_node(nav)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        nav.destroy_node()
        # Can already be shutdown when SIGINT propagates via rclpy internals.
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
