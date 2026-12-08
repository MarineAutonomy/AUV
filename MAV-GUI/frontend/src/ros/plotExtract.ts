/** Extract named numeric series from a rosbridge JSON message for live plotting. */

const MAX_AUTO_KEYS = 48;

function isVec3(o: unknown): o is { x: number; y: number; z: number } {
  return (
    typeof o === "object" &&
    o !== null &&
    typeof (o as { x: unknown }).x === "number" &&
    typeof (o as { y: unknown }).y === "number" &&
    typeof (o as { z: unknown }).z === "number"
  );
}

function isQuat(o: unknown): o is { x: number; y: number; z: number; w: number } {
  return (
    typeof o === "object" &&
    o !== null &&
    typeof (o as { w: unknown }).w === "number" &&
    isVec3(o)
  );
}

function collectNumericLeaves(
  obj: unknown,
  prefix: string,
  depth: number,
  out: Record<string, number>,
  maxKeys: number
): void {
  if (Object.keys(out).length >= maxKeys) return;
  if (depth > 10 || obj === null || obj === undefined) return;

  if (typeof obj === "number" && Number.isFinite(obj)) {
    const key = prefix || "value";
    if (!(key in out)) out[key] = obj;
    return;
  }

  if (typeof obj !== "object") return;

  if (Array.isArray(obj)) {
    obj.forEach((v, i) => {
      if (Object.keys(out).length >= maxKeys) return;
      collectNumericLeaves(v, `${prefix}[${i}]`, depth + 1, out, maxKeys);
    });
    return;
  }

  for (const [k, v] of Object.entries(obj)) {
    if (Object.keys(out).length >= maxKeys) return;
    if (k === "header") continue;
    const next = prefix ? `${prefix}.${k}` : k;
    collectNumericLeaves(v, next, depth + 1, out, maxKeys);
  }
}

function finalize(
  series: Record<string, number>,
  keyOrder?: string[]
): { series: Record<string, number>; keys: string[] } {
  const keys = keyOrder?.filter((k) => k in series) ?? Object.keys(series).sort();
  return { series, keys };
}

function pushVec3(prefix: string, v: unknown, series: Record<string, number>): void {
  if (!isVec3(v)) return;
  series[`${prefix}.x`] = v.x;
  series[`${prefix}.y`] = v.y;
  series[`${prefix}.z`] = v.z;
}

/** Quaternion → roll/pitch/yaw (rad), ROS ENU / aerospace Tait-Bryan. */
function quatToRpy(q: { x: number; y: number; z: number; w: number }): {
  roll: number;
  pitch: number;
  yaw: number;
} {
  const { x, y, z, w } = q;
  const sinr_cosp = 2 * (w * x + y * z);
  const cosr_cosp = 1 - 2 * (x * x + y * y);
  const roll = Math.atan2(sinr_cosp, cosr_cosp);

  const sinp = 2 * (w * y - z * x);
  const pitch = Math.abs(sinp) >= 1 ? (Math.sign(sinp) * Math.PI) / 2 : Math.asin(sinp);

  const siny_cosp = 2 * (w * z + x * y);
  const cosy_cosp = 1 - 2 * (y * y + z * z);
  const yaw = Math.atan2(siny_cosp, cosy_cosp);
  return { roll, pitch, yaw };
}

const RAD2DEG = 180 / Math.PI;

/**
 * Map ROS 2 message type (as returned by rosapi) + payload to plottable scalars.
 * Unknown/custom messages fall back to a bounded tree of numeric leaves.
 */
export function extractNumericSeries(
  msg: unknown,
  messageType: string
): { series: Record<string, number>; keys: string[] } {
  const series: Record<string, number> = {};
  const normalized = messageType.replace(/^([^/]+)\/msg\//, "$1/");
  const m = msg as Record<string, unknown>;

  const is = (pkgMsg: string) => normalized === pkgMsg || messageType.includes(pkgMsg.replace("/", "/msg/"));

  if (is("std_msgs/Float64") || messageType.includes("std_msgs/msg/Float64")) {
    const v = m?.data;
    if (typeof v === "number") series.data = v;
  } else if (is("std_msgs/Float32") || messageType.includes("std_msgs/msg/Float32")) {
    const v = m?.data;
    if (typeof v === "number") series.data = v;
  } else if (is("std_msgs/Int32") || messageType.includes("std_msgs/msg/Int32")) {
    const v = m?.data;
    if (typeof v === "number") series.data = v;
  } else if (is("std_msgs/Int64") || messageType.includes("std_msgs/msg/Int64")) {
    const v = m?.data;
    if (typeof v === "number") series.data = v;
  } else if (is("std_msgs/UInt32") || messageType.includes("std_msgs/msg/UInt32")) {
    const v = m?.data;
    if (typeof v === "number") series.data = v;
  } else if (is("sensor_msgs/Imu") || messageType.includes("sensor_msgs/msg/Imu")) {
    // Full /imu/data: orientation (deg) first, then gyro, then accel. Skip covariances.
    const ori = m?.orientation;
    if (isQuat(ori)) {
      const { roll, pitch, yaw } = quatToRpy(ori);
      series.roll_deg = roll * RAD2DEG;
      series.pitch_deg = pitch * RAD2DEG;
      series.yaw_deg = yaw * RAD2DEG;
    }
    pushVec3("gyro", m?.angular_velocity, series);
    pushVec3("accel", m?.linear_acceleration, series);
    if (!("gyro.x" in series) && !("accel.x" in series)) {
      pushVec3("accel", m?.accel, series);
      pushVec3("gyro", m?.gyro, series);
    }
    return finalize(series, [
      "roll_deg",
      "pitch_deg",
      "yaw_deg",
      "gyro.x",
      "gyro.y",
      "gyro.z",
      "accel.x",
      "accel.y",
      "accel.z",
    ]);
  } else if (isVec3(m?.accel) && isVec3(m?.gyro)) {
    // Custom IMU-like messages (e.g. accel/gyro only — skip temp, status, etc.).
    pushVec3("accel", m.accel, series);
    pushVec3("gyro", m.gyro, series);
  } else if (is("sensor_msgs/FluidPressure") || messageType.includes("sensor_msgs/msg/FluidPressure")) {
    const v = m?.fluid_pressure;
    if (typeof v === "number") series.pressure = v;
  } else if (is("sensor_msgs/Range") || messageType.includes("sensor_msgs/msg/Range")) {
    const v = m?.range;
    if (typeof v === "number") series.range = v;
  } else if (is("geometry_msgs/Twist") || messageType.includes("geometry_msgs/msg/Twist")) {
    pushVec3("linear", m?.linear, series);
    pushVec3("angular", m?.angular, series);
  } else if (is("geometry_msgs/TwistStamped") || messageType.includes("geometry_msgs/msg/TwistStamped")) {
    const twist = m?.twist as Record<string, unknown> | undefined;
    pushVec3("linear", twist?.linear, series);
    pushVec3("angular", twist?.angular, series);
  } else if (is("geometry_msgs/Vector3") || messageType.includes("geometry_msgs/msg/Vector3")) {
    pushVec3("v", m, series);
  } else if (is("geometry_msgs/Vector3Stamped") || messageType.includes("geometry_msgs/msg/Vector3Stamped")) {
    pushVec3("v", m?.vector, series);
  } else if (is("geometry_msgs/PoseStamped") || messageType.includes("geometry_msgs/msg/PoseStamped")) {
    const pose = m?.pose as Record<string, unknown> | undefined;
    pushVec3("pos", pose?.position, series);
    const ori = pose?.orientation;
    if (isQuat(ori)) {
      series["ori.x"] = ori.x;
      series["ori.y"] = ori.y;
      series["ori.z"] = ori.z;
      series["ori.w"] = ori.w;
    }
  } else if (
    is("geometry_msgs/PoseWithCovarianceStamped") ||
    messageType.includes("geometry_msgs/msg/PoseWithCovarianceStamped")
  ) {
    const pose = m?.pose as Record<string, unknown> | undefined;
    const inner = pose?.pose as Record<string, unknown> | undefined;
    pushVec3("pos", inner?.position, series);
    const ori = inner?.orientation;
    if (isQuat(ori)) {
      series["ori.x"] = ori.x;
      series["ori.y"] = ori.y;
      series["ori.z"] = ori.z;
      series["ori.w"] = ori.w;
    }
  } else if (is("nav_msgs/Odometry") || messageType.includes("nav_msgs/msg/Odometry")) {
    const pose = m?.pose as Record<string, unknown> | undefined;
    const pwc = pose?.pose as Record<string, unknown> | undefined;
    const pos = pwc?.position;
    pushVec3("pos", pos, series);
    const ori = pwc?.orientation;
    if (isQuat(ori)) {
      const { roll, pitch, yaw } = quatToRpy(ori);
      series.roll_deg = roll * RAD2DEG;
      series.pitch_deg = pitch * RAD2DEG;
      series.yaw_deg = yaw * RAD2DEG;
    }
    const twist = m?.twist as Record<string, unknown> | undefined;
    const tw = twist?.twist as Record<string, unknown> | undefined;
    pushVec3("lin", tw?.linear, series);
    pushVec3("ang", tw?.angular, series);
  } else if (is("dvl_msgs/DVL") || messageType.includes("dvl_msgs/msg/DVL")) {
    // Do not plot `time` (ms since last report): it shares the Y-axis with m/s and m,
    // which collapses velocity/altitude to a flat line. Elapsed time is already tRel on the chart.
    pushVec3("vel", m?.velocity, series);
    if (typeof m?.fom === "number") series.fom = m.fom as number;
    if (typeof m?.altitude === "number") series.altitude = m.altitude as number;
    if (typeof m?.velocity_valid === "boolean") series.velocity_valid = (m.velocity_valid as boolean) ? 1 : 0;
  } else if (is("dvl_msgs/DVLDR") || messageType.includes("dvl_msgs/msg/DVLDR")) {
    if (typeof m?.time === "number") series.time = m.time as number;
    pushVec3("pos", m?.position, series);
    if (typeof m?.pos_std === "number") series.pos_std = m.pos_std as number;
    if (typeof m?.roll === "number") series.roll = m.roll as number;
    if (typeof m?.pitch === "number") series.pitch = m.pitch as number;
    if (typeof m?.yaw === "number") series.yaw = m.yaw as number;
    if (typeof m?.status === "number") series.status = m.status as number;
  } else if (is("std_msgs/Float64MultiArray") || messageType.includes("std_msgs/msg/Float64MultiArray")) {
    const data = m?.data as unknown;
    if (Array.isArray(data)) {
      data.forEach((v, i) => {
        if (typeof v === "number" && Number.isFinite(v)) series[`data[${i}]`] = v;
      });
    }
  } else if (is("std_msgs/Float32MultiArray") || messageType.includes("std_msgs/msg/Float32MultiArray")) {
    const data = m?.data as unknown;
    if (Array.isArray(data)) {
      data.forEach((v, i) => {
        if (typeof v === "number" && Number.isFinite(v)) series[`data[${i}]`] = v;
      });
    }
  } else if (is("sensor_msgs/JointState") || messageType.includes("sensor_msgs/msg/JointState")) {
    const names = m?.name as string[] | undefined;
    const pushArr = (field: "position" | "velocity" | "effort", label: string) => {
      const arr = m?.[field] as unknown;
      if (!Array.isArray(arr)) return;
      arr.forEach((v, i) => {
        if (typeof v !== "number" || !Number.isFinite(v)) return;
        const joint = names?.[i] ?? `${i}`;
        series[`${label}.${joint}`] = v;
      });
    };
    pushArr("position", "pos");
    pushArr("velocity", "vel");
    pushArr("effort", "eff");
  }

  if (Object.keys(series).length === 0) {
    collectNumericLeaves(msg, "", 0, series, MAX_AUTO_KEYS);
  }

  return finalize(series);
}
