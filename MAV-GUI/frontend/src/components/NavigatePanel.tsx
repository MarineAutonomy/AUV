import { useEffect, useMemo, useState } from "react";
import {
  Alert,
  Box,
  Button,
  Chip,
  IconButton,
  Table,
  TableBody,
  TableCell,
  TableHead,
  TableRow,
  TextField,
  Tooltip,
  Typography,
} from "@mui/material";
import RefreshIcon from "@mui/icons-material/Refresh";

type Props = {
  bagPlaybackRun: string | null;
  navRunning: boolean;
  navStatusView?: "checking" | "unknown" | "active" | "inactive";
  onRefreshNavStatus: () => Promise<void> | void;
  apiFetch: (path: string, init?: RequestInit) => Promise<Response>;
  appendLog: (s: string) => void;
  /** Live ROS topic names (with or without leading /). */
  topics: string[];
  /** Sensors tab On/Off state by sensor id. */
  sensorRunning: Record<string, boolean>;
  onRefreshTopics?: () => Promise<unknown> | void;
  /** Offline demo: keep repo vessel_data.example.yml defaults; do not fetch vehicle YAML. */
  offlinePreview?: boolean;
};

/** Compact KF topic indicators — green when topic exists. */
const KF_TOPIC_CHIPS: Array<{ id: string; label: string; topic: string }> = [
  { id: "sbg", label: "SBG", topic: "/imu/data" },
  { id: "dvl", label: "DVL", topic: "/dvl/data" },
  { id: "ping2", label: "PING2", topic: "/ping1d/range" },
  { id: "bar30", label: "BAR30", topic: "/auv/depth" },
];

export function topicSet(topics: string[]): Set<string> {
  const s = new Set<string>();
  for (const t of topics) {
    const n = t.startsWith("/") ? t : `/${t}`;
    s.add(n);
  }
  return s;
}

export function NavigatePanel({
  bagPlaybackRun,
  navRunning,
  navStatusView = "inactive",
  onRefreshNavStatus,
  apiFetch,
  appendLog,
  topics,
  sensorRunning: _sensorRunning,
  offlinePreview = false,
  onRefreshTopics,
}: Props) {
  const [navBusy, setNavBusy] = useState(false);
  const [kfBusy, setKfBusy] = useState<string | null>(null);
  const [topicsRefreshing, setTopicsRefreshing] = useState(false);
  const [integrityRunning, setIntegrityRunning] = useState(false);
  const [integrityNavOk, setIntegrityNavOk] = useState<boolean | null>(null);
  const [integrityReason, setIntegrityReason] = useState("");
  const [integrityView, setIntegrityView] = useState<"checking" | "active" | "inactive">(
    offlinePreview ? "inactive" : "checking"
  );
  // Defaults match code_ws/.../vessel_data.example.yml (offline demo until Reload).
  const [kfParams, setKfParams] = useState({
    time_step: "0.1",
    pool_depth: "3",
    dvl_depth_from_surface: "0.45",
    mahalanobis_gate: "25.0",
    dvl_dr_xy_snap_m: "0.35",
    attitude_snap_deg: "20.0",
    altitude_depth_snap_m: "0.5",
    altitude_max_step_m: "0.35",
    altitude_max_rate_mps: "0.80",
    dvl_velocity_r_floor: "0.0001",
    dvl_dr_r_floor: "0.001",
    gyro_bias_samples: "25",
    altitude_tilt_gate_deg: "12.0",
    ungate_dvl_velocity: "true",
    ungate_dvl_dr: "true",
    force_dvl_dr_xy: "true",
    ungate_imu: "true",
    force_imu_attitude: "true",
    ungate_altitude_depth: "true",
    force_altitude_depth: "true",
    dvl_dr_xy_only: "true",
    dvl_dr_position_only_h: "true",
    depth_from_altitude: "true",
    use_dvl_altitude: "true",
    altitude_cos_correction: "true",
    imu_default_gyro_variance: "0.001",
    imu_default_accel_variance: "0.005",
    arduino_depth_default_variance: "0.005",
    dvl_default_velocity_variance: "0.0005",
    dvl_default_altitude_variance: "0.002",
    dvl_dr_min_position_variance: "0.0005",
    dvl_dr_position_variance_scale: "1.0",
    dvl_dr_drift_rate: "0.0",
    ping_range_default_variance: "0.001",
    imu_sbg_sensor_location_x: "0.0",
    imu_sbg_sensor_location_y: "0.0",
    imu_sbg_sensor_location_z: "-0.3591",
    imu_sbg_sensor_orientation_roll: "0.0",
    imu_sbg_sensor_orientation_pitch: "0.0",
    imu_sbg_sensor_orientation_yaw: "0.0",
    arduino_depth_sensor_location_x: "0.0",
    arduino_depth_sensor_location_y: "0.0",
    arduino_depth_sensor_location_z: "0.0",
    arduino_depth_sensor_orientation_roll: "0.0",
    arduino_depth_sensor_orientation_pitch: "0.0",
    arduino_depth_sensor_orientation_yaw: "0.0",
    dvl_sensor_location_x: "0.0",
    dvl_sensor_location_y: "0.0",
    dvl_sensor_location_z: "0.0",
    dvl_sensor_orientation_roll: "0.0",
    dvl_sensor_orientation_pitch: "0.0",
    dvl_sensor_orientation_yaw: "0.0",
    dvl_dr_sensor_location_x: "0.0",
    dvl_dr_sensor_location_y: "0.0",
    dvl_dr_sensor_location_z: "0.0",
    dvl_dr_sensor_orientation_roll: "0.0",
    dvl_dr_sensor_orientation_pitch: "0.0",
    dvl_dr_sensor_orientation_yaw: "0.0",
    ping_range_sensor_location_x: "-0.307062",
    ping_range_sensor_location_y: "0.0",
    ping_range_sensor_location_z: "-0.11",
    ping_range_sensor_orientation_roll: "0.0",
    ping_range_sensor_orientation_pitch: "0.0",
    ping_range_sensor_orientation_yaw: "0.0",
  });
  const [arduinoDepthPresent, setArduinoDepthPresent] = useState(false);

  async function loadKfParams(opts?: { silent?: boolean }) {
    const silent = !!opts?.silent;
    setKfBusy("load");
    try {
      const r = await apiFetch(`/api/nav/ekf-params`);
      if (!r.ok) {
        if (!silent) appendLog(`[nav] EKF params load failed: ${r.status}\n\n`);
        return;
      }
      const j = (await r.json()) as Record<string, unknown>;
      if (typeof j.arduino_depth_present === "boolean") setArduinoDepthPresent(j.arduino_depth_present);
      const numKeys = [
        "time_step","pool_depth","dvl_depth_from_surface","mahalanobis_gate","dvl_dr_xy_snap_m",
        "attitude_snap_deg","altitude_depth_snap_m","altitude_max_step_m","altitude_max_rate_mps",
        "dvl_velocity_r_floor","dvl_dr_r_floor","gyro_bias_samples","altitude_tilt_gate_deg",
        "imu_default_gyro_variance","imu_default_accel_variance","arduino_depth_default_variance",
        "dvl_default_velocity_variance","dvl_default_altitude_variance","dvl_dr_min_position_variance",
        "dvl_dr_position_variance_scale","dvl_dr_drift_rate","ping_range_default_variance",
      ] as const;
      const boolKeys = [
        "ungate_dvl_velocity","ungate_dvl_dr","force_dvl_dr_xy","ungate_imu","force_imu_attitude",
        "ungate_altitude_depth","force_altitude_depth","dvl_dr_xy_only","dvl_dr_position_only_h",
        "depth_from_altitude","use_dvl_altitude","altitude_cos_correction",
      ] as const;
      const vecKeys = [
        "imu_sbg_sensor_location","imu_sbg_sensor_orientation",
        "arduino_depth_sensor_location","arduino_depth_sensor_orientation",
        "dvl_sensor_location","dvl_sensor_orientation",
        "dvl_dr_sensor_location","dvl_dr_sensor_orientation",
        "ping_range_sensor_location","ping_range_sensor_orientation",
      ] as const;
      setKfParams((prev) => {
        const next: Record<string, string> = { ...prev };
        for (const k of numKeys) {
          const v = j[k];
          if (typeof v === "number" && Number.isFinite(v)) next[k] = String(v);
        }
        for (const k of boolKeys) {
          const v = j[k];
          if (typeof v === "boolean") next[k] = String(v);
        }
        for (const base of vecKeys) {
          const arr = j[base];
          if (!Array.isArray(arr)) continue;
          const isLoc = base.endsWith("_location");
          const suffixes = isLoc ? (["_x", "_y", "_z"] as const) : (["_roll", "_pitch", "_yaw"] as const);
          suffixes.forEach((suf, i) => {
            if (typeof arr[i] === "number" && Number.isFinite(arr[i])) next[`${base}${suf}`] = String(arr[i]);
          });
        }
        return next as typeof prev;
      });
      if (!silent) appendLog("[nav] EKF params reloaded from vessel_data.example.yml\n\n");
    } catch (e) {
      if (!silent) appendLog(`[nav] EKF params load error: ${String(e)}\n\n`);
    } finally {
      setKfBusy(null);
    }
  }

  async function saveKfParams() {
    const toNum = (v: string) => Number(v);
    const toBool = (v: string) => v.toLowerCase() === "true";
    const body: Record<string, number | boolean | number[]> = {
      time_step: toNum(kfParams.time_step),
      pool_depth: toNum(kfParams.pool_depth),
      dvl_depth_from_surface: toNum(kfParams.dvl_depth_from_surface),
      mahalanobis_gate: toNum(kfParams.mahalanobis_gate),
      dvl_dr_xy_snap_m: toNum(kfParams.dvl_dr_xy_snap_m),
      attitude_snap_deg: toNum(kfParams.attitude_snap_deg),
      altitude_depth_snap_m: toNum(kfParams.altitude_depth_snap_m),
      altitude_max_step_m: toNum(kfParams.altitude_max_step_m),
      altitude_max_rate_mps: toNum(kfParams.altitude_max_rate_mps),
      dvl_velocity_r_floor: toNum(kfParams.dvl_velocity_r_floor),
      dvl_dr_r_floor: toNum(kfParams.dvl_dr_r_floor),
      gyro_bias_samples: toNum(kfParams.gyro_bias_samples),
      altitude_tilt_gate_deg: toNum(kfParams.altitude_tilt_gate_deg),
      ungate_dvl_velocity: toBool(kfParams.ungate_dvl_velocity),
      ungate_dvl_dr: toBool(kfParams.ungate_dvl_dr),
      force_dvl_dr_xy: toBool(kfParams.force_dvl_dr_xy),
      ungate_imu: toBool(kfParams.ungate_imu),
      force_imu_attitude: toBool(kfParams.force_imu_attitude),
      ungate_altitude_depth: toBool(kfParams.ungate_altitude_depth),
      force_altitude_depth: toBool(kfParams.force_altitude_depth),
      dvl_dr_xy_only: toBool(kfParams.dvl_dr_xy_only),
      dvl_dr_position_only_h: toBool(kfParams.dvl_dr_position_only_h),
      depth_from_altitude: toBool(kfParams.depth_from_altitude),
      use_dvl_altitude: toBool(kfParams.use_dvl_altitude),
      altitude_cos_correction: toBool(kfParams.altitude_cos_correction),
      imu_default_gyro_variance: toNum(kfParams.imu_default_gyro_variance),
      imu_default_accel_variance: toNum(kfParams.imu_default_accel_variance),
      arduino_depth_default_variance: toNum(kfParams.arduino_depth_default_variance),
      dvl_default_velocity_variance: toNum(kfParams.dvl_default_velocity_variance),
      dvl_default_altitude_variance: toNum(kfParams.dvl_default_altitude_variance),
      dvl_dr_min_position_variance: toNum(kfParams.dvl_dr_min_position_variance),
      dvl_dr_position_variance_scale: toNum(kfParams.dvl_dr_position_variance_scale),
      dvl_dr_drift_rate: toNum(kfParams.dvl_dr_drift_rate),
      ping_range_default_variance: toNum(kfParams.ping_range_default_variance),
      imu_sbg_sensor_location: [toNum(kfParams.imu_sbg_sensor_location_x), toNum(kfParams.imu_sbg_sensor_location_y), toNum(kfParams.imu_sbg_sensor_location_z)],
      imu_sbg_sensor_orientation: [toNum(kfParams.imu_sbg_sensor_orientation_roll), toNum(kfParams.imu_sbg_sensor_orientation_pitch), toNum(kfParams.imu_sbg_sensor_orientation_yaw)],
      arduino_depth_sensor_location: [toNum(kfParams.arduino_depth_sensor_location_x), toNum(kfParams.arduino_depth_sensor_location_y), toNum(kfParams.arduino_depth_sensor_location_z)],
      arduino_depth_sensor_orientation: [toNum(kfParams.arduino_depth_sensor_orientation_roll), toNum(kfParams.arduino_depth_sensor_orientation_pitch), toNum(kfParams.arduino_depth_sensor_orientation_yaw)],
      dvl_sensor_location: [toNum(kfParams.dvl_sensor_location_x), toNum(kfParams.dvl_sensor_location_y), toNum(kfParams.dvl_sensor_location_z)],
      dvl_sensor_orientation: [toNum(kfParams.dvl_sensor_orientation_roll), toNum(kfParams.dvl_sensor_orientation_pitch), toNum(kfParams.dvl_sensor_orientation_yaw)],
      // Same physical DVL in BCS — DR topic shares the DVL mount.
      dvl_dr_sensor_location: [toNum(kfParams.dvl_sensor_location_x), toNum(kfParams.dvl_sensor_location_y), toNum(kfParams.dvl_sensor_location_z)],
      dvl_dr_sensor_orientation: [toNum(kfParams.dvl_sensor_orientation_roll), toNum(kfParams.dvl_sensor_orientation_pitch), toNum(kfParams.dvl_sensor_orientation_yaw)],
      ping_range_sensor_location: [toNum(kfParams.ping_range_sensor_location_x), toNum(kfParams.ping_range_sensor_location_y), toNum(kfParams.ping_range_sensor_location_z)],
      ping_range_sensor_orientation: [toNum(kfParams.ping_range_sensor_orientation_roll), toNum(kfParams.ping_range_sensor_orientation_pitch), toNum(kfParams.ping_range_sensor_orientation_yaw)],
    };
    if (
      Object.values(body).some((v) =>
        typeof v === "boolean"
          ? false
          : Array.isArray(v)
            ? v.some((x) => !Number.isFinite(x))
            : !Number.isFinite(v as number)
      )
    ) {
      appendLog("[nav] EKF params save failed: all values must be valid numbers / true|false\n\n");
      return;
    }
    setKfBusy("save");
    try {
      const r = await apiFetch(`/api/nav/ekf-params`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(body),
      });
      const j = (await r.json().catch(() => null)) as { code?: number; stderr?: string } | null;
      if (!r.ok || j?.code !== 0) {
        appendLog(`[nav] EKF params save failed: ${j?.stderr ?? r.status}\n\n`);
      } else {
        appendLog("[nav] EKF params saved to vessel_data.example.yml (restart nav to apply)\n\n");
      }
    } catch (e) {
      appendLog(`[nav] EKF params save error: ${String(e)}\n\n`);
    } finally {
      setKfBusy(null);
    }
  }

  useEffect(() => {
    // Demo/offline keeps in-code seeds that mirror vessel_data.example.yml.
    if (offlinePreview) return;
    void loadKfParams({ silent: true });
  }, [offlinePreview]);

  useEffect(() => {
    void onRefreshTopics?.();
    const id = window.setInterval(() => void onRefreshTopics?.(), 4000);
    return () => window.clearInterval(id);
  }, [onRefreshTopics]);

  async function refreshIntegrityStatus() {
    if (offlinePreview) {
      setIntegrityRunning(false);
      setIntegrityNavOk(null);
      setIntegrityReason("");
      setIntegrityView("inactive");
      return;
    }
    try {
      const r = await apiFetch("/api/nav_integrity/status");
      const j = (await r.json().catch(() => null)) as {
        navIntegrityRunning?: boolean;
        navOk?: boolean | null;
        reason?: string;
      } | null;
      if (!r.ok || !j) {
        setIntegrityRunning(false);
        setIntegrityNavOk(null);
        setIntegrityReason("");
        setIntegrityView("inactive");
        return;
      }
      const running = !!j.navIntegrityRunning;
      setIntegrityRunning(running);
      setIntegrityNavOk(typeof j.navOk === "boolean" ? j.navOk : null);
      setIntegrityReason(typeof j.reason === "string" ? j.reason : "");
      setIntegrityView(running ? "active" : "inactive");
    } catch {
      setIntegrityRunning(false);
      setIntegrityNavOk(null);
      setIntegrityReason("");
      setIntegrityView("inactive");
    }
  }

  useEffect(() => {
    void refreshIntegrityStatus();
    const id = window.setInterval(() => void refreshIntegrityStatus(), 2000);
    return () => window.clearInterval(id);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [apiFetch, offlinePreview]);

  const availableTopics = useMemo(() => topicSet(topics), [topics]);

  const topicChips = useMemo(() => {
    return KF_TOPIC_CHIPS.map((c) => ({
      ...c,
      ok: availableTopics.has(c.topic),
    }));
  }, [availableTopics]);

  const sbgOk = topicChips.find((c) => c.id === "sbg")?.ok ?? false;
  const dvlOk = topicChips.find((c) => c.id === "dvl")?.ok ?? false;
  const ping2Ok = topicChips.find((c) => c.id === "ping2")?.ok ?? false;
  const bar30Ok = topicChips.find((c) => c.id === "bar30")?.ok ?? false;
  // Start unlocks when SBG + DVL + (BAR30 or PING2) are present (or bag playback).
  // While nav is already running, Start stays locked — use Stop.
  const allTopicsReady = sbgOk && dvlOk && (bar30Ok || ping2Ok);
  const bagMode = !!bagPlaybackRun;
  const canStartNav = !navRunning && (bagMode || allTopicsReady);

  async function refreshTopicList() {
    if (!onRefreshTopics) return;
    setTopicsRefreshing(true);
    try {
      await onRefreshTopics();
    } finally {
      setTopicsRefreshing(false);
    }
  }

  async function startNav() {
    if (navRunning) return;
    if (!canStartNav) {
      appendLog("[nav] start blocked: required KF topics are missing — refresh topics after enabling sensors\n\n");
      return;
    }
    setNavBusy(true);
    try {
      const body: { mode: "live" | "bag"; bagName?: string } = bagPlaybackRun
        ? { mode: "bag", bagName: bagPlaybackRun }
        : { mode: "live" };

      const r = await apiFetch(`/api/nav/start`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(body),
      });
      const raw = await r.text();
      const j = (() => {
        try {
          return JSON.parse(raw) as { code?: number; stderr?: string };
        } catch {
          return null;
        }
      })();
      if (!r.ok || j?.code !== 0) {
        const detail = j?.stderr ?? (raw || String(r.status));
        appendLog(`[nav] start failed: ${detail}\n\n`);
        void onRefreshNavStatus();
        return;
      }
      appendLog(`[nav] started (${bagPlaybackRun ? `bag: ${bagPlaybackRun}` : "live"})\n\n`);
      void onRefreshNavStatus();
      void refreshIntegrityStatus();
    } catch (e) {
      appendLog(`[nav] error: ${String(e)}\n\n`);
      void onRefreshNavStatus();
      void refreshIntegrityStatus();
    } finally {
      setNavBusy(false);
    }
  }

  async function stopNav() {
    setNavBusy(true);
    try {
      const r = await apiFetch(`/api/nav/stop`, { method: "POST" });
      const j = (await r.json().catch(() => null)) as { code?: number } | null;
      if (!r.ok || j?.code !== 0) {
        appendLog(`[nav] stop failed: ${r.status}\n\n`);
      } else {
        appendLog("[nav] stopped\n\n");
      }
      void onRefreshNavStatus();
      void refreshIntegrityStatus();
    } catch (e) {
      appendLog(`[nav] stop error: ${String(e)}\n\n`);
      void onRefreshNavStatus();
      void refreshIntegrityStatus();
    } finally {
      setNavBusy(false);
    }
  }

  const integrityWaiting =
    integrityRunning &&
    integrityNavOk === false &&
    (integrityReason.startsWith("waiting_") || integrityReason === "settle");
  const integrityChipLabel =
    integrityView === "checking"
      ? "Integrity: checking"
      : !integrityRunning
        ? "Integrity: stopped"
        : integrityNavOk === true
          ? "Integrity: OK"
          : integrityWaiting
            ? integrityReason.startsWith("waiting_")
              ? `Integrity: ${integrityReason.replace(/^waiting_/, "wait ")}`
              : "Integrity: settling"
            : integrityNavOk === false
              ? "Integrity: FAULT"
              : "Integrity: running";
  const integrityChipColor =
    integrityView === "checking"
      ? "warning"
      : !integrityRunning
        ? "default"
        : integrityNavOk === true
          ? "success"
          : integrityWaiting
            ? "warning"
            : integrityNavOk === false
              ? "error"
              : "warning";

  return (
    <Box sx={{ display: "flex", flexDirection: "column", flex: 1, minHeight: 0, overflow: "auto", p: 2, gap: 2 }}>
      <Box sx={{ display: "flex", alignItems: "flex-start", gap: 1 }}>
        <Alert severity="info" sx={{ flex: 1 }}>
          Runs the Kalman filter and publishes the estimated state on <code>navigation/odometry</code>.
        </Alert>
        <Box
          sx={{
            display: "flex",
            flexDirection: "column",
            alignItems: "flex-end",
            gap: 0.5,
            mt: 0.5,
            flexShrink: 0,
          }}
        >
          <Chip
            label={
              navStatusView === "checking"
                ? "Nav: checking"
                : navRunning
                  ? "Nav: running"
                  : "Nav: stopped"
            }
            color={
              navStatusView === "checking"
                ? "warning"
                : navRunning
                  ? "success"
                  : "default"
            }
            size="small"
            variant="outlined"
          />
          <Tooltip title={integrityReason ? `reason: ${integrityReason}` : "Odometry watchdog → /guidance/nav_ok"}>
            <Chip
              label={integrityChipLabel}
              color={integrityChipColor}
              size="small"
              variant="outlined"
            />
          </Tooltip>
        </Box>
      </Box>

      <Box
        sx={{
          border: "1px solid",
          borderColor: "divider",
          bgcolor: "rgba(255, 235, 59, 0.09)",
          borderRadius: 1,
          p: 1.5,
          display: "flex",
          flexDirection: "column",
          gap: 1.25,
        }}
      >
        <Box
          sx={{
            mx: -1.5,
            mt: -1.5,
            px: 1.5,
            py: 1,
            bgcolor: "rgba(191, 153, 0, 0.85)",
            borderTopLeftRadius: 4,
            borderTopRightRadius: 4,
          }}
        >
          <Typography variant="subtitle2" sx={{ color: "rgba(0,0,0,0.87)", fontWeight: 700 }}>
            CORE EKF TUNING VALUES
          </Typography>
        </Box>
        <Box sx={{ display: "grid", gridTemplateColumns: "repeat(6, minmax(0, 1fr))", columnGap: 1.25, rowGap: 2, mt: 1.5, pt: 0.5 }}>
          {(
            [
              ["time_step", "time_step"],
              ["pool_depth", "pool_depth"],
              ["dvl_depth_from_surface", "dvl_depth_from_surface"],
              ["mahalanobis_gate", "mahalanobis_gate"],
              ["gyro_bias_samples", "gyro_bias_samples"],
              ["imu_default_gyro_variance", "imu_gyro_var"],
              ["imu_default_accel_variance", "imu_accel_var"],
              ["dvl_default_velocity_variance", "dvl_vel_var"],
              ["dvl_default_altitude_variance", "dvl_alt_var"],
              ["dvl_dr_min_position_variance", "dvl_dr_min_var"],
              ["dvl_dr_position_variance_scale", "dvl_dr_var_scale"],
              ["dvl_dr_drift_rate", "dvl_dr_drift_rate"],
              ["dvl_velocity_r_floor", "dvl_vel_r_floor"],
              ["dvl_dr_r_floor", "dvl_dr_r_floor"],
              ["dvl_dr_xy_snap_m", "dvl_dr_xy_snap_m"],
              ["attitude_snap_deg", "attitude_snap_deg"],
              ["altitude_depth_snap_m", "alt_depth_snap_m"],
              ["altitude_max_step_m", "alt_max_step_m"],
              ["altitude_max_rate_mps", "alt_max_rate_mps"],
              ["altitude_tilt_gate_deg", "alt_tilt_gate_deg"],
              ["ping_range_default_variance", "ping_range_var"],
              ...(arduinoDepthPresent
                ? [["arduino_depth_default_variance", "arduino_depth_var"] as const]
                : []),
              ["force_dvl_dr_xy", "force_dvl_dr_xy"],
              ["ungate_dvl_dr", "ungate_dvl_dr"],
              ["ungate_dvl_velocity", "ungate_dvl_velocity"],
              ["ungate_imu", "ungate_imu"],
              ["force_imu_attitude", "force_imu_attitude"],
              ["ungate_altitude_depth", "ungate_altitude_depth"],
              ["force_altitude_depth", "force_altitude_depth"],
              ["depth_from_altitude", "depth_from_altitude"],
              ["use_dvl_altitude", "use_dvl_altitude"],
              ["altitude_cos_correction", "altitude_cos_correction"],
              ["dvl_dr_xy_only", "dvl_dr_xy_only"],
              ["dvl_dr_position_only_h", "dvl_dr_position_only_h"],
            ] as const
          ).map(([k, label]) => (
            <TextField
              key={k}
              size="small"
              label={label}
              value={kfParams[k]}
              onChange={(e) => setKfParams((p) => ({ ...p, [k]: e.target.value }))}
              InputProps={{ sx: { fontSize: 13 } }}
              InputLabelProps={{ sx: { fontSize: 11 } }}
            />
          ))}
        </Box>
        <Box sx={{ display: "flex", gap: 1 }}>
          <Button variant="contained" disabled={!!kfBusy} onClick={() => void saveKfParams()}>
            SAVE PARAMS
          </Button>
          <Button variant="outlined" disabled={!!kfBusy} onClick={() => void loadKfParams({ silent: false })}>
            Reload
          </Button>
        </Box>
      </Box>

      <Box
        sx={{
          border: "1px solid",
          borderColor: "divider",
          bgcolor: "rgba(255, 235, 59, 0.09)",
          borderRadius: 1,
          p: 1.5,
          display: "flex",
          flexDirection: "column",
          gap: 1.25,
        }}
      >
        <Box
          sx={{
            mx: -1.5,
            mt: -1.5,
            px: 1.5,
            py: 1,
            bgcolor: "rgba(191, 153, 0, 0.85)",
            borderTopLeftRadius: 4,
            borderTopRightRadius: 4,
          }}
        >
          <Typography variant="subtitle2" sx={{ color: "rgba(0,0,0,0.87)", fontWeight: 700 }}>
            SENSOR POSITION AND GEOMETRY
          </Typography>
        </Box>
        <Box sx={{ width: "100%", overflowX: "auto", mt: 1 }}>
          <Table
            size="small"
            sx={{
              minWidth: 640,
              tableLayout: "fixed",
              "& th, & td": {
                borderColor: "divider",
                px: 0.75,
                py: 0.75,
              },
              "& th": {
                fontWeight: 700,
                fontSize: 12,
                letterSpacing: 0.4,
                color: "text.secondary",
                bgcolor: "rgba(0,0,0,0.18)",
              },
              "& td:first-of-type, & th:first-of-type": {
                width: 100,
                fontWeight: 700,
                fontSize: 13,
                whiteSpace: "nowrap",
              },
            }}
          >
            <TableHead>
              <TableRow>
                <TableCell>Sensor</TableCell>
                {["x", "y", "z", "roll", "pitch", "yaw"].map((h) => (
                  <TableCell key={h} align="center">
                    {h}
                  </TableCell>
                ))}
              </TableRow>
            </TableHead>
            <TableBody>
              {(
                [
                  {
                    name: "DVL",
                    keys: [
                      "dvl_sensor_location_x",
                      "dvl_sensor_location_y",
                      "dvl_sensor_location_z",
                      "dvl_sensor_orientation_roll",
                      "dvl_sensor_orientation_pitch",
                      "dvl_sensor_orientation_yaw",
                    ],
                  },
                  {
                    name: "SBG IMU",
                    keys: [
                      "imu_sbg_sensor_location_x",
                      "imu_sbg_sensor_location_y",
                      "imu_sbg_sensor_location_z",
                      "imu_sbg_sensor_orientation_roll",
                      "imu_sbg_sensor_orientation_pitch",
                      "imu_sbg_sensor_orientation_yaw",
                    ],
                  },
                  ...(arduinoDepthPresent
                    ? ([
                        {
                          name: "BAR30",
                          keys: [
                            "arduino_depth_sensor_location_x",
                            "arduino_depth_sensor_location_y",
                            "arduino_depth_sensor_location_z",
                            "arduino_depth_sensor_orientation_roll",
                            "arduino_depth_sensor_orientation_pitch",
                            "arduino_depth_sensor_orientation_yaw",
                          ],
                        },
                      ] as const)
                    : []),
                  {
                    name: "Ping2",
                    keys: [
                      "ping_range_sensor_location_x",
                      "ping_range_sensor_location_y",
                      "ping_range_sensor_location_z",
                      "ping_range_sensor_orientation_roll",
                      "ping_range_sensor_orientation_pitch",
                      "ping_range_sensor_orientation_yaw",
                    ],
                  },
                ] as const
              ).map((row) => (
                <TableRow key={row.name} hover>
                  <TableCell>{row.name}</TableCell>
                  {row.keys.map((k) => (
                    <TableCell key={k} align="center">
                      <TextField
                        size="small"
                        fullWidth
                        value={kfParams[k]}
                        onChange={(e) => setKfParams((p) => ({ ...p, [k]: e.target.value }))}
                        inputProps={{
                          style: { textAlign: "center", fontSize: 13, paddingTop: 6, paddingBottom: 6 },
                        }}
                      />
                    </TableCell>
                  ))}
                </TableRow>
              ))}
            </TableBody>
          </Table>
        </Box>
        <Box sx={{ display: "flex", gap: 1 }}>
          <Button variant="contained" disabled={!!kfBusy} onClick={() => void saveKfParams()}>
            SAVE PARAMS
          </Button>
          <Button variant="outlined" disabled={!!kfBusy} onClick={() => void loadKfParams({ silent: false })}>
            Reload
          </Button>
        </Box>
      </Box>

      <Box sx={{ display: "flex", gap: 1, alignItems: "center", flexWrap: "wrap" }}>
        {topicChips.map((c) => (
          <Box
            key={c.id}
            sx={{
              px: 1.25,
              py: 0.5,
              borderRadius: 0.75,
              fontSize: 12,
              fontWeight: 700,
              letterSpacing: 0.4,
              color: "#fff",
              bgcolor: c.ok ? "success.main" : "error.main",
              minWidth: 56,
              textAlign: "center",
            }}
          >
            {c.label}
          </Box>
        ))}
        <Box sx={{ flex: 1 }} />
        <Tooltip title="Refresh topics">
          <span>
            <IconButton
              size="small"
              aria-label="Refresh topics"
              disabled={topicsRefreshing}
              onClick={() => void refreshTopicList()}
              sx={{ color: "rgba(255,255,255,0.75)" }}
            >
              <RefreshIcon sx={{ fontSize: 20 }} />
            </IconButton>
          </span>
        </Tooltip>
      </Box>

      <Box sx={{ display: "flex", gap: 1, alignItems: "center", flexWrap: "wrap" }}>
        <Button
          variant="contained"
          color={navRunning ? "success" : "primary"}
          disabled={navBusy || navRunning || !canStartNav}
          onClick={() => void startNav()}
        >
          {navRunning ? "Navigation Running" : "Start Navigation"}
        </Button>
        <Button variant="outlined" color="error" disabled={navBusy} onClick={() => void stopNav()}>
          Stop Navigation
        </Button>
      </Box>
    </Box>
  );
}
