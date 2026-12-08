import { useEffect, useMemo, useRef, useState, type ReactNode } from "react";
import CheckCircleIcon from "@mui/icons-material/CheckCircle";
import InfoOutlinedIcon from "@mui/icons-material/InfoOutlined";
import {
  Alert,
  Box,
  Button,
  Checkbox,
  Chip,
  FormControl,
  FormControlLabel,
  InputLabel,
  MenuItem,
  Select,
  Tab,
  Tabs,
  TextField,
  Typography,
} from "@mui/material";

type Props = {
  apiFetch: (path: string, init?: RequestInit) => Promise<Response>;
  appendLog: (s: string) => void;
  navRunning: boolean;
  controlRunning: boolean;
  /** The other dimensionality's controller (2D vs 3D) — both must not publish thrusters. */
  otherControlRunning?: boolean;
  navStatusView?: "checking" | "unknown" | "active" | "inactive";
  controlStatusView?: "checking" | "unknown" | "active" | "inactive";
  onRefreshControlStatus: () => Promise<void> | void;
  /** Switch to the top-level VISUALIZER tab after a mission starts. */
  onMissionStarted?: () => void;
  /** Optional controlled sub-tab so it survives the panel unmounting (e.g. visiting the visualizer). */
  missionTab?: number;
  onMissionTabChange?: (tab: number) => void;
  mode?: "2d" | "3d";
};

type XY = { x: string; y: string };
type XYZ = { x: string; y: string; z: string; roll: string; pitch: string; yaw: string };

// Saved/loaded waypoints from before roll/pitch/yaw existed default to level, yaw 0.
function toWaypoint3d(p: Partial<XYZ>): XYZ {
  return {
    x: p.x ?? "0.0",
    y: p.y ?? "0.0",
    z: p.z ?? "0.0",
    roll: p.roll ?? "0.0",
    pitch: p.pitch ?? "0.0",
    yaw: p.yaw ?? "0.0",
  };
}

type MissionParamsResponse = Record<string, number | number[]>;
type StatusView = "checking" | "unknown" | "active" | "inactive";

/** Control-panel labels with SI units only when clear; otherwise bare key. */
function pidFieldLabel(key: string): string {
  const units: Record<string, string> = {
    max_xy_speed: "m/s",
    max_surge_speed: "m/s",
    max_sway_speed: "m/s",
    heave_priority_depth: "m",
  };
  const u = units[key];
  return u ? `${key} (${u})` : key;
}

function MissionInfoBox({ children }: { children: ReactNode }) {
  return (
    <Alert
      severity="info"
      icon={<InfoOutlinedIcon fontSize="inherit" />}
      sx={{
        width: "100%",
        py: 0.75,
        alignItems: "flex-start",
        bgcolor: "rgba(33, 150, 243, 0.12)",
        border: "1px solid rgba(33, 150, 243, 0.35)",
        "& .MuiAlert-icon": { color: "#64b5f6", pt: 0.35 },
        "& .MuiAlert-message": { width: "100%" },
      }}
    >
      <Typography variant="body2" sx={{ lineHeight: 1.45 }}>
        {children}
      </Typography>
    </Alert>
  );
}

function MissionInputCard({ title, children }: { title: string; children: ReactNode }) {
  return (
    <Box
      sx={{
        display: "flex",
        flexDirection: "column",
        gap: 1,
        alignSelf: "flex-start",
        border: "1px solid",
        borderColor: "divider",
        bgcolor: "rgba(255, 235, 59, 0.09)",
        borderRadius: 1,
        p: 1.25,
      }}
    >
      <Box
        sx={{
          mx: -1.25,
          mt: -1.25,
          px: 1.25,
          py: 0.75,
          bgcolor: "rgba(191, 153, 0, 0.85)",
          borderTopLeftRadius: 4,
          borderTopRightRadius: 4,
        }}
      >
        <Typography variant="subtitle2" sx={{ color: "rgba(0,0,0,0.87)", fontWeight: 700 }}>
          {title}
        </Typography>
      </Box>
      {children}
    </Box>
  );
}

const MISSION_NAMES_KEY = "mav-gui.usedMissionNames";

function readLocalMissionNames(): string[] {
  try {
    const j = JSON.parse(localStorage.getItem(MISSION_NAMES_KEY) ?? "[]");
    return Array.isArray(j) ? j.map((x) => String(x)) : [];
  } catch {
    return [];
  }
}

function writeLocalMissionNames(names: string[]) {
  try {
    localStorage.setItem(MISSION_NAMES_KEY, JSON.stringify(names));
  } catch {
    // storage unavailable
  }
}

const DEFAULT_POINTS_2D: XY[] = [
  { x: "0.0", y: "0.0" },
  { x: "1.0", y: "0.0" },
  { x: "1.0", y: "1.0" },
  { x: "0.0", y: "1.0" },
];
const DEFAULT_POINTS_3D: XYZ[] = [
  { x: "0.0", y: "0.0", z: "0.0" },
  { x: "1.0", y: "0.0", z: "0.2" },
  { x: "1.0", y: "1.0", z: "0.2" },
  { x: "0.0", y: "1.0", z: "0.0" },
].map(toWaypoint3d);
const DEFAULT_STATION = {
  x: "0.0",
  y: "0.0",
  z: "1.0",
  roll: "0.0",
  pitch: "0.0",
  yaw: "0.0",
  speed: "0.15",
};
const DEFAULT_DWELL = {
  x: "0.0",
  y: "0.0",
  z: "1.0",
  pitch: "0.0",
  yaw: "0.0",
  speed: "0.15",
  initialHoldS: "10",
  cycles: "1",
};

const DEFAULT_CIRCLE = {
  x: "0.0",
  y: "0.0",
  radius: "2.0",
  z: "1.0",
  direction: "cw" as "cw" | "ccw",
  laps: "1",
  speed: "0.15",
};

/**
 * Inputs used to start the running mission. Kept in sessionStorage so they survive this
 * panel unmounting (e.g. the visualizer opens on start); cleared when the mission stops.
 */
type MissionInputsSnapshot = {
  guidance2d: "ilos" | "los";
  guidance3d: "ilos" | "los";
  points2d: XY[];
  points3d: XYZ[];
  ptCruiseSpeed?: string;
  ptGlideSpeed?: string;
  hoverDepth: string;
  diveSpeed?: string;
  stationPoint: typeof DEFAULT_STATION;
  dwellPoint: typeof DEFAULT_DWELL;
  /** Optional: snapshots saved before the circle mission existed lack it. */
  circlePoint?: typeof DEFAULT_CIRCLE;
  /** Odometry bag recorded for this mission, so Stop can still stop it after a remount. */
  bag: string | null;
  /** Mission tab + guidance the mission was started from. */
  tab: number;
  guidance: "ilos" | "los";
  savedAt: number;
};

const missionInputsKey = (mode: string) => `mav-gui.missionInputs.${mode}`;

function readMissionInputs(mode: string): MissionInputsSnapshot | null {
  try {
    const raw = sessionStorage.getItem(missionInputsKey(mode));
    return raw ? (JSON.parse(raw) as MissionInputsSnapshot) : null;
  } catch {
    return null;
  }
}

function writeMissionInputs(mode: string, snap: MissionInputsSnapshot) {
  try {
    sessionStorage.setItem(missionInputsKey(mode), JSON.stringify(snap));
  } catch {
    // storage unavailable
  }
}

function clearMissionInputs(mode: string) {
  try {
    sessionStorage.removeItem(missionInputsKey(mode));
  } catch {
    // storage unavailable
  }
}

const LOS_DEFAULTS = {
  lookahead: "1.40",
  acceptance_radius: "0.60",
  switch_alongtrack_margin: "0.40",
  turn_slow_deg: "25.0",
  turn_stop_deg: "55.0",
  corner_slow_dist: "1.5",
};
const ILOS_EXTRA_DEFAULTS = { ilos_ki: "0.05", ilos_int_limit: "2.0" };
const DEPTH_GATE_DEFAULTS = { depth_gate: "0.20", depth_lost_gate: "0.45" };

const LOS_PARAM_FIELDS: Array<[string, string]> = [
  ["lookahead", "lookahead"],
  ["acceptance_radius", "acceptance_radius"],
  ["switch_alongtrack_margin", "switch_margin"],
  ["turn_slow_deg", "turn_slow_deg"],
  ["turn_stop_deg", "turn_stop_deg"],
  ["corner_slow_dist", "corner_slow_dist"],
];
const ILOS_EXTRA_FIELDS: Array<[string, string]> = [
  ["ilos_ki", "ilos_ki"],
  ["ilos_int_limit", "ilos_int_limit"],
];
const DEPTH_GATE_FIELDS: Array<[string, string]> = [
  ["depth_gate", "depth_gate"],
  ["depth_lost_gate", "depth_lost_gate"],
];

export function MissionsPanel({
  apiFetch,
  appendLog,
  navRunning,
  controlRunning,
  otherControlRunning = false,
  navStatusView = "inactive",
  controlStatusView = "inactive",
  onRefreshControlStatus,
  onMissionStarted,
  missionTab: missionTabProp,
  onMissionTabChange,
  mode = "2d",
}: Props) {
  const is3d = mode === "3d";
  const otherLabel = is3d ? "2D" : "3D";
  // Inputs of a mission started before this panel was (re)mounted, if it is still running.
  const restoredInputs = useRef<MissionInputsSnapshot | null | undefined>(undefined);
  if (restoredInputs.current === undefined) restoredInputs.current = readMissionInputs(mode);
  const restored = restoredInputs.current;
  /** True while a started mission's inputs are held (blocks YAML overwriting the waypoints). */
  const inputsHeldRef = useRef(restored != null);
  const [guidance2d, setGuidance2d] = useState<"ilos" | "los">(restored?.guidance2d ?? "ilos");
  const [guidance3d, setGuidance3d] = useState<"ilos" | "los">(restored?.guidance3d ?? "ilos");
  const [missionTabLocal, setMissionTabLocal] = useState(0);
  const missionTab = missionTabProp ?? missionTabLocal;
  const setMissionTab = (v: number) => {
    setMissionTabLocal(v);
    onMissionTabChange?.(v);
  };
  const [busy, setBusy] = useState<string | null>(null);
  /** Operator record name (e.g. Mission 1); type id stays separate. Required to start. */
  const [missionRecordName, setMissionRecordName] = useState("Mission 1");
  const [missionNameSeq, setMissionNameSeq] = useState(1);
  const [recordOdometry, setRecordOdometry] = useState(true);
  /** Mission names already used (recorded bag labels on the vehicle + this browser). */
  const [takenNames, setTakenNames] = useState<Set<string>>(() => new Set(readLocalMissionNames()));
  const missionNameNorm = missionRecordName.trim().toLowerCase();
  const missionNameDuplicate = missionNameNorm.length > 0 && takenNames.has(missionNameNorm);
  const missionNameOk = missionNameNorm.length > 0 && !missionNameDuplicate;
  const missionNameEditedRef = useRef(false);

  async function refreshTakenNames() {
    try {
      const r = await apiFetch(`/api/rosbag/runs`);
      if (!r.ok) return;
      const j = (await r.json()) as { notes?: Record<string, string> };
      const remote = Object.values(j.notes ?? {})
        .map((n) => String(n).trim().toLowerCase())
        .filter(Boolean);
      setTakenNames(new Set([...readLocalMissionNames(), ...remote]));
    } catch {
      // keep the last known set
    }
  }

  useEffect(() => {
    void refreshTakenNames();
    const id = window.setInterval(() => void refreshTakenNames(), 5000);
    return () => window.clearInterval(id);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  // Untouched default name ("Mission N") skips ahead to the first unused number.
  useEffect(() => {
    if (missionNameEditedRef.current) return;
    if (!/^mission \d+$/i.test(missionRecordName.trim()) || !missionNameDuplicate) return;
    let n = Number(missionRecordName.trim().split(/\s+/)[1]);
    while (takenNames.has(`mission ${n}`)) n += 1;
    setMissionNameSeq(n);
    setMissionRecordName(`Mission ${n}`);
  }, [takenNames, missionNameDuplicate, missionRecordName]);
  /** Bag we started for this mission (so stop only kills our own recording). */
  const missionBagRef = useRef<string | null>(restored?.bag ?? null);

  function withMissionLabel<T extends Record<string, unknown>>(body: T): T & { label: string } {
    return { ...body, label: missionRecordName.trim() };
  }

  function requireMissionName(): boolean {
    if (missionNameOk) return true;
    appendLog(
      missionNameDuplicate
        ? `[missions] mission name "${missionRecordName.trim()}" is already used — pick a different name\n\n`
        : "[missions] enter a Mission name before starting\n\n",
    );
    return false;
  }

  async function maybeStartOdomRecording() {
    if (!recordOdometry) return;
    const label = missionRecordName.trim();
    try {
      const r = await apiFetch(`/api/rosbag/start`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ topics: ["/navigation/odometry"] }),
      });
      const j = (await r.json().catch(() => null)) as
        | { code?: number; bagName?: string; stderr?: string }
        | null;
      if (!r.ok || (j?.code !== undefined && j.code !== 0)) {
        appendLog(`[missions] odometry record not started: ${j?.stderr ?? r.status}\n\n`);
        return;
      }
      const bagName = j?.bagName ? String(j.bagName) : null;
      missionBagRef.current = bagName;
      if (bagName && label) {
        await apiFetch(`/api/rosbag/runs/${encodeURIComponent(bagName)}/label`, {
          method: "PUT",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ note: label, mission: true }),
        }).catch(() => null);
      }
      appendLog(`[missions] recording odometry → ${bagName ?? "rosbags/"}${label ? ` (${label})` : ""}\n\n`);
    } catch (e) {
      appendLog(`[missions] odometry record error: ${String(e)}\n\n`);
    }
  }

  async function maybeStopOdomRecording() {
    if (!missionBagRef.current) return;
    const bag = missionBagRef.current;
    missionBagRef.current = null;
    try {
      const r = await apiFetch(`/api/rosbag/stop`, { method: "POST" });
      if (!r.ok) {
        appendLog(`[missions] stop odometry record failed: ${r.status}\n\n`);
        return;
      }
      appendLog(`[missions] stopped odometry recording (${bag})\n\n`);
    } catch (e) {
      appendLog(`[missions] stop odometry record error: ${String(e)}\n\n`);
    }
  }

  /** Keep the inputs this mission started with (and its bag) until the mission is stopped. */
  function holdMissionInputs() {
    inputsHeldRef.current = true;
    writeMissionInputs(mode, {
      guidance2d,
      guidance3d,
      points2d,
      points3d,
      ptCruiseSpeed,
      ptGlideSpeed,
      hoverDepth,
      diveSpeed,
      stationPoint,
      dwellPoint,
      circlePoint,
      bag: missionBagRef.current,
      tab: missionTab,
      guidance: is3d ? guidance3d : guidance2d,
      savedAt: Date.now(),
    });
  }

  /** Mission stopped: stop its recording, drop held inputs and reset the fields. */
  async function finishMission() {
    await maybeStopOdomRecording();
    inputsHeldRef.current = false;
    clearMissionInputs(mode);
    setPoints2d(DEFAULT_POINTS_2D);
    setPoints3d(DEFAULT_POINTS_3D);
    setPtCruiseSpeed("0.18");
    setPtGlideSpeed("0.12");
    setHoverDepth("1.0");
    setDiveSpeed("0.15");
    setStationPoint(DEFAULT_STATION);
    setDwellPoint(DEFAULT_DWELL);
    setCirclePoint(DEFAULT_CIRCLE);
    void loadPointTrackingParams(); // waypoints/params back to the saved YAML values
  }

  async function noteMissionStarted(typeLabel: string) {
    await maybeStartOdomRecording();
    holdMissionInputs();
    const label = missionRecordName.trim();
    appendLog(`[missions] recorded as "${label}" (${typeLabel})\n\n`);
    const used = new Set(takenNames);
    used.add(label.toLowerCase());
    writeLocalMissionNames([...used]);
    setTakenNames(used);
    let next = missionNameSeq + 1;
    while (used.has(`mission ${next}`)) next += 1;
    missionNameEditedRef.current = false;
    setMissionNameSeq(next);
    setMissionRecordName(`Mission ${next}`);
    void refreshTakenNames();
  }

  const [missionRunning, setMissionRunning] = useState(false);
  const [missionStatusView, setMissionStatusView] = useState<StatusView>("checking");
  // Repo defaults (control_2d_default.yaml) — vehicle Reload overwrites when connected.
  const [pid2d, setPid2d] = useState({
    kp_u: "1.6", ki_u: "0.08", kd_u: "0.10",
    kp_v: "1.4", ki_v: "0.08", kd_v: "0.10",
    kp_yaw: "1.15", ki_yaw: "0.05", kd_yaw: "0.55",
    // Pose station-keeping gains + hard controller velocity caps (missions own operating speeds)
    kp_xy: "0.45", kd_xy: "0.55",
    max_xy_speed: "0.25", max_surge_speed: "0.30", max_sway_speed: "0.20",
  });
  // Repo defaults (pid_control_default.yaml) — vehicle Reload overwrites when connected.
  const [pid3d, setPid3d] = useState({
    kp_xy: "6.0", kd_xy: "2.0",
    kp_z: "8.0", kd_z: "3.0", ki_z: "0.012",
    heave_bias: "0.82", z_integral_limit: "50.0",
    kp_yaw: "1.40", kd_yaw: "0.60",
    kp_roll: "1.60", kd_roll: "0.45", ki_roll: "0.05",
    kp_pitch: "0.50", kd_pitch: "0.20", ki_pitch: "0.05",
    lim_surge: "0.55", lim_sway: "0.55", lim_heave: "1.70",
    lim_roll: "0.35", lim_pitch: "0.15", lim_yaw: "0.70",
    max_xy_speed: "0.25", heave_priority_depth: "0.25", hydro_max: "0.3",
    // Speed mode (LOS/ILOS) — same law and starting gains as 2D
    kp_u: "1.6", ki_u: "0.08", kd_u: "0.10",
    kp_v: "1.4", ki_v: "0.08", kd_v: "0.10",
    max_surge_speed: "0.30", max_sway_speed: "0.20",
  });

  const [points2d, setPoints2d] = useState<XY[]>(restored?.points2d ?? DEFAULT_POINTS_2D);
  const [points3d, setPoints3d] = useState<XYZ[]>(
    restored?.points3d ? restored.points3d.map(toWaypoint3d) : DEFAULT_POINTS_3D
  );
  const [ptCruiseSpeed, setPtCruiseSpeed] = useState(restored?.ptCruiseSpeed ?? "0.18");
  const [ptGlideSpeed, setPtGlideSpeed] = useState(restored?.ptGlideSpeed ?? "0.12");
  const [hoverDepth, setHoverDepth] = useState(restored?.hoverDepth ?? "1.0");
  const [diveSpeed, setDiveSpeed] = useState(restored?.diveSpeed ?? "0.15");
  const [stationPoint, setStationPoint] = useState(
    restored?.stationPoint ? { ...DEFAULT_STATION, ...restored.stationPoint } : DEFAULT_STATION
  );
  const [dwellPoint, setDwellPoint] = useState(
    restored?.dwellPoint ? { ...DEFAULT_DWELL, ...restored.dwellPoint } : DEFAULT_DWELL
  );
  const [circlePoint, setCirclePoint] = useState(
    restored?.circlePoint ? { ...DEFAULT_CIRCLE, ...restored.circlePoint } : DEFAULT_CIRCLE
  );
  // Same LOS/ILOS parameters in 2D and 3D (3D adds the depth gate); repo YAML defaults.
  const [pt2dParams, setPt2dParams] = useState({ ...LOS_DEFAULTS, ...ILOS_EXTRA_DEFAULTS });
  const [pt2dLosParams, setPt2dLosParams] = useState({ ...LOS_DEFAULTS });
  const [pt3dParams, setPt3dParams] = useState({ ...LOS_DEFAULTS, ...ILOS_EXTRA_DEFAULTS, ...DEPTH_GATE_DEFAULTS });
  const [pt3dLosParams, setPt3dLosParams] = useState({ ...LOS_DEFAULTS, ...DEPTH_GATE_DEFAULTS });

  const parsedPoints2d = useMemo(() => {
    const out: { x: number; y: number }[] = [];
    for (const p of points2d) {
      const x = Number(p.x);
      const y = Number(p.y);
      if (!Number.isFinite(x) || !Number.isFinite(y)) return null;
      out.push({ x, y });
    }
    return out;
  }, [points2d]);

  const parsedPoints3d = useMemo(() => {
    const out: { x: number; y: number; z: number; roll: number; pitch: number; yaw: number }[] = [];
    for (const p of points3d) {
      const x = Number(p.x);
      const y = Number(p.y);
      const z = Number(p.z);
      const roll = Number(p.roll);
      const pitch = Number(p.pitch);
      const yaw = Number(p.yaw);
      if (![x, y, z, roll, pitch, yaw].every(Number.isFinite)) return null;
      if (p.roll.trim() === "" || p.pitch.trim() === "" || p.yaw.trim() === "") return null;
      out.push({ x, y, z, roll, pitch, yaw });
    }
    return out;
  }, [points3d]);

  const parsedPtSpeeds = useMemo(() => {
    const u_cruise = Number(ptCruiseSpeed);
    if (ptCruiseSpeed.trim() === "" || !Number.isFinite(u_cruise) || u_cruise < 0.02 || u_cruise > 0.6) {
      return null;
    }
    if (!is3d) return { u_cruise };
    const glide_heave_speed = Number(ptGlideSpeed);
    if (
      ptGlideSpeed.trim() === "" ||
      !Number.isFinite(glide_heave_speed) ||
      glide_heave_speed < 0.02 ||
      glide_heave_speed > 0.6
    ) {
      return null;
    }
    return { u_cruise, glide_heave_speed };
  }, [ptCruiseSpeed, ptGlideSpeed, is3d]);

  function loadWaypointsFromResponse(j: MissionParamsResponse) {
    // A started mission's own waypoints stay on screen; YAML defaults would overwrite them.
    if (inputsHeldRef.current) return;
    if (typeof j.u_cruise === "number" && Number.isFinite(j.u_cruise)) {
      setPtCruiseSpeed(String(j.u_cruise));
    }
    if (is3d && typeof j.glide_heave_speed === "number" && Number.isFinite(j.glide_heave_speed)) {
      setPtGlideSpeed(String(j.glide_heave_speed));
    }
    const xs = Array.isArray(j.waypoints_x) ? j.waypoints_x : null;
    const ys = Array.isArray(j.waypoints_y) ? j.waypoints_y : null;
    const zs = Array.isArray(j.waypoints_z) ? j.waypoints_z : null;

    if (!xs || !ys) return;
    const n = is3d ? Math.min(xs.length, ys.length, zs?.length ?? 0) : Math.min(xs.length, ys.length);
    if (n < 2) return;

    if (is3d && zs) {
      setPoints3d(
        Array.from({ length: n }, (_, i) =>
          toWaypoint3d({ x: String(xs[i]), y: String(ys[i]), z: String(zs[i]) })
        )
      );
    } else if (!is3d) {
      setPoints2d(
        Array.from({ length: n }, (_, i) => ({
          x: String(xs[i]),
          y: String(ys[i]),
        }))
      );
    }
  }

  function numericEntries(j: MissionParamsResponse): Array<[string, number]> {
    return Object.entries(j).filter((entry): entry is [string, number] => typeof entry[1] === "number" && Number.isFinite(entry[1]));
  }

  const pointParamFields: Array<[string, string]> = [
    ...LOS_PARAM_FIELDS,
    ...((is3d ? guidance3d : guidance2d) === "ilos" ? ILOS_EXTRA_FIELDS : []),
    ...(is3d ? DEPTH_GATE_FIELDS : []),
  ];

  const parsedHoverDepth = useMemo(() => {
    const d = Number(hoverDepth);
    const v = Number(diveSpeed);
    if (hoverDepth.trim() === "" || diveSpeed.trim() === "") return null;
    if (!Number.isFinite(d) || !Number.isFinite(v)) return null;
    if (v < 0.02 || v > 0.6) return null;
    return { depth: d, dive_speed: v };
  }, [hoverDepth, diveSpeed]);

  const parsedStationPoint = useMemo(() => {
    const x = Number(stationPoint.x);
    const y = Number(stationPoint.y);
    const z = Number(stationPoint.z);
    const roll = Number(stationPoint.roll);
    const pitch = Number(stationPoint.pitch);
    const yaw = Number(stationPoint.yaw);
    const approach_speed = Number(stationPoint.speed);
    if (stationPoint.speed.trim() === "") return null;
    if (![x, y, z, roll, pitch, yaw, approach_speed].every(Number.isFinite)) return null;
    if (approach_speed < 0.02 || approach_speed > 0.6) return null;
    return { x, y, z, roll, pitch, yaw, approach_speed };
  }, [stationPoint]);

  const parsedStationPoint2d = useMemo(() => {
    const x = Number(stationPoint.x);
    const y = Number(stationPoint.y);
    const yaw = Number(stationPoint.yaw);
    const approach_speed = Number(stationPoint.speed);
    if (stationPoint.speed.trim() === "") return null;
    if (![x, y, yaw, approach_speed].every(Number.isFinite)) return null;
    if (approach_speed < 0.02 || approach_speed > 0.6) return null;
    return { x, y, yaw, approach_speed };
  }, [stationPoint]);

  const parsedDwell = useMemo(() => {
    const x = Number(dwellPoint.x);
    const y = Number(dwellPoint.y);
    const z = Number(dwellPoint.z);
    const pitch = Number(dwellPoint.pitch);
    const yaw = Number(dwellPoint.yaw);
    const approach_speed = Number(dwellPoint.speed);
    const initial_hold_s = Number(dwellPoint.initialHoldS);
    const cycles = Number(dwellPoint.cycles);
    if (dwellPoint.speed.trim() === "") return null;
    if (![x, y, z, pitch, yaw, approach_speed, initial_hold_s, cycles].every(Number.isFinite)) return null;
    if (approach_speed < 0.02 || approach_speed > 0.6) return null;
    if (cycles < 1 || !Number.isInteger(cycles)) return null;
    if (initial_hold_s < 0) return null;
    return { x, y, z, pitch, yaw, approach_speed, initial_hold_s, cycles, cycle_hold_s: 10, roll_hold_s: 4 };
  }, [dwellPoint]);

  const parsedCircle = useMemo(() => {
    const x = Number(circlePoint.x);
    const y = Number(circlePoint.y);
    const radius = Number(circlePoint.radius);
    const z = Number(circlePoint.z);
    const laps = Number(circlePoint.laps);
    const speed = Number(circlePoint.speed);
    if (![x, y, radius, z, laps, speed].every(Number.isFinite)) return null;
    if (circlePoint.radius.trim() === "" || circlePoint.laps.trim() === "" || circlePoint.speed.trim() === "") return null;
    if (radius < 0.3 || z < 0 || laps < 0) return null;
    if (speed < 0.02 || speed > 0.6) return null;
    return { x, y, radius, z, laps, speed, direction: circlePoint.direction };
  }, [circlePoint]);

  async function refreshStatus() {
    const missionStatusPath =
      is3d && missionTab === 1
        ? `/api/missions3d/depth-control/status`
        : is3d && missionTab === 2
          ? `/api/missions3d/station-keeping/status`
          : is3d && missionTab === 3
            ? `/api/missions3d/dwell/status`
            : is3d && missionTab === 4
              ? `/api/missions3d/circle/status`
            : !is3d && missionTab === 1
              ? `/api/missions/station-keeping/status`
              : is3d
                ? guidance3d === "ilos"
                  ? `/api/missions3d/point-tracking/status`
                  : `/api/missions3d/point-tracking-los/status`
                : guidance2d === "ilos"
                  ? `/api/missions/point-tracking/status`
                  : `/api/missions/point-tracking-los/status`;

    // Keep status resilient: one failing endpoint should not reset others to INACTIVE.
    const [missionRes] = await Promise.allSettled([apiFetch(missionStatusPath)]);

    if (missionRes.status === "fulfilled" && missionRes.value.ok) {
      try {
        const j = (await missionRes.value.json()) as { running?: boolean };
        const running = !!j.running;
        // Mission ended without this panel's Stop (stopped elsewhere / crashed): drop held inputs.
        const held = readMissionInputs(mode);
        if (
          !running &&
          held &&
          held.tab === missionTab &&
          held.guidance === (is3d ? guidance3d : guidance2d) &&
          Date.now() - held.savedAt > 20000
        ) {
          inputsHeldRef.current = false;
          clearMissionInputs(mode);
        }
        setMissionRunning(running);
        setMissionStatusView(running ? "active" : "inactive");
      } catch {
        setMissionStatusView("unknown");
      }
    } else {
      setMissionStatusView("unknown");
    }
  }

  useEffect(() => {
    const maxTab = is3d ? 4 : 1;
    if (missionTab > maxTab) setMissionTab(0);
  }, [is3d, missionTab]);

  useEffect(() => {
    setMissionStatusView("checking");
    void refreshStatus();
    void onRefreshControlStatus();
    void loadPid();
    void loadPointTrackingParams();
    const id = window.setInterval(() => void refreshStatus(), 1500);
    return () => window.clearInterval(id);
  }, [is3d, guidance2d, guidance3d, missionTab, onRefreshControlStatus]);

  async function loadPid() {
    try {
      const r = await apiFetch(is3d ? `/api/control3d/pid` : `/api/control2d/pid`);
      if (!r.ok) return;
      const j = (await r.json()) as Record<string, number>;
      if (is3d) {
        setPid3d((prev) => ({
          ...prev,
          ...Object.fromEntries(
            Object.entries(j).map(([k, v]) => [k, Number.isFinite(v) ? String(v) : prev[k as keyof typeof prev]])
          ),
        }));
      } else {
        setPid2d((prev) => ({
          ...prev,
          ...Object.fromEntries(
            Object.entries(j).map(([k, v]) => [k, Number.isFinite(v) ? String(v) : prev[k as keyof typeof prev]])
          ),
        }));
      }
    } catch {
      // ignore
    }
  }

  async function savePid() {
    const current = is3d ? pid3d : pid2d;
    const body = Object.fromEntries(
      Object.entries(current).map(([k, v]) => [k, Number(v)])
    ) as Record<string, number>;
    if (Object.values(body).some((v) => !Number.isFinite(v))) {
      appendLog("[missions] PID save failed: all values must be valid numbers\n\n");
      return;
    }
    setBusy("save_pid");
    try {
      const r = await apiFetch(is3d ? `/api/control3d/pid` : `/api/control2d/pid`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(body),
      });
      const j = (await r.json().catch(() => null)) as { code?: number; stderr?: string } | null;
      if (!r.ok || j?.code !== 0) {
        appendLog(`[missions] PID save failed: ${j?.stderr ?? r.status}\n\n`);
      } else {
        appendLog(`[missions] ${is3d ? "3D" : "2D"} PID values saved to control YAML\n\n`);
      }
    } catch (e) {
      appendLog(`[missions] PID save error: ${String(e)}\n\n`);
    } finally {
      setBusy(null);
    }
  }

  async function launchControl() {
    if (otherControlRunning) {
      appendLog(
        `[missions] ${is3d ? "3D" : "2D"} controller blocked: ${otherLabel} controller is already running (stop it first)\n\n`
      );
      return;
    }
    setBusy("control");
    try {
      const r = await apiFetch(is3d ? `/api/control3d/start` : `/api/control2d/start`, { method: "POST" });
      const j = (await r.json().catch(() => null)) as { code?: number; stderr?: string } | null;
      if (!r.ok || j?.code !== 0) {
        appendLog(`[missions] control launch failed: ${j?.stderr ?? r.status}\n\n`);
      } else {
        appendLog("[missions] control launch started\n\n");
      }
      void onRefreshControlStatus();
      void refreshStatus();
    } catch (e) {
      appendLog(`[missions] control launch error: ${String(e)}\n\n`);
      void onRefreshControlStatus();
    } finally {
      setBusy(null);
    }
  }

  async function stopControl() {
    setBusy("control_stop");
    try {
      const r = await apiFetch(is3d ? `/api/control3d/stop` : `/api/control2d/stop`, { method: "POST" });
      const j = (await r.json().catch(() => null)) as { code?: number; stderr?: string } | null;
      if (!r.ok || j?.code !== 0) {
        appendLog(`[missions] control stop failed: ${j?.stderr ?? r.status}\n\n`);
      } else {
        appendLog("[missions] control stopped\n\n");
      }
      void onRefreshControlStatus();
      void refreshStatus();
    } catch (e) {
      appendLog(`[missions] control stop error: ${String(e)}\n\n`);
      void onRefreshControlStatus();
    } finally {
      setBusy(null);
    }
  }

  async function loadPointTrackingParams() {
    try {
      const r = await apiFetch(is3d
        ? guidance3d === "ilos"
          ? `/api/missions3d/point-tracking/params`
          : `/api/missions3d/point-tracking-los/params`
        : guidance2d === "ilos"
          ? `/api/missions/point-tracking/params`
          : `/api/missions/point-tracking-los/params`);
      if (!r.ok) return;
      const j = (await r.json()) as MissionParamsResponse;
      if (is3d) {
        if (guidance3d === "ilos") {
          setPt3dParams((prev) => ({
            ...prev,
            ...Object.fromEntries(
              numericEntries(j)
                .filter(([k]) => k in prev)
                .map(([k, v]) => [k, String(v)])
            ),
          }));
        } else {
          setPt3dLosParams((prev) => ({
            ...prev,
            ...Object.fromEntries(
              numericEntries(j)
                .filter(([k]) => k in prev)
                .map(([k, v]) => [k, String(v)])
            ),
          }));
        }
      } else {
        if (guidance2d === "ilos") {
          setPt2dParams((prev) => ({
            ...prev,
            ...Object.fromEntries(
              numericEntries(j)
                .filter(([k]) => k in prev)
                .map(([k, v]) => [k, String(v)])
            ),
          }));
        } else {
          setPt2dLosParams((prev) => ({
            ...prev,
            ...Object.fromEntries(
              numericEntries(j)
                .filter(([k]) => k in prev)
                .map(([k, v]) => [k, String(v)])
            ),
          }));
        }
      }
      loadWaypointsFromResponse(j);
    } catch {
      // ignore
    }
  }

  async function savePointTrackingParams() {
    const current = is3d
      ? guidance3d === "ilos"
        ? pt3dParams
        : pt3dLosParams
      : guidance2d === "ilos"
        ? pt2dParams
        : pt2dLosParams;
    const body = Object.fromEntries(
      Object.entries(current).map(([k, v]) => [k, Number(v)])
    ) as Record<string, number>;
    if (Object.values(body).some((v) => !Number.isFinite(v))) {
      appendLog("[missions] Point-tracking parameter save failed: all values must be valid numbers\n\n");
      return;
    }
    setBusy("save_point_params");
    try {
      const r = await apiFetch(
        is3d
          ? guidance3d === "ilos"
            ? `/api/missions3d/point-tracking/params`
            : `/api/missions3d/point-tracking-los/params`
          : guidance2d === "ilos"
            ? `/api/missions/point-tracking/params`
            : `/api/missions/point-tracking-los/params`,
        {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(body),
      });
      const j = (await r.json().catch(() => null)) as { code?: number; stderr?: string } | null;
      if (!r.ok || j?.code !== 0) {
        appendLog(`[missions] Point-tracking parameter save failed: ${j?.stderr ?? r.status}\n\n`);
      } else {
        appendLog("[missions] Point-tracking parameters saved\n\n");
      }
    } catch (e) {
      appendLog(`[missions] Point-tracking parameter save error: ${String(e)}\n\n`);
    } finally {
      setBusy(null);
    }
  }

  async function warnIfSafetyInactive() {
    try {
      const r = await apiFetch("/api/safety/status");
      const j = (await r.json().catch(() => null)) as { safetyRunning?: boolean } | null;
      if (!r.ok || !j?.safetyRunning) {
        appendLog(
          "[missions] warning: Safety is not running — keep-out / wall inhibit is off. Start Safety (FS450) before wet runs.\n\n"
        );
      }
    } catch {
      appendLog("[missions] warning: could not check Safety status\n\n");
    }
  }

  async function startPointTracking() {
    if (!requireMissionName()) return;
    if (navRunning !== true) {
      appendLog("[missions] point-tracking blocked: navigation is inactive\n\n");
      return;
    }
    if (!controlRunning) {
      appendLog("[missions] point-tracking blocked: controller is inactive\n\n");
      return;
    }
    await warnIfSafetyInactive();
    const points = is3d ? parsedPoints3d : parsedPoints2d;
    if (!points || points.length < 2) {
      appendLog(`[missions] provide at least 2 valid NED points\n\n`);
      return;
    }
    if (!parsedPtSpeeds) {
      appendLog(
        `[missions] enter valid mission speed (0.02–0.60 m/s)${is3d ? " and depth speed (0.02–0.60 m/s)" : ""}\n\n`
      );
      return;
    }
    setBusy("point_tracking");
    appendLog(
      `[missions] starting ${is3d ? "3D" : "2D"} point-tracking (${is3d ? guidance3d : guidance2d}) ` +
        `at cruise=${parsedPtSpeeds.u_cruise.toFixed(2)} m/s` +
        (parsedPtSpeeds.glide_heave_speed != null ? ` depth_speed=${parsedPtSpeeds.glide_heave_speed.toFixed(2)} m/s` : "") +
        `...\n\n`
    );
    try {
      const controller = new AbortController();
      const timeoutId = window.setTimeout(() => controller.abort(), 8000);
      const r = await apiFetch(
        is3d
          ? guidance3d === "ilos"
            ? `/api/missions3d/point-tracking/start`
            : `/api/missions3d/point-tracking-los/start`
          : guidance2d === "ilos"
            ? `/api/missions/point-tracking/start`
            : `/api/missions/point-tracking-los/start`,
        {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(withMissionLabel({ points, ...parsedPtSpeeds })),
        signal: controller.signal,
      });
      window.clearTimeout(timeoutId);
      const j = (await r.json().catch(() => null)) as { code?: number; stderr?: string } | null;
      if (!r.ok || j?.code !== 0) {
        appendLog(`[missions] point-tracking start failed: ${j?.stderr ?? r.status}\n\n`);
      } else {
        const typeLabel = `${is3d ? "3D" : "2D"} point-tracking (${is3d ? guidance3d : guidance2d})`;
        appendLog(`[missions] ${typeLabel} started with ${points.length} points\n\n`);
        await noteMissionStarted(typeLabel);
        setMissionRunning(true);
        setMissionStatusView("active");
        onMissionStarted?.();
      }
      void refreshStatus();
    } catch (e) {
      appendLog(
        `[missions] point-tracking start error: ${
          e instanceof DOMException && e.name === "AbortError"
            ? "request timed out (8s) - check backend mission start API/server logs"
            : String(e)
        }\n\n`
      );
    } finally {
      setBusy(null);
    }
  }

  async function stopPointTracking() {
    setBusy("point_tracking_stop");
    appendLog(`[missions] stopping ${is3d ? "3D" : "2D"} point-tracking (${is3d ? guidance3d : guidance2d})...\n\n`);
    try {
      const controller = new AbortController();
      const timeoutId = window.setTimeout(() => controller.abort(), 8000);
      const r = await apiFetch(
        is3d
          ? guidance3d === "ilos"
            ? `/api/missions3d/point-tracking/stop`
            : `/api/missions3d/point-tracking-los/stop`
          : guidance2d === "ilos"
            ? `/api/missions/point-tracking/stop`
            : `/api/missions/point-tracking-los/stop`,
        { method: "POST", signal: controller.signal }
      );
      window.clearTimeout(timeoutId);
      const j = (await r.json().catch(() => null)) as { code?: number; stderr?: string } | null;
      if (!r.ok || j?.code !== 0) {
        appendLog(`[missions] point-tracking stop failed: ${j?.stderr ?? r.status}\n\n`);
      } else {
        appendLog(`[missions] ${is3d ? "3D" : "2D"} point-tracking stopped\n\n`);
        await finishMission();
      }
      void refreshStatus();
    } catch (e) {
      appendLog(
        `[missions] point-tracking stop error: ${
          e instanceof DOMException && e.name === "AbortError"
            ? "request timed out (8s) - check backend mission stop API/server logs"
            : String(e)
        }\n\n`
      );
      void refreshStatus();
    } finally {
      setBusy(null);
    }
  }

  async function startDepthControl() {
    if (!is3d) return;
    if (!requireMissionName()) return;
    if (navRunning !== true) {
      appendLog("[missions] depth-control blocked: navigation is inactive\n\n");
      return;
    }
    if (!controlRunning) {
      appendLog("[missions] depth-control blocked: controller is inactive\n\n");
      return;
    }
    await warnIfSafetyInactive();
    if (parsedHoverDepth == null) {
      appendLog("[missions] enter valid hover depth (m) and dive speed (0.02–0.60 m/s)\n\n");
      return;
    }
    setBusy("depth_control");
    const { depth, dive_speed } = parsedHoverDepth;
    appendLog(
      `[missions] starting 3D depth-control hover at ${depth.toFixed(3)} m (dive speed ${dive_speed.toFixed(2)} m/s)...\n\n`
    );
    try {
      const controller = new AbortController();
      const timeoutId = window.setTimeout(() => controller.abort(), 8000);
      const r = await apiFetch(`/api/missions3d/depth-control/start`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(withMissionLabel({ depth, dive_speed })),
        signal: controller.signal,
      });
      window.clearTimeout(timeoutId);
      const j = (await r.json().catch(() => null)) as { code?: number; stderr?: string; skipped?: boolean } | null;
      if (!r.ok || (j?.code !== undefined && j.code !== 0)) {
        appendLog(`[missions] depth-control start failed: ${j?.stderr ?? r.status}\n\n`);
      } else {
        appendLog(
          j?.skipped
            ? "[missions] 3D depth-control already running\n\n"
            : `[missions] 3D depth-control started (target depth ${depth.toFixed(3)} m, dive ${dive_speed.toFixed(2)} m/s)\n\n`
        );
        await noteMissionStarted("3D depth-control");
        setMissionRunning(true);
        setMissionStatusView("active");
        onMissionStarted?.();
      }
      void refreshStatus();
    } catch (e) {
      appendLog(
        `[missions] depth-control start error: ${
          e instanceof DOMException && e.name === "AbortError" ? "timeout" : String(e)
        }\n\n`
      );
      void refreshStatus();
    } finally {
      setBusy(null);
    }
  }

  async function stopDepthControl() {
    setBusy("depth_control_stop");
    appendLog("[missions] stopping 3D depth-control...\n\n");
    try {
      const r = await apiFetch(`/api/missions3d/depth-control/stop`, { method: "POST" });
      const j = (await r.json().catch(() => null)) as { code?: number; stderr?: string } | null;
      if (!r.ok) {
        appendLog(`[missions] depth-control stop failed: ${j?.stderr ?? r.status}\n\n`);
      } else {
        appendLog("[missions] 3D depth-control stopped\n\n");
        await finishMission();
        setMissionRunning(false);
        setMissionStatusView("inactive");
      }
      void refreshStatus();
    } catch (e) {
      appendLog(`[missions] depth-control stop error: ${String(e)}\n\n`);
      void refreshStatus();
    } finally {
      setBusy(null);
    }
  }

  async function startStationKeeping() {
    if (!requireMissionName()) return;
    if (navRunning !== true) {
      appendLog("[missions] station-keeping blocked: navigation is inactive\n\n");
      return;
    }
    if (!controlRunning) {
      appendLog("[missions] station-keeping blocked: controller is inactive\n\n");
      return;
    }
    await warnIfSafetyInactive();

    if (!is3d) {
      if (!parsedStationPoint2d) {
        appendLog("[missions] enter a valid 2D station pose (N, E, yaw, speed 0.02–0.60 m/s)\n\n");
        return;
      }
      setBusy("station_keeping");
      const { x, y, yaw, approach_speed } = parsedStationPoint2d;
      appendLog(
        `[missions] starting 2D station-keeping at NED (${x.toFixed(3)}, ${y.toFixed(3)}) yaw=${yaw.toFixed(1)}° speed=${approach_speed.toFixed(2)} m/s...\n\n`
      );
      try {
        const controller = new AbortController();
        const timeoutId = window.setTimeout(() => controller.abort(), 8000);
        const r = await apiFetch(`/api/missions/station-keeping/start`, {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify(withMissionLabel({ x, y, yaw, approach_speed })),
          signal: controller.signal,
        });
        window.clearTimeout(timeoutId);
        const j = (await r.json().catch(() => null)) as { code?: number; stderr?: string; skipped?: boolean } | null;
        if (!r.ok || (j?.code !== undefined && j.code !== 0)) {
          appendLog(`[missions] station-keeping start failed: ${j?.stderr ?? r.status}\n\n`);
        } else {
          appendLog(
            j?.skipped
              ? "[missions] 2D station-keeping already running\n\n"
              : `[missions] 2D station-keeping started at NED (${x.toFixed(3)}, ${y.toFixed(3)}) yaw=${yaw.toFixed(1)}°\n\n`
          );
          await noteMissionStarted("2D station-keeping");
          setMissionRunning(true);
          setMissionStatusView("active");
          onMissionStarted?.();
        }
        void refreshStatus();
      } catch (e) {
        appendLog(
          `[missions] station-keeping start error: ${
            e instanceof DOMException && e.name === "AbortError" ? "timeout" : String(e)
          }\n\n`
        );
        void refreshStatus();
      } finally {
        setBusy(null);
      }
      return;
    }

    if (!parsedStationPoint) {
      appendLog("[missions] enter a valid 3D station pose (N, E, D, roll, pitch, yaw, speed 0.02–0.60 m/s)\n\n");
      return;
    }
    setBusy("station_keeping");
    const { x, y, z, roll, pitch, yaw, approach_speed } = parsedStationPoint;
    appendLog(
      `[missions] starting 3D station-keeping at (${x.toFixed(3)}, ${y.toFixed(3)}, ${z.toFixed(3)}) ` +
        `rpy=(${roll.toFixed(1)}, ${pitch.toFixed(1)}, ${yaw.toFixed(1)})° speed=${approach_speed.toFixed(2)} m/s...\n\n`
    );
    try {
      const controller = new AbortController();
      const timeoutId = window.setTimeout(() => controller.abort(), 8000);
      const r = await apiFetch(`/api/missions3d/station-keeping/start`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(withMissionLabel({ x, y, z, roll, pitch, yaw, approach_speed })),
        signal: controller.signal,
      });
      window.clearTimeout(timeoutId);
      const j = (await r.json().catch(() => null)) as { code?: number; stderr?: string; skipped?: boolean } | null;
      if (!r.ok || (j?.code !== undefined && j.code !== 0)) {
        appendLog(`[missions] station-keeping start failed: ${j?.stderr ?? r.status}\n\n`);
      } else {
        appendLog(
          j?.skipped
            ? "[missions] 3D station-keeping already running\n\n"
            : `[missions] 3D station-keeping started at (${x.toFixed(3)}, ${y.toFixed(3)}, ${z.toFixed(3)}) ` +
              `rpy=(${roll.toFixed(1)}, ${pitch.toFixed(1)}, ${yaw.toFixed(1)})°\n\n`
        );
        await noteMissionStarted("3D station-keeping");
        setMissionRunning(true);
        setMissionStatusView("active");
        onMissionStarted?.();
      }
      void refreshStatus();
    } catch (e) {
      appendLog(
        `[missions] station-keeping start error: ${
          e instanceof DOMException && e.name === "AbortError" ? "timeout" : String(e)
        }\n\n`
      );
      void refreshStatus();
    } finally {
      setBusy(null);
    }
  }

  async function stopStationKeeping() {
    setBusy("station_keeping_stop");
    const label = is3d ? "3D" : "2D";
    appendLog(`[missions] stopping ${label} station-keeping...\n\n`);
    try {
      const r = await apiFetch(is3d ? `/api/missions3d/station-keeping/stop` : `/api/missions/station-keeping/stop`, {
        method: "POST",
      });
      const j = (await r.json().catch(() => null)) as { code?: number; stderr?: string } | null;
      if (!r.ok) {
        appendLog(`[missions] station-keeping stop failed: ${j?.stderr ?? r.status}\n\n`);
      } else {
        appendLog(`[missions] ${label} station-keeping stopped\n\n`);
        await finishMission();
        setMissionRunning(false);
        setMissionStatusView("inactive");
      }
      void refreshStatus();
    } catch (e) {
      appendLog(`[missions] station-keeping stop error: ${String(e)}\n\n`);
      void refreshStatus();
    } finally {
      setBusy(null);
    }
  }

  async function startDwell() {
    if (!is3d) return;
    if (!requireMissionName()) return;
    if (navRunning !== true) {
      appendLog("[missions] dwell blocked: navigation is inactive\n\n");
      return;
    }
    if (!controlRunning) {
      appendLog("[missions] dwell blocked: controller is inactive\n\n");
      return;
    }
    await warnIfSafetyInactive();
    if (!parsedDwell) {
      appendLog("[missions] enter valid dwell inputs (N, E, D, pitch, yaw, speed 0.02–0.60 m/s, initial hold s, cycles≥1)\n\n");
      return;
    }
    setBusy("dwell");
    const { x, y, z, pitch, yaw, approach_speed, initial_hold_s, cycles, cycle_hold_s, roll_hold_s } = parsedDwell;
    appendLog(
      `[missions] starting 3D DWELL at (${x.toFixed(3)}, ${y.toFixed(3)}, ${z.toFixed(3)}) ` +
        `speed=${approach_speed.toFixed(2)} m/s initial_hold=${initial_hold_s.toFixed(1)}s cycles=${cycles} ` +
        `(each: ${cycle_hold_s}s hold then roll -45/0/+45)...\n\n`
    );
    try {
      const controller = new AbortController();
      const timeoutId = window.setTimeout(() => controller.abort(), 8000);
      const r = await apiFetch(`/api/missions3d/dwell/start`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(
          withMissionLabel({ x, y, z, pitch, yaw, approach_speed, initial_hold_s, cycles, cycle_hold_s, roll_hold_s })
        ),
        signal: controller.signal,
      });
      window.clearTimeout(timeoutId);
      const j = (await r.json().catch(() => null)) as { code?: number; stderr?: string; skipped?: boolean } | null;
      if (!r.ok || (j?.code !== undefined && j.code !== 0)) {
        appendLog(`[missions] dwell start failed: ${j?.stderr ?? r.status}\n\n`);
      } else {
        appendLog(
          j?.skipped
            ? "[missions] 3D DWELL already running\n\n"
            : `[missions] 3D DWELL started (${cycles} cycles)\n\n`
        );
        await noteMissionStarted("3D DWELL");
        setMissionRunning(true);
        setMissionStatusView("active");
        onMissionStarted?.();
      }
      void refreshStatus();
    } catch (e) {
      appendLog(
        `[missions] dwell start error: ${
          e instanceof DOMException && e.name === "AbortError" ? "timeout" : String(e)
        }\n\n`
      );
      void refreshStatus();
    } finally {
      setBusy(null);
    }
  }

  async function stopDwell() {
    setBusy("dwell_stop");
    appendLog("[missions] stopping 3D DWELL...\n\n");
    try {
      const r = await apiFetch(`/api/missions3d/dwell/stop`, { method: "POST" });
      const j = (await r.json().catch(() => null)) as { code?: number; stderr?: string } | null;
      if (!r.ok) {
        appendLog(`[missions] dwell stop failed: ${j?.stderr ?? r.status}\n\n`);
      } else {
        appendLog("[missions] 3D DWELL stopped\n\n");
        await finishMission();
        setMissionRunning(false);
        setMissionStatusView("inactive");
      }
      void refreshStatus();
    } catch (e) {
      appendLog(`[missions] dwell stop error: ${String(e)}\n\n`);
      void refreshStatus();
    } finally {
      setBusy(null);
    }
  }

  async function startCircle() {
    if (!is3d) return;
    if (!requireMissionName()) return;
    if (navRunning !== true) {
      appendLog("[missions] circle blocked: navigation is inactive\n\n");
      return;
    }
    if (!controlRunning) {
      appendLog("[missions] circle blocked: controller is inactive\n\n");
      return;
    }
    await warnIfSafetyInactive();
    if (!parsedCircle) {
      appendLog("[missions] enter valid circle inputs (N, E, radius ≥ 0.3, depth ≥ 0, laps ≥ 0, speed 0.02–0.60 m/s)\n\n");
      return;
    }
    setBusy("circle");
    const { x, y, radius, z, laps, speed, direction } = parsedCircle;
    appendLog(
      `[missions] starting 3D CIRCLE centre (${x.toFixed(2)}, ${y.toFixed(2)}) r=${radius.toFixed(2)} m ` +
        `depth=${z.toFixed(2)} m ${direction === "cw" ? "clockwise" : "counter-clockwise"} ` +
        `laps=${laps === 0 ? "until stopped" : laps} speed=${speed.toFixed(2)} m/s...\n\n`
    );
    try {
      const controller = new AbortController();
      const timeoutId = window.setTimeout(() => controller.abort(), 8000);
      const r = await apiFetch(`/api/missions3d/circle/start`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(
          withMissionLabel({ center_x: x, center_y: y, radius, depth: z, direction, laps, u_cruise: speed })
        ),
        signal: controller.signal,
      });
      window.clearTimeout(timeoutId);
      const j = (await r.json().catch(() => null)) as { code?: number; stderr?: string; skipped?: boolean } | null;
      if (!r.ok || (j?.code !== undefined && j.code !== 0)) {
        appendLog(`[missions] circle start failed: ${j?.stderr ?? r.status}\n\n`);
      } else {
        appendLog(j?.skipped ? "[missions] 3D CIRCLE already running\n\n" : "[missions] 3D CIRCLE started\n\n");
        await noteMissionStarted("3D CIRCLE");
        setMissionRunning(true);
        setMissionStatusView("active");
        onMissionStarted?.();
      }
      void refreshStatus();
    } catch (e) {
      appendLog(
        `[missions] circle start error: ${
          e instanceof DOMException && e.name === "AbortError" ? "timeout" : String(e)
        }\n\n`
      );
      void refreshStatus();
    } finally {
      setBusy(null);
    }
  }

  async function stopCircle() {
    setBusy("circle_stop");
    appendLog("[missions] stopping 3D CIRCLE...\n\n");
    try {
      const r = await apiFetch(`/api/missions3d/circle/stop`, { method: "POST" });
      const j = (await r.json().catch(() => null)) as { code?: number; stderr?: string } | null;
      if (!r.ok) {
        appendLog(`[missions] circle stop failed: ${j?.stderr ?? r.status}\n\n`);
      } else {
        appendLog("[missions] 3D CIRCLE stopped\n\n");
        await finishMission();
        setMissionRunning(false);
        setMissionStatusView("inactive");
      }
      void refreshStatus();
    } catch (e) {
      appendLog(`[missions] circle stop error: ${String(e)}\n\n`);
      void refreshStatus();
    } finally {
      setBusy(null);
    }
  }

  return (
    <Box sx={{ display: "flex", flexDirection: "column", flex: 1, minHeight: 0, overflow: "auto", p: 2, gap: 2 }}>
      <Box
        sx={{
          display: "flex",
          alignItems: "center",
          gap: 1.5,
          minHeight: 36,
          flexWrap: "wrap",
        }}
      >
        {navStatusView !== "active" ? (
          <Alert severity="warning" sx={{ py: 0, px: 1.5 }}>
            {navStatusView === "checking"
              ? "Navigation status is checking..."
              : "Navigation node is inactive."}
          </Alert>
        ) : (
          <Box sx={{ flex: 1 }} />
        )}
        <Box sx={{ flex: 1 }} />
        <Box sx={{ display: "flex", alignItems: "center", gap: 0.75 }}>
          <Typography variant="body2" sx={{ opacity: 0.75 }}>
            Navigation
          </Typography>
          <Chip
            label={
              navStatusView === "checking"
                ? "CHECKING"
                : navRunning
                  ? "ACTIVE"
                  : "INACTIVE"
            }
            color={
              navStatusView === "checking"
                ? "warning"
                : navRunning
                  ? "success"
                  : "default"
            }
            size="small"
          />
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
            CONTROL PANEL
          </Typography>
        </Box>
        {is3d ? (
          <Box sx={{ display: "grid", gridTemplateColumns: "repeat(4, minmax(120px, 1fr))", gap: 1 }}>
            {(Object.keys(pid3d) as Array<keyof typeof pid3d>).map((key) => (
              <TextField
                key={key}
                size="small"
                label={pidFieldLabel(key)}
                value={pid3d[key]}
                onChange={(e) => setPid3d((p) => ({ ...p, [key]: e.target.value }))}
              />
            ))}
          </Box>
        ) : (
          <Box sx={{ display: "grid", gap: 1.25 }}>
            <Box sx={{ display: "grid", gridTemplateColumns: "repeat(3, minmax(120px, 1fr))", gap: 1 }}>
              {(["u", "v", "yaw"] as const).map((axis) => (
                <Box key={axis} sx={{ display: "grid", gap: 1 }}>
                  <TextField
                    size="small"
                    label={pidFieldLabel(`kp_${axis}`)}
                    value={pid2d[`kp_${axis}` as keyof typeof pid2d]}
                    onChange={(e) => setPid2d((p) => ({ ...p, [`kp_${axis}`]: e.target.value }))}
                  />
                  <TextField
                    size="small"
                    label={pidFieldLabel(`ki_${axis}`)}
                    value={pid2d[`ki_${axis}` as keyof typeof pid2d]}
                    onChange={(e) => setPid2d((p) => ({ ...p, [`ki_${axis}`]: e.target.value }))}
                  />
                  <TextField
                    size="small"
                    label={pidFieldLabel(`kd_${axis}`)}
                    value={pid2d[`kd_${axis}` as keyof typeof pid2d]}
                    onChange={(e) => setPid2d((p) => ({ ...p, [`kd_${axis}`]: e.target.value }))}
                  />
                </Box>
              ))}
            </Box>
            <Box sx={{ display: "grid", gridTemplateColumns: "repeat(5, minmax(110px, 1fr))", gap: 1 }}>
              <TextField
                size="small"
                label={pidFieldLabel("kp_xy")}
                value={pid2d.kp_xy}
                onChange={(e) => setPid2d((p) => ({ ...p, kp_xy: e.target.value }))}
              />
              <TextField
                size="small"
                label={pidFieldLabel("kd_xy")}
                value={pid2d.kd_xy}
                onChange={(e) => setPid2d((p) => ({ ...p, kd_xy: e.target.value }))}
              />
              <TextField
                size="small"
                label={pidFieldLabel("max_xy_speed")}
                value={pid2d.max_xy_speed}
                onChange={(e) => setPid2d((p) => ({ ...p, max_xy_speed: e.target.value }))}
              />
              <TextField
                size="small"
                label={pidFieldLabel("max_surge_speed")}
                value={pid2d.max_surge_speed}
                onChange={(e) => setPid2d((p) => ({ ...p, max_surge_speed: e.target.value }))}
              />
              <TextField
                size="small"
                label={pidFieldLabel("max_sway_speed")}
                value={pid2d.max_sway_speed}
                onChange={(e) => setPid2d((p) => ({ ...p, max_sway_speed: e.target.value }))}
              />
            </Box>
          </Box>
        )}
        <Box sx={{ display: "flex", gap: 1 }}>
          <Button variant="contained" disabled={!!busy} onClick={() => void savePid()}>
            SAVE GAINS
          </Button>
          <Button variant="outlined" disabled={!!busy} onClick={() => void loadPid()}>
            Reload
          </Button>
        </Box>
        <Box sx={{ display: "flex", gap: 1, alignItems: "center", flexWrap: "wrap", justifyContent: "flex-end" }}>
          {otherControlRunning && !controlRunning && (
            <Typography variant="caption" color="warning.main" sx={{ mr: "auto" }}>
              Stop the {otherLabel} controller before starting {is3d ? "3D" : "2D"}.
            </Typography>
          )}
          <Button
            variant={controlRunning ? "contained" : "outlined"}
            color={controlRunning ? "success" : "primary"}
            disabled={
              busy === "control" ||
              busy === "control_stop" ||
              controlStatusView === "checking" ||
              (!controlRunning && otherControlRunning)
            }
            title={
              otherControlRunning && !controlRunning
                ? `${otherLabel} controller is running — stop it first`
                : undefined
            }
            onClick={() => void launchControl()}
          >
            {controlRunning ? "Controller Running" : "Run Controller"}
          </Button>
          <Button
            variant="outlined"
            color="error"
            disabled={busy === "control" || busy === "control_stop"}
            onClick={() => void stopControl()}
          >
            Stop Controller
          </Button>
          <Button
            variant="text"
            disabled={!!busy}
            onClick={async () => {
              await onRefreshControlStatus();
              await refreshStatus();
            }}
          >
            Refresh
          </Button>
          <Box sx={{ flex: 1 }} />
          <Box sx={{ display: "flex", alignItems: "center", gap: 0.75 }}>
            <Typography variant="body2" sx={{ opacity: 0.75 }}>
              Controller
            </Typography>
            <Chip
              label={
                controlStatusView === "checking"
                  ? "CHECKING"
                  : controlStatusView === "unknown"
                    ? "UNKNOWN"
                    : controlRunning
                      ? "ACTIVE"
                      : "INACTIVE"
              }
              color={
                controlStatusView === "checking" || controlStatusView === "unknown"
                  ? "warning"
                  : controlRunning
                    ? "success"
                    : "default"
              }
              size="small"
            />
          </Box>
        </Box>
      </Box>

      <Box
        sx={{
          border: "1px solid",
          borderColor: "rgba(255, 152, 0, 0.55)",
          bgcolor: "rgba(255, 152, 0, 0.16)",
          borderRadius: 1,
          p: 1.5,
          display: "flex",
          alignItems: "center",
          gap: 1.5,
          flexWrap: "wrap",
        }}
      >
        <TextField
          required
          label="Mission name"
          placeholder="e.g. Mission 1"
          value={missionRecordName}
          onChange={(e) => {
            missionNameEditedRef.current = true;
            setMissionRecordName(e.target.value);
          }}
          error={!missionNameOk}
          helperText={missionNameDuplicate ? "This mission name is already used" : undefined}
          sx={{
            minWidth: 280,
            maxWidth: 420,
            flex: 1,
            "& .MuiInputBase-input": { fontSize: "1.05rem", fontWeight: 600, py: 1.25 },
            "& .MuiInputLabel-root": { fontWeight: 700, color: "#fb8c00" },
            "& .MuiInputLabel-root.Mui-focused": { color: "#fb8c00" },
            "& .MuiOutlinedInput-root": {
              "& fieldset": { borderColor: "rgba(251, 140, 0, 0.55)" },
              "&:hover fieldset": { borderColor: "#fb8c00" },
              "&.Mui-focused fieldset": { borderColor: "#fb8c00" },
            },
          }}
        />
        <FormControlLabel
          control={
            <Checkbox
              checked={recordOdometry}
              onChange={(e) => setRecordOdometry(e.target.checked)}
              sx={{
                color: "#fb8c00",
                "&.Mui-checked": { color: "#fb8c00" },
              }}
            />
          }
          label="Record odometry data"
          sx={{
            ml: 0.5,
            "& .MuiFormControlLabel-label": { fontWeight: 600, color: "rgba(255,255,255,0.9)" },
          }}
        />
      </Box>

      <Tabs value={missionTab} onChange={(_e, v) => setMissionTab(v)}>
        <Tab label="Point Tracking" />
        {!is3d && <Tab label="Station keeping" />}
        {is3d && <Tab label="Depth control" />}
        {is3d && <Tab label="Station keeping" />}
        {is3d && <Tab label="DWELL" />}
        {is3d && <Tab label="CIRCLE" />}
      </Tabs>

      {missionTab === 0 && (
        <Box sx={{ display: "flex", flexDirection: "column", gap: 1.5, alignItems: "flex-start" }}>
          <MissionInfoBox>
            {is3d
              ? "Follow a sequence of NED waypoints with LOS or ILOS guidance (same speed/heading control as 2D); depth is held at the leg's target. The vehicle dives to the depth gate before moving, advances when inside the acceptance radius, and holds the final waypoint. At each waypoint the vehicle stops and settles to that point's exact pose (N, E, D, roll, pitch, yaw) before moving on; between points yaw follows the path."
              : "Follow a sequence of NED waypoints in the horizontal plane using LOS or ILOS guidance. The vehicle advances to the next point when inside the acceptance radius and holds the final waypoint."}
          </MissionInfoBox>
          <Box sx={{ display: "flex", gap: 2, alignItems: "flex-start", width: "100%" }}>
            <Box sx={{ display: "flex", flexDirection: "column", gap: 1.5, flex: "0 0 auto", width: "min-content" }}>
            <Box
              sx={{
                display: "flex",
                flexDirection: "column",
                gap: 1,
                minWidth: 0,
                border: "1px solid",
                borderColor: "divider",
                bgcolor: "rgba(255, 235, 59, 0.09)",
                borderRadius: 1,
                p: 1.25,
              }}
            >
              <Box
                sx={{
                  mx: -1.25,
                  mt: -1.25,
                  px: 1.25,
                  py: 0.75,
                  bgcolor: "rgba(191, 153, 0, 0.85)",
                  borderTopLeftRadius: 4,
                  borderTopRightRadius: 4,
                  display: "flex",
                  alignItems: "center",
                  justifyContent: "space-between",
                  gap: 1,
                }}
              >
                <Typography variant="subtitle2" sx={{ color: "rgba(0,0,0,0.87)", fontWeight: 700 }}>
                  Guidance parameters
                </Typography>
                <Chip
                  size="small"
                  icon={<CheckCircleIcon />}
                  label={(is3d ? guidance3d : guidance2d) === "ilos" ? "ILOS" : "LOS"}
                  color="success"
                  sx={{ fontWeight: 700 }}
                />
              </Box>
              <Box sx={{ display: "flex", gap: 1, flexWrap: "wrap", alignItems: "center", mb: 1.5 }}>
                <FormControl size="small" sx={{ minWidth: 110 }}>
                  <InputLabel id="guidance-select-label">SELECT</InputLabel>
                  <Select
                    labelId="guidance-select-label"
                    label="SELECT"
                    value={is3d ? guidance3d : guidance2d}
                    onChange={(e) => {
                      const v = e.target.value as "ilos" | "los";
                      if (is3d) setGuidance3d(v);
                      else setGuidance2d(v);
                    }}
                  >
                    <MenuItem value="ilos">ILOS</MenuItem>
                    <MenuItem value="los">LOS</MenuItem>
                  </Select>
                </FormControl>
                <Button variant="contained" disabled={!!busy} onClick={() => void savePointTrackingParams()}>
                  SAVE PARAMS
                </Button>
                <Button variant="outlined" disabled={!!busy} onClick={() => void loadPointTrackingParams()}>
                  Reload
                </Button>
              </Box>
              <Box
                sx={{
                  display: "grid",
                  gridTemplateColumns: "repeat(3, 125px)",
                  gap: 1,
                  mt: 0.5,
                }}
              >
                {pointParamFields.map(([key, label]) => (
                  <TextField
                    key={key}
                    size="small"
                    label={label}
                    value={
                      is3d
                        ? guidance3d === "ilos"
                          ? pt3dParams[key as keyof typeof pt3dParams]
                          : pt3dLosParams[key as keyof typeof pt3dLosParams]
                        : guidance2d === "ilos"
                          ? pt2dParams[key as keyof typeof pt2dParams]
                          : pt2dLosParams[key as keyof typeof pt2dLosParams]
                    }
                    onChange={(e) =>
                      is3d
                        ? guidance3d === "ilos"
                          ? setPt3dParams((p) => ({ ...p, [key]: e.target.value }))
                          : setPt3dLosParams((p) => ({ ...p, [key]: e.target.value }))
                        : guidance2d === "ilos"
                          ? setPt2dParams((p) => ({ ...p, [key]: e.target.value }))
                          : setPt2dLosParams((p) => ({ ...p, [key]: e.target.value }))
                    }
                  />
                ))}
              </Box>
            </Box>

            <Box
              sx={{
                display: "flex",
                flexDirection: "column",
                gap: 1,
                minWidth: 0,
                border: "1px solid",
                borderColor: "divider",
                bgcolor: "rgba(255, 235, 59, 0.09)",
                borderRadius: 1,
                p: 1.25,
              }}
            >
              <Box
                sx={{
                  mx: -1.25,
                  mt: -1.25,
                  px: 1.25,
                  py: 0.75,
                  bgcolor: "rgba(191, 153, 0, 0.85)",
                  borderTopLeftRadius: 4,
                  borderTopRightRadius: 4,
                }}
              >
                <Typography variant="subtitle2" sx={{ color: "rgba(0,0,0,0.87)", fontWeight: 700 }}>
                  Mission speed
                </Typography>
              </Box>
              <Box sx={{ display: "grid", gridTemplateColumns: "repeat(2, minmax(120px, 1fr))", gap: 1 }}>
                <TextField
                  size="small"
                  label="Cruise speed (m/s)"
                  value={ptCruiseSpeed}
                  onChange={(e) => setPtCruiseSpeed(e.target.value)}
                />
                {is3d && (
                  <TextField
                    size="small"
                    label="Depth speed (m/s)"
                    value={ptGlideSpeed}
                    onChange={(e) => setPtGlideSpeed(e.target.value)}
                  />
                )}
              </Box>
            </Box>
            </Box>

            <Box
              sx={{
                display: "flex",
                flexDirection: "column",
                gap: 1,
                flex: 1,
                minWidth: 0,
                border: "1px solid",
                borderColor: "divider",
                bgcolor: "rgba(255, 235, 59, 0.09)",
                borderRadius: 1,
                p: 1.25,
              }}
            >
              <Box
                sx={{
                  mx: -1.25,
                  mt: -1.25,
                  px: 1.25,
                  py: 0.75,
                  bgcolor: "rgba(191, 153, 0, 0.85)",
                  borderTopLeftRadius: 4,
                  borderTopRightRadius: 4,
                }}
              >
                <Typography variant="subtitle2" sx={{ color: "rgba(0,0,0,0.87)", fontWeight: 700 }}>
                  Waypoints (NED)
                </Typography>
              </Box>
              <Box sx={{ display: "flex", gap: 1, flexWrap: "wrap" }}>
                <Button
                  size="small"
                  variant="outlined"
                  onClick={() => {
                    if (is3d) {
                      setPoints3d((pts) => [...pts, toWaypoint3d({})]);
                    } else {
                      setPoints2d((pts) => [...pts, { x: "0.0", y: "0.0" }]);
                    }
                  }}
                >
                  Add Point
                </Button>
                <Button
                  size="small"
                  variant="outlined"
                  disabled={(is3d ? points3d.length : points2d.length) <= 2}
                  onClick={() => {
                    if (is3d) {
                      setPoints3d((pts) => pts.slice(0, -1));
                    } else {
                      setPoints2d((pts) => pts.slice(0, -1));
                    }
                  }}
                >
                  Remove Last
                </Button>
              </Box>
              <Box
                sx={{
                  display: "grid",
                  gridTemplateColumns: is3d
                    ? "auto repeat(6, minmax(78px, 1fr))"
                    : "auto repeat(2, minmax(120px, 1fr))",
                  gap: 1,
                }}
              >
                {(is3d ? points3d : points2d).map((p, i) => (
                  <Box key={i} sx={{ display: "contents" }}>
                    <Typography variant="body2" sx={{ fontWeight: 700, alignSelf: "center" }}>
                      P{i + 1}
                    </Typography>
                    <TextField
                      size="small"
                      label="N (m)"
                      value={p.x}
                      onChange={(e) => {
                        if (is3d) {
                          const next = [...points3d];
                          next[i] = { ...next[i], x: e.target.value };
                          setPoints3d(next);
                        } else {
                          const next = [...points2d];
                          next[i] = { ...next[i], x: e.target.value };
                          setPoints2d(next);
                        }
                      }}
                    />
                    <TextField
                      size="small"
                      label="E (m)"
                      value={p.y}
                      onChange={(e) => {
                        if (is3d) {
                          const next = [...points3d];
                          next[i] = { ...next[i], y: e.target.value };
                          setPoints3d(next);
                        } else {
                          const next = [...points2d];
                          next[i] = { ...next[i], y: e.target.value };
                          setPoints2d(next);
                        }
                      }}
                    />
                    {is3d &&
                      (
                        [
                          ["z", "D (m)"],
                          ["roll", "roll (°)"],
                          ["pitch", "pitch (°)"],
                          ["yaw", "yaw (°)"],
                        ] as const
                      ).map(([key, label]) => (
                        <TextField
                          key={key}
                          size="small"
                          label={label}
                          value={(p as XYZ)[key]}
                          onChange={(e) => {
                            const next = [...points3d];
                            next[i] = { ...next[i], [key]: e.target.value };
                            setPoints3d(next);
                          }}
                        />
                      ))}
                  </Box>
                ))}
              </Box>
              <Box sx={{ display: "flex", gap: 1, alignItems: "center", flexWrap: "wrap" }}>
                <Button
                  variant="contained"
                  color={missionRunning ? "success" : "primary"}
                  disabled={
                    !!busy ||
                    !missionNameOk ||
                    missionStatusView === "checking" ||
                    !parsedPtSpeeds ||
                    (is3d ? !parsedPoints3d : !parsedPoints2d)
                  }
                  onClick={() => void startPointTracking()}
                >
                  {missionRunning ? "Running" : "Start"}
                </Button>
                <Button
                  variant="outlined"
                  color="error"
                  disabled={!!busy}
                  onClick={() => void stopPointTracking()}
                >
                  Stop
                </Button>
                <Box sx={{ flex: 1 }} />
                <Box sx={{ display: "flex", alignItems: "center", gap: 0.75, ml: "auto" }}>
                  <Typography variant="body2" sx={{ opacity: 0.75 }}>
                    Mission
                  </Typography>
                  <Chip
                    size="small"
                    label={
                      missionStatusView === "checking"
                        ? "CHECKING"
                        : missionStatusView === "unknown"
                          ? "UNKNOWN"
                          : missionRunning
                            ? "ACTIVE"
                            : "INACTIVE"
                    }
                    color={
                      missionStatusView === "checking" || missionStatusView === "unknown"
                        ? "warning"
                        : missionRunning
                          ? "success"
                          : "default"
                    }
                  />
                </Box>
                {((is3d && !parsedPoints3d) || (!is3d && !parsedPoints2d) || !parsedPtSpeeds) && (
                  <Typography variant="caption" color="warning.main">
                    Enter valid coordinates and mission speed (0.02–0.60 m/s).
                  </Typography>
                )}
              </Box>
            </Box>
          </Box>
        </Box>
      )}
      {is3d && missionTab === 1 && (
        <Box sx={{ display: "flex", flexDirection: "column", gap: 1.5 }}>
          <MissionInfoBox>
            Hold a constant depth (NED z, meters positive down), ramping depth at the mission dive speed.
            Horizontal position (N, E) and heading are held where the mission starts.
          </MissionInfoBox>
          <Box sx={{ display: "flex", gap: 1.5, flexWrap: "wrap", alignItems: "flex-start" }}>
            <MissionInputCard title="Target depth">
              <TextField
                size="small"
                label="Hover depth (m)"
                value={hoverDepth}
                onChange={(e) => setHoverDepth(e.target.value)}
                sx={{ minWidth: 160 }}
              />
            </MissionInputCard>
            <MissionInputCard title="Mission speed">
              <TextField
                size="small"
                label="Dive speed (m/s)"
                value={diveSpeed}
                onChange={(e) => setDiveSpeed(e.target.value)}
                sx={{ width: 140 }}
              />
            </MissionInputCard>
          </Box>
          <Box sx={{ display: "flex", gap: 1, flexWrap: "wrap", alignItems: "center" }}>
            <Button
              variant="contained"
              color={missionRunning ? "success" : "primary"}
              disabled={!!busy || !missionNameOk || parsedHoverDepth == null || missionStatusView === "checking"}
              onClick={() => void startDepthControl()}
            >
              {missionRunning ? "Running" : "Start"}
            </Button>
            <Button
              variant="outlined"
              color="error"
              disabled={!!busy}
              onClick={() => void stopDepthControl()}
            >
              Stop
            </Button>
            <Box sx={{ flex: 1 }} />
            <Box sx={{ display: "flex", alignItems: "center", gap: 0.75 }}>
              <Typography variant="body2" sx={{ opacity: 0.75 }}>
                Mission
              </Typography>
              <Chip
                size="small"
                label={
                  missionStatusView === "checking"
                    ? "CHECKING"
                    : missionStatusView === "unknown"
                      ? "UNKNOWN"
                      : missionRunning
                        ? "ACTIVE"
                        : "INACTIVE"
                }
                color={
                  missionStatusView === "checking" || missionStatusView === "unknown"
                    ? "warning"
                    : missionRunning
                      ? "success"
                      : "default"
                }
              />
            </Box>
          </Box>
          {parsedHoverDepth == null && (
            <Typography variant="caption" color="warning.main">
              Enter valid numeric depth and dive speed (0.02–0.60 m/s).
            </Typography>
          )}
        </Box>
      )}

      {!is3d && missionTab === 1 && (
        <Box sx={{ display: "flex", flexDirection: "column", gap: 1.5 }}>
          <MissionInfoBox>
            Approach at the mission speed and hold a fixed NED position and yaw (0° = North). Max vehicle
            speed is capped by the controller.
          </MissionInfoBox>
          <Box sx={{ display: "flex", gap: 1.5, flexWrap: "wrap", alignItems: "flex-start" }}>
            <MissionInputCard title="Target pose">
              <Box sx={{ display: "flex", gap: 1, flexWrap: "wrap" }}>
                <TextField
                  size="small"
                  label="N (m)"
                  value={stationPoint.x}
                  onChange={(e) => setStationPoint((p) => ({ ...p, x: e.target.value }))}
                  sx={{ width: 110 }}
                />
                <TextField
                  size="small"
                  label="E (m)"
                  value={stationPoint.y}
                  onChange={(e) => setStationPoint((p) => ({ ...p, y: e.target.value }))}
                  sx={{ width: 110 }}
                />
                <TextField
                  size="small"
                  label="yaw (deg)"
                  value={stationPoint.yaw}
                  onChange={(e) => setStationPoint((p) => ({ ...p, yaw: e.target.value }))}
                  sx={{ width: 100 }}
                />
              </Box>
            </MissionInputCard>
            <MissionInputCard title="Mission speed">
              <TextField
                size="small"
                label="Speed (m/s)"
                value={stationPoint.speed}
                onChange={(e) => setStationPoint((p) => ({ ...p, speed: e.target.value }))}
                sx={{ width: 115 }}
              />
            </MissionInputCard>
          </Box>
          <Box sx={{ display: "flex", gap: 1, flexWrap: "wrap", alignItems: "center" }}>
            <Button
              variant="contained"
              color={missionRunning ? "success" : "primary"}
              disabled={!!busy || !missionNameOk || !parsedStationPoint2d || missionStatusView === "checking"}
              onClick={() => void startStationKeeping()}
            >
              {missionRunning ? "Running" : "Start"}
            </Button>
            <Button
              variant="outlined"
              color="error"
              disabled={!!busy}
              onClick={() => void stopStationKeeping()}
            >
              Stop
            </Button>
            <Box sx={{ flex: 1 }} />
            <Box sx={{ display: "flex", alignItems: "center", gap: 0.75 }}>
              <Typography variant="body2" sx={{ opacity: 0.75 }}>
                Mission
              </Typography>
              <Chip
                size="small"
                label={
                  missionStatusView === "checking"
                    ? "CHECKING"
                    : missionStatusView === "unknown"
                      ? "UNKNOWN"
                      : missionRunning
                        ? "ACTIVE"
                        : "INACTIVE"
                }
                color={
                  missionStatusView === "checking" || missionStatusView === "unknown"
                    ? "warning"
                    : missionRunning
                      ? "success"
                      : "default"
                }
              />
            </Box>
          </Box>
          {!parsedStationPoint2d && (
            <Typography variant="caption" color="warning.main">
              Enter valid numeric N, E, yaw, and speed (0.02–0.60 m/s).
            </Typography>
          )}
        </Box>
      )}

      {is3d && missionTab === 2 && (
        <Box sx={{ display: "flex", flexDirection: "column", gap: 1.5 }}>
          <MissionInfoBox>
            Dive to depth, translate at the mission speed to (N, E, D), and hold 6-DOF pose (roll, pitch,
            yaw). Max vehicle speed is capped by the controller.
          </MissionInfoBox>
          <Box sx={{ display: "flex", gap: 1.5, flexWrap: "wrap", alignItems: "flex-start" }}>
            <MissionInputCard title="Target pose">
              <Box sx={{ display: "flex", gap: 1, flexWrap: "wrap" }}>
                <TextField
                  size="small"
                  label="N (m)"
                  value={stationPoint.x}
                  onChange={(e) => setStationPoint((p) => ({ ...p, x: e.target.value }))}
                  sx={{ width: 100 }}
                />
                <TextField
                  size="small"
                  label="E (m)"
                  value={stationPoint.y}
                  onChange={(e) => setStationPoint((p) => ({ ...p, y: e.target.value }))}
                  sx={{ width: 100 }}
                />
                <TextField
                  size="small"
                  label="D (m)"
                  value={stationPoint.z}
                  onChange={(e) => setStationPoint((p) => ({ ...p, z: e.target.value }))}
                  sx={{ width: 100 }}
                />
              </Box>
              <Box sx={{ display: "flex", gap: 1, flexWrap: "wrap" }}>
                <TextField
                  size="small"
                  label="roll (deg)"
                  value={stationPoint.roll}
                  onChange={(e) => setStationPoint((p) => ({ ...p, roll: e.target.value }))}
                  sx={{ width: 100 }}
                />
                <TextField
                  size="small"
                  label="pitch (deg)"
                  value={stationPoint.pitch}
                  onChange={(e) => setStationPoint((p) => ({ ...p, pitch: e.target.value }))}
                  sx={{ width: 100 }}
                />
                <TextField
                  size="small"
                  label="yaw (deg)"
                  value={stationPoint.yaw}
                  onChange={(e) => setStationPoint((p) => ({ ...p, yaw: e.target.value }))}
                  sx={{ width: 100 }}
                />
              </Box>
            </MissionInputCard>
            <MissionInputCard title="Mission speed">
              <TextField
                size="small"
                label="Speed (m/s)"
                value={stationPoint.speed}
                onChange={(e) => setStationPoint((p) => ({ ...p, speed: e.target.value }))}
                sx={{ width: 115 }}
              />
            </MissionInputCard>
          </Box>
          <Box sx={{ display: "flex", gap: 1, flexWrap: "wrap", alignItems: "center" }}>
            <Button
              variant="contained"
              color={missionRunning ? "success" : "primary"}
              disabled={!!busy || !missionNameOk || !parsedStationPoint || missionStatusView === "checking"}
              onClick={() => void startStationKeeping()}
            >
              {missionRunning ? "Running" : "Start"}
            </Button>
            <Button
              variant="outlined"
              color="error"
              disabled={!!busy}
              onClick={() => void stopStationKeeping()}
            >
              Stop
            </Button>
            <Box sx={{ flex: 1 }} />
            <Box sx={{ display: "flex", alignItems: "center", gap: 0.75 }}>
              <Typography variant="body2" sx={{ opacity: 0.75 }}>
                Mission
              </Typography>
              <Chip
                size="small"
                label={
                  missionStatusView === "checking"
                    ? "CHECKING"
                    : missionStatusView === "unknown"
                      ? "UNKNOWN"
                      : missionRunning
                        ? "ACTIVE"
                        : "INACTIVE"
                }
                color={
                  missionStatusView === "checking" || missionStatusView === "unknown"
                    ? "warning"
                    : missionRunning
                      ? "success"
                      : "default"
                }
              />
            </Box>
          </Box>
          {!parsedStationPoint && (
            <Typography variant="caption" color="warning.main">
              Enter valid numeric N, E, D, roll, pitch, yaw, and speed (0.02–0.60 m/s).
            </Typography>
          )}
        </Box>
      )}

      {is3d && missionTab === 3 && (
        <Box sx={{ display: "flex", flexDirection: "column", gap: 1.5 }}>
          <MissionInfoBox>
            Approach at the mission speed to (N, E, D), hold pose, then run roll dwell cycles for attitude
            checks: each cycle holds ~10 s at roll 0°, then steps roll −45° → 0° → +45°. Max speed is capped
            by the controller.
          </MissionInfoBox>
          <Box sx={{ display: "flex", gap: 1.5, flexWrap: "wrap", alignItems: "flex-start" }}>
            <MissionInputCard title="Target pose & dwell">
              <Box sx={{ display: "flex", gap: 1, flexWrap: "wrap" }}>
                <TextField
                  size="small"
                  label="N (m)"
                  value={dwellPoint.x}
                  onChange={(e) => setDwellPoint((p) => ({ ...p, x: e.target.value }))}
                  sx={{ width: 100 }}
                />
                <TextField
                  size="small"
                  label="E (m)"
                  value={dwellPoint.y}
                  onChange={(e) => setDwellPoint((p) => ({ ...p, y: e.target.value }))}
                  sx={{ width: 100 }}
                />
                <TextField
                  size="small"
                  label="D (m)"
                  value={dwellPoint.z}
                  onChange={(e) => setDwellPoint((p) => ({ ...p, z: e.target.value }))}
                  sx={{ width: 100 }}
                />
                <TextField
                  size="small"
                  label="pitch (deg)"
                  value={dwellPoint.pitch}
                  onChange={(e) => setDwellPoint((p) => ({ ...p, pitch: e.target.value }))}
                  sx={{ width: 100 }}
                />
                <TextField
                  size="small"
                  label="yaw (deg)"
                  value={dwellPoint.yaw}
                  onChange={(e) => setDwellPoint((p) => ({ ...p, yaw: e.target.value }))}
                  sx={{ width: 100 }}
                />
              </Box>
              <Box sx={{ display: "flex", gap: 1, flexWrap: "wrap" }}>
                <TextField
                  size="small"
                  label="Initial hold (s)"
                  value={dwellPoint.initialHoldS}
                  onChange={(e) => setDwellPoint((p) => ({ ...p, initialHoldS: e.target.value }))}
                  sx={{ width: 130 }}
                />
                <TextField
                  size="small"
                  label="Cycles"
                  value={dwellPoint.cycles}
                  onChange={(e) => setDwellPoint((p) => ({ ...p, cycles: e.target.value }))}
                  sx={{ width: 100 }}
                />
              </Box>
            </MissionInputCard>
            <MissionInputCard title="Mission speed">
              <TextField
                size="small"
                label="Speed (m/s)"
                value={dwellPoint.speed}
                onChange={(e) => setDwellPoint((p) => ({ ...p, speed: e.target.value }))}
                sx={{ width: 115 }}
              />
            </MissionInputCard>
          </Box>
          <Box sx={{ display: "flex", gap: 1, flexWrap: "wrap", alignItems: "center" }}>
            <Button
              variant="contained"
              color={missionRunning ? "success" : "primary"}
              disabled={!!busy || !missionNameOk || !parsedDwell || missionStatusView === "checking"}
              onClick={() => void startDwell()}
            >
              {missionRunning ? "Running" : "Start"}
            </Button>
            <Button
              variant="outlined"
              color="error"
              disabled={!!busy}
              onClick={() => void stopDwell()}
            >
              Stop
            </Button>
            <Box sx={{ flex: 1 }} />
            <Box sx={{ display: "flex", alignItems: "center", gap: 0.75 }}>
              <Typography variant="body2" sx={{ opacity: 0.75 }}>
                Mission
              </Typography>
              <Chip
                size="small"
                label={
                  missionStatusView === "checking"
                    ? "CHECKING"
                    : missionStatusView === "unknown"
                      ? "UNKNOWN"
                      : missionRunning
                        ? "ACTIVE"
                        : "INACTIVE"
                }
                color={
                  missionStatusView === "checking" || missionStatusView === "unknown"
                    ? "warning"
                    : missionRunning
                      ? "success"
                      : "default"
                }
              />
            </Box>
          </Box>
          {!parsedDwell && (
            <Typography variant="caption" color="warning.main">
              Enter valid N, E, D, pitch, yaw, speed (0.02–0.60 m/s), initial hold (s ≥ 0), and cycles (integer ≥ 1).
            </Typography>
          )}
        </Box>
      )}

      {is3d && missionTab === 4 && (
        <Box sx={{ display: "flex", flexDirection: "column", gap: 1.5 }}>
          <MissionInfoBox>
            Circle manoeuvre at a constant depth: dives to the depth first, joins the circle (N, E centre and
            radius), then drives the chosen number of laps and station-keeps where it joined. Laps = 0 keeps
            circling until Stop. The Visualizer draws the circle as a dashed outline. Surge is limited so the
            yaw rate stays at or below 12°/s, so very small circles run slower than the set speed.
          </MissionInfoBox>
          <Box sx={{ display: "flex", gap: 1.5, flexWrap: "wrap", alignItems: "flex-start" }}>
            <MissionInputCard title="Circle">
              <Box sx={{ display: "flex", gap: 1, flexWrap: "wrap" }}>
                <TextField
                  size="small"
                  label="Centre N (m)"
                  value={circlePoint.x}
                  onChange={(e) => setCirclePoint((p) => ({ ...p, x: e.target.value }))}
                  sx={{ width: 120 }}
                />
                <TextField
                  size="small"
                  label="Centre E (m)"
                  value={circlePoint.y}
                  onChange={(e) => setCirclePoint((p) => ({ ...p, y: e.target.value }))}
                  sx={{ width: 120 }}
                />
                <TextField
                  size="small"
                  label="Radius (m)"
                  value={circlePoint.radius}
                  onChange={(e) => setCirclePoint((p) => ({ ...p, radius: e.target.value }))}
                  sx={{ width: 110 }}
                />
                <TextField
                  size="small"
                  label="Depth D (m)"
                  value={circlePoint.z}
                  onChange={(e) => setCirclePoint((p) => ({ ...p, z: e.target.value }))}
                  sx={{ width: 110 }}
                />
                <FormControl size="small" sx={{ minWidth: 150 }}>
                  <InputLabel id="circle-direction-label">Direction</InputLabel>
                  <Select
                    labelId="circle-direction-label"
                    label="Direction"
                    value={circlePoint.direction}
                    onChange={(e) => setCirclePoint((p) => ({ ...p, direction: e.target.value as "cw" | "ccw" }))}
                  >
                    <MenuItem value="cw">Clockwise</MenuItem>
                    <MenuItem value="ccw">Counter-clockwise</MenuItem>
                  </Select>
                </FormControl>
                <TextField
                  size="small"
                  label="Laps (0 = until stop)"
                  value={circlePoint.laps}
                  onChange={(e) => setCirclePoint((p) => ({ ...p, laps: e.target.value }))}
                  sx={{ width: 150 }}
                />
              </Box>
            </MissionInputCard>
            <MissionInputCard title="Mission speed">
              <TextField
                size="small"
                label="Speed (m/s)"
                value={circlePoint.speed}
                onChange={(e) => setCirclePoint((p) => ({ ...p, speed: e.target.value }))}
                sx={{ width: 110 }}
              />
            </MissionInputCard>
          </Box>
          <Box sx={{ display: "flex", gap: 1, flexWrap: "wrap", alignItems: "center" }}>
            <Button
              variant="contained"
              color={missionRunning ? "success" : "primary"}
              disabled={!!busy || !missionNameOk || !parsedCircle || missionStatusView === "checking"}
              onClick={() => void startCircle()}
            >
              {missionRunning ? "Running" : "Start"}
            </Button>
            <Button variant="outlined" color="error" disabled={!!busy} onClick={() => void stopCircle()}>
              Stop
            </Button>
            <Box sx={{ flex: 1 }} />
            <Box sx={{ display: "flex", alignItems: "center", gap: 0.75 }}>
              <Typography variant="body2" sx={{ opacity: 0.75 }}>
                Mission
              </Typography>
              <Chip
                size="small"
                label={
                  missionStatusView === "checking"
                    ? "CHECKING"
                    : missionStatusView === "unknown"
                      ? "UNKNOWN"
                      : missionRunning
                        ? "ACTIVE"
                        : "INACTIVE"
                }
                color={
                  missionStatusView === "checking" || missionStatusView === "unknown"
                    ? "warning"
                    : missionRunning
                      ? "success"
                      : "default"
                }
              />
            </Box>
          </Box>
          {!parsedCircle && (
            <Typography variant="caption" color="warning.main">
              Enter numbers for N, E and speed; radius ≥ 0.3 m, depth ≥ 0 m, laps ≥ 0 (0 = until stopped), speed
              0.02–0.60 m/s.
            </Typography>
          )}
        </Box>
      )}
    </Box>
  );
}
