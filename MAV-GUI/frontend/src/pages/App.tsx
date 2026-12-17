import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { createPortal } from "react-dom";
import {
  AppBar,
  Autocomplete,
  Box,
  Button,
  Divider,
  Paper,
  Tab,
  Tabs,
  TextField,
  Toolbar,
  Typography,
  Chip,
  Alert,
  Link,
  Checkbox,
  FormControlLabel,
  IconButton,
  List,
  ListItemButton,
  ListItemText,
  Dialog,
  DialogTitle,
  DialogContent,
  DialogActions,
  Collapse,
  CircularProgress,
  Tooltip,
} from "@mui/material";
import ArrowBackIcon from "@mui/icons-material/ArrowBack";
import CloseIcon from "@mui/icons-material/Close";
import DeleteIcon from "@mui/icons-material/Delete";
import EditIcon from "@mui/icons-material/Edit";
import ChevronLeftIcon from "@mui/icons-material/ChevronLeft";
import ChevronRightIcon from "@mui/icons-material/ChevronRight";
import ExpandLessIcon from "@mui/icons-material/ExpandLess";
import ExpandMoreIcon from "@mui/icons-material/ExpandMore";
import RefreshIcon from "@mui/icons-material/Refresh";
import ZoomInMapRoundedIcon from "@mui/icons-material/ZoomInMapRounded";
import ZoomOutMapRoundedIcon from "@mui/icons-material/ZoomOutMapRounded";
import WifiIcon from "@mui/icons-material/Wifi";
import LanIcon from "@mui/icons-material/Lan";
import FiberManualRecordIcon from "@mui/icons-material/FiberManualRecord";
import WarningAmberIcon from "@mui/icons-material/WarningAmber";
import PowerSettingsNewIcon from "@mui/icons-material/PowerSettingsNew";
import SbgMagCalibReport from "../components/SbgMagCalibReport";
import { Prism as SyntaxHighlighter } from "react-syntax-highlighter";
import { vscDarkPlus } from "react-syntax-highlighter/dist/esm/styles/prism";
// roslib has no bundled TS types in this setup
import ROSLIB from "roslib";
import {
  getRosGraphViaRosapi,
  getTopicTypeViaRosapi,
  getTopicsViaRosapi,
  normalizeRoslibMessageType,
  topicHasPublishersViaRosapi,
} from "../ros/rosbridgeTopic";
import { TerminalSplitPane } from "../components/TerminalSplitPane";
import { SensorPlotsSection, type SensorPlotsSectionHandle } from "../components/SensorPlotsSection";
import { Ping360ScanPanel } from "../components/Ping360ScanPanel";
import { PathVisualizationPanel } from "../components/PathVisualizationPanel";
import { NavigatePanel, topicSet } from "../components/NavigatePanel";
import { PerceptionPanel, PERCEPTION_INPUT_CHIPS } from "../components/PerceptionPanel";
import { SafetyPanel, SAFETY_INPUT_CHIPS } from "../components/SafetyPanel";
import { YoloDetectionOverlay } from "../components/YoloDetectionOverlay";
import { MissionsPanel } from "../components/MissionsPanel";
import { ThrusterTeleopPanel } from "../components/ThrusterTeleopPanel";
import { GroundStationSetupOverlay } from "../components/GroundStationSetupOverlay";
import { AppUpdateBanner } from "../components/AppUpdateBanner";
import { VehicleExitDialog, type ExitVehicle } from "../components/VehicleExitDialog";
import { Landing } from "./Landing";
import type { VesselKey, VesselProfile } from "../components/VesselConnectCard";
import {
  composeOverrideFilename,
  DEFAULT_NETWORK_MODE,
  networkModeLabel,
  NETWORK_MODE_LAN_IP,
  type NetworkMode,
  DEFAULT_JETSON_PASSWORD,
  DEMO_PASSWORD,
  DEMO_TARGET_ID,
} from "../networkMode";

type ConnectedVehicle = {
  id: string;
  vessel: VesselKey;
  targetId: string;
  profile: VesselProfile;
  label: string;
  connectedAtMs: number;
};

/** Sensors shown in the Sensors tab (id → label). */
const SENSOR_ROWS: { id: string; label: string }[] = [
  { id: "dvl", label: "DVL" },
  { id: "sbg", label: "SBG IMU" },
  { id: "ping2", label: "PING2" },
  { id: "ping360", label: "PING360" },
  { id: "frontcam", label: "FRONTCAM" },
  { id: "bottomcam", label: "BOTTOMCAM" },
  { id: "modem", label: "MODEM" },
  { id: "bar30_ps", label: "ARDUINO MEGA" },
  { id: "uno_light", label: "ARDUINO UNO" },
  { id: "sidescan", label: "SS450" },
  { id: "frontscan", label: "FS450" },
];

/** Sensors that expose launch-param fields under the On/Off row. */
const SENSOR_HAS_PARAMS = new Set([
  "ping360",
  "ping2",
  "frontcam",
  "bottomcam",
  "sidescan",
  "frontscan",
]);

const SENSOR_PARAM_FIELD_SX = {
  "& .MuiOutlinedInput-root": {
    bgcolor: "transparent",
    "& fieldset": { borderColor: "rgba(255, 213, 79, 0.85)" },
    "&:hover fieldset": { borderColor: "#ffc107" },
    "&.Mui-focused fieldset": { borderColor: "#ffc107" },
    "&.Mui-error fieldset": { borderColor: "#f44336" },
  },
  "& .MuiInputBase-input": { fontSize: 12, py: 0.75 },
  "& .MuiFormHelperText-root": { fontSize: 10, m: 0 },
} as const;

function parseParamNumber(
  raw: string,
  opts: { min: number; max: number; integer?: boolean }
): number | null {
  const t = raw.trim();
  if (!t) return null;
  if (opts.integer) {
    if (!/^-?\d+$/.test(t)) return null;
    const n = Number.parseInt(t, 10);
    if (!Number.isFinite(n) || n < opts.min || n > opts.max) return null;
    return n;
  }
  if (!/^-?\d+(\.\d+)?$/.test(t)) return null;
  const n = Number(t);
  if (!Number.isFinite(n) || n < opts.min || n > opts.max) return null;
  return n;
}

function isParamTypingIncomplete(raw: string, integer?: boolean): boolean {
  const t = raw.trim();
  if (t === "-" || t === "." || t === "-.") return true;
  if (!integer && /^-?\d+\.$/.test(t)) return true;
  return false;
}

function paramNumberOr(
  raw: string,
  def: number,
  opts: { min: number; max: number; integer?: boolean }
): number {
  return parseParamNumber(raw, opts) ?? def;
}

type CalibCamId = "frontcam" | "bottomcam";

function SensorParamField(props: {
  label: string;
  helperText: string;
  value: string;
  defaultValue: string;
  onChange: (v: string) => void;
  disabled?: boolean;
  min: number;
  max: number;
  integer?: boolean;
}) {
  const {
    label,
    helperText,
    value,
    defaultValue,
    onChange,
    disabled,
    min,
    max,
    integer = true,
  } = props;
  const [focused, setFocused] = useState(false);
  const typing = isParamTypingIncomplete(value, integer);
  const parsed = parseParamNumber(value, { min, max, integer });
  const bad = value.trim() === "" || (!typing && parsed === null);
  // Only show red while editing; blur snaps empty/invalid back to default.
  const invalid = focused && bad;
  return (
    <TextField
      size="small"
      type="text"
      inputMode={integer ? "numeric" : "decimal"}
      label={label}
      helperText={invalid ? "invalid" : helperText}
      FormHelperTextProps={{
        sx: {
          fontSize: 10,
          m: 0,
          textAlign: "right",
          color: invalid ? "#f44336" : undefined,
        },
      }}
      value={value}
      disabled={disabled}
      error={invalid}
      onChange={(e) => onChange(e.target.value)}
      onFocus={() => setFocused(true)}
      onBlur={() => {
        setFocused(false);
        if (parseParamNumber(value, { min, max, integer }) === null) {
          onChange(defaultValue);
        }
      }}
      sx={SENSOR_PARAM_FIELD_SX}
    />
  );
}

/**
 * Udev symlink basenames required before On/Off is enabled.
 * `null` = no USB symlink gate. SS450 / FS450 / DVL are gated by ethernet instead.
 */
const SENSOR_UDEV_NAMES: Record<string, string[] | null> = {
  dvl: null,
  sbg: ["sbg"],
  ping2: ["ping2"],
  ping360: ["ping360"],
  frontcam: ["frontcam"],
  bottomcam: ["bottomcam"],
  modem: ["modem"],
  bar30_ps: ["arduino", "arduino_mega", "arduino_uno", "portenta"],
  uno_light: ["arduino_uno"],
  sidescan: null,
  frontscan: null,
};

function sensorSymlinkEligible(
  sensorId: string,
  mappings: { symlink: string; status: string }[]
): boolean {
  const names = SENSOR_UDEV_NAMES[sensorId];
  if (names === null) return true;
  if (!names || names.length === 0) return true;
  const active = new Set(
    mappings
      .filter((m) => m.status === "active")
      .map((m) => m.symlink.replace(/^\/dev\//, ""))
  );
  return names.some((n) => active.has(n));
}

/** SS450 needs both sonars ACTIVE; FS450 / DVL need their IP ACTIVE. */
function sensorEthernetEligible(
  sensorId: string,
  ethernet: { id: string; status: string }[]
): boolean {
  if (sensorId === "sidescan") {
    return ethernet.some((d) => d.id === "ss450" && d.status === "active");
  }
  if (sensorId === "frontscan") {
    return ethernet.some((d) => d.id === "fs450" && d.status === "active");
  }
  if (sensorId === "dvl") {
    return ethernet.some((d) => d.id === "dvl" && d.status === "active");
  }
  return true;
}

function sensorEligible(
  sensorId: string,
  mappings: { symlink: string; status: string }[],
  ethernet: { id: string; status: string }[]
): boolean {
  return sensorSymlinkEligible(sensorId, mappings) && sensorEthernetEligible(sensorId, ethernet);
}

const SIDE_PANEL_TAB_BAR_SX = {
  minHeight: 40,
  flexShrink: 0,
  bgcolor: "rgba(21, 101, 192, 0.32)",
  borderBottom: "1px solid",
  borderColor: "rgba(100, 181, 246, 0.22)",
  "& .MuiTab-root": {
    minHeight: 40,
    textTransform: "none",
    fontWeight: 600,
    letterSpacing: 0.4,
    opacity: 0.82,
  },
  "& .MuiTab-root.Mui-selected": {
    opacity: 1,
  },
} as const;

type TopicsResponse =
  | { code: number; topics: string[]; stderr?: string }
  | { code: number; stdout: string; stderr: string };

type DockerContainerInfo = { name: string; image: string; status: string; id: string };

/** Known compose services — two clear roles for the landing-page container list. */
const CONTAINER_CLASS: Record<
  string,
  { group: "runtime" | "bridges"; blurb: string }
> = {
  auv: {
    group: "runtime",
    blurb: "Main vehicle ROS — sensors, nav, control, bags",
  },
  auv_vehicle_agent: {
    group: "bridges",
    blurb: "Fast GUI helper — sensors On/Off, USB / udev (port 9123)",
  },
  auv_rosbridge: {
    group: "bridges",
    blurb: "Live ROS for GUI — echo, plot, teleop, topic/node lists (9090)",
  },
  auv_web_video_server: {
    group: "bridges",
    blurb: "Camera MJPEG streams for the GUI (8080)",
  },
  auv_foxglove_bridge: {
    group: "bridges",
    blurb: "Foxglove Studio bridge (8765)",
  },
  auv_sim_bridge: {
    group: "bridges",
    blurb: "Simulator topics — thruster_cmd → /timi_01/actuator_cmd",
  },
  sonarview: {
    group: "bridges",
    blurb: "Sonar visualization UI sidecar",
  },
};

function classifyDockerContainers(containers: DockerContainerInfo[]) {
  const runtime: { c: DockerContainerInfo; blurb: string }[] = [];
  const bridges: { c: DockerContainerInfo; blurb: string }[] = [];
  const other: { c: DockerContainerInfo; blurb: string }[] = [];
  for (const c of containers) {
    const meta = CONTAINER_CLASS[c.name];
    if (meta?.group === "runtime") runtime.push({ c, blurb: meta.blurb });
    else if (meta?.group === "bridges") bridges.push({ c, blurb: meta.blurb });
    else other.push({ c, blurb: "Other running container on this host" });
  }
  return { runtime, bridges, other };
}

type NodesResponse =
  | { code: number; nodes: string[]; stderr?: string }
  | { code: number; stdout: string; stderr: string };

type RosGraphResponse =
  | { code: number; topics: string[]; nodes: string[]; stderr?: string }
  | { code: number; stdout: string; stderr: string };

type UsbDevicesResponse =
  | { code: number; devices: string[]; stderr?: string }
  | { code: number; stdout: string; stderr: string };

function useBackendBaseWsUrl(): string {
  const proto = window.location.protocol === "https:" ? "wss" : "ws";
  // Firefox can fail ws://localhost while HTTP works; use IPv4 loopback for WS only.
  const host =
    window.location.hostname === "localhost" ? "127.0.0.1" : window.location.hostname;
  const port = window.location.port ? `:${window.location.port}` : "";
  return `${proto}://${host}${port}`;
}

function useBackendBaseHttpUrl(): string {
  return window.location.origin;
}

export default function App() {
  type StatusView = "checking" | "unknown" | "active" | "inactive";
  const [page, setPage] = useState<"landing" | "gui">("landing");
  // In the GUI page: 0 = dashboard, 1 = missions, 2 = terminals
  const [topTab, setTopTab] = useState(0);
  // Mission sub-tab per mode; kept here so it survives leaving the dashboard.
  const [missionTab2d, setMissionTab2d] = useState(0);
  const [missionTab3d, setMissionTab3d] = useState(0);
  const [leftTab, setLeftTab] = useState(0);
  const [rightTab, setRightTab] = useState(0);
  useEffect(() => {
    // Visualize moved to top MISSIONS tab; middle tabs end at 3D-M (index 7).
    if (rightTab > 7) setRightTab(7);
  }, [rightTab]);
  /** Sub-tab inside Sensor Config: 0=DVL, 1=SBG, 2=Modem, 3=UGPS */
  const [sensorConfigTab, setSensorConfigTab] = useState(0);
  const [termsMounted, setTermsMounted] = useState(false);

  const [busy, setBusy] = useState<string | null>(null);
  /** Per-sensor row busy — multiple cams can be starting/stopping at once. */
  const [sensorRowBusyMap, setSensorRowBusyMap] = useState<Record<string, boolean>>({});
  /** Expected running state while that row is busy (On→true, Off→false). */
  const sensorBusyExpectRef = useRef<Record<string, boolean>>({});
  /** Bumps per sensor id so stale start/stop background work cannot force-restart after Off. */
  const sensorActionGenRef = useRef<Record<string, number>>({});
  const [sensorsBulkBusy, setSensorsBulkBusy] = useState(false);
  const [rosGraphLoading, setRosGraphLoading] = useState(false);
  const [connected, setConnected] = useState(false);
  const [connectedLabel, setConnectedLabel] = useState<string>("not connected");
  /** Packaged / desktop app version for the landing header (e.g. v1.0.2). */
  const [appVersion, setAppVersion] = useState<string | null>(null);
  const [openDashboards, setOpenDashboards] = useState<string[]>([]);
  const [activeDashboardTargetId, setActiveDashboardTargetId] = useState<string | null>(null);
  const [status, setStatus] = useState<{
    ok: boolean;
    sshTcpMs: number | null;
    rosbridgeTcpMs: number | null;
    webVideoTcpMs: number | null;
    foxgloveTcpMs: number | null;
    sonarlinkTcpMs: number | null;
  } | null>(null);
  const [navRunning, setNavRunning] = useState(false);
  const [control2dRunning, setControl2dRunning] = useState(false);
  const [control3dRunning, setControl3dRunning] = useState(false);
  const [navStatusView, setNavStatusView] = useState<StatusView>("checking");
  const [control2dStatusView, setControl2dStatusView] = useState<StatusView>("checking");
  const [control3dStatusView, setControl3dStatusView] = useState<StatusView>("checking");
  const [sensorRunning, setSensorRunning] = useState<Record<string, boolean>>({});
  const sensorRunningLiveRef = useRef<Record<string, boolean>>({});
  /** Ping360 launch params (applied on On / Activate All). */
  const [ping360AngleSector, setPing360AngleSector] = useState("360");
  /** Head angle (deg, 0 = cable side) a partial sector is centred on; 180 = vehicle front (cable aft). */
  const [ping360AngleCenter, setPing360AngleCenter] = useState("180");
  const [ping360AngleStep, setPing360AngleStep] = useState("1");
  const [ping360RangeMax, setPing360RangeMax] = useState("2");
  const [ping360Gain, setPing360Gain] = useState("1");
  /** Ping2 launch params. */
  const [ping2Speed, setPing2Speed] = useState("1450000");
  const [ping2GainNum, setPing2GainNum] = useState("1");
  const [ping2ScanStart, setPing2ScanStart] = useState("100");
  const [ping2ScanLength, setPing2ScanLength] = useState("3000");
  /** Shared front/bottom camera launch params. */
  const [camImageWidth, setCamImageWidth] = useState("640");
  const [camImageHeight, setCamImageHeight] = useState("480");
  const [camFramerate, setCamFramerate] = useState("20");
  /**
   * Camera intrinsics: saved on the vehicle per camera AND image size
   * (calibration/<camera>/<W>x<H>.yaml). The image_width/image_height above pick which one is shown.
   */
  const CAM_CALIB_DEFAULTS: Record<string, string> = { fx: "560.0", fy: "560.0", cx: "320.0", cy: "240.0" };
  const [camCalib, setCamCalib] = useState<Record<CalibCamId, Record<string, string>>>({
    frontcam: CAM_CALIB_DEFAULTS,
    bottomcam: CAM_CALIB_DEFAULTS,
  });
  const [camCalibNote, setCamCalibNote] = useState<Record<CalibCamId, { found: boolean; text: string }>>({
    frontcam: { found: true, text: "" },
    bottomcam: { found: true, text: "" },
  });
  const [camCalibBusy, setCamCalibBusy] = useState(false);
  const camCalibSeq = useRef<Record<string, number>>({});
  /** SS450 / FS450 sonar tune params (shared schema). */
  const [ssSpeedOfSoundMm, setSsSpeedOfSoundMm] = useState("1482000");
  const [ssStartMm, setSsStartMm] = useState("0");
  const [ssLengthMm, setSsLengthMm] = useState("5000");
  const [ssMsecPerPing, setSsMsecPerPing] = useState("0");
  const [ssPulseLenPercent, setSsPulseLenPercent] = useState("0.002");
  const [ssFilterDurationPercent, setSsFilterDurationPercent] = useState("0.0015");
  const [ssGainIndex, setSsGainIndex] = useState("-1");
  const [ssNumResults, setSsNumResults] = useState("600");
  /** Collapsed by default; keyed by sensor id for future per-sensor params. */
  const [sensorParamsOpen, setSensorParamsOpen] = useState<Record<string, boolean>>(() =>
    Object.fromEntries([...SENSOR_HAS_PARAMS].map((id) => [id, false]))
  );

  const [activeVessel, setActiveVessel] = useState<VesselKey>("AUV");
  const [connectedVehicles, setConnectedVehicles] = useState<ConnectedVehicle[]>([]);
  const connectedVehiclesRef = useRef<ConnectedVehicle[]>([]);
  const [exitDialogOpen, setExitDialogOpen] = useState(false);
  const [exitChecking, setExitChecking] = useState(false);
  const [exitVehicles, setExitVehicles] = useState<ExitVehicle[]>([]);
  const exitBusyRef = useRef(false);
  const [powerOffTargetId, setPowerOffTargetId] = useState<string | null>(null);
  const [powerOffLabel, setPowerOffLabel] = useState<string>("");
  const [powerOffBusyId, setPowerOffBusyId] = useState<string | null>(null);
  const [powerOffErrorByTarget, setPowerOffErrorByTarget] = useState<Record<string, string>>({});
  const dropFailCountRef = useRef<Record<string, number>>({});
  const [vehicleNet, setVehicleNet] = useState<
    Record<string, { ok: boolean; sshTcpMs: number | null; rosbridgeTcpMs: number | null; updatedAtMs: number }>
  >({});
  const [auvConnectErr, setAuvConnectErr] = useState<string | null>(null);
  const [asvConnectErr, setAsvConnectErr] = useState<string | null>(null);
  const [auvProfile, setAuvProfile] = useState<VesselProfile>({
    user: "timi",
    host: NETWORK_MODE_LAN_IP,
    port: "22",
    password: DEFAULT_JETSON_PASSWORD,
    auvDir: "/home/timi/AUV",
    networkMode: "lan",
  });
  const [asvProfile, setAsvProfile] = useState<VesselProfile>({
    user: "sookshma",
    host: "",
    port: "22",
    password: "",
    auvDir: "/home/sookshma/ASV",
  });

  const activeProfile = activeVessel === "AUV" ? auvProfile : asvProfile;

  const activeNetworkMode: NetworkMode = useMemo(() => {
    if (activeDashboardTargetId) {
      const v = connectedVehicles.find((x) => x.targetId === activeDashboardTargetId);
      if (v?.profile.networkMode) return v.profile.networkMode;
    }
    return activeProfile.networkMode ?? DEFAULT_NETWORK_MODE;
  }, [activeDashboardTargetId, connectedVehicles, activeProfile.networkMode]);

  const jetsonHost = activeProfile.host;

  const [dockerRunning, setDockerRunning] = useState<boolean | null>(null);
  const [detectedContainer, setDetectedContainer] = useState<string | null>(null);
  const [allContainers, setAllContainers] = useState<{ name: string; image: string; status: string; id: string }[]>([]);
  const [dockerOp, setDockerOp] = useState<Record<string, "starting" | "stopping" | "refreshing" | null>>({});
  const [dockerRunningByTarget, setDockerRunningByTarget] = useState<Record<string, boolean | null>>({});
  /** Full core stack (auv + rosbridge + web_video + vehicle_agent). Foxglove/SonarLink optional. */
  const [dockerCompleteByTarget, setDockerCompleteByTarget] = useState<Record<string, boolean>>({});
  const [dockerErrorByTarget, setDockerErrorByTarget] = useState<Record<string, string>>({});
  /** Optional sidecars when starting compose — off by default. */
  const [startWithFoxglove, setStartWithFoxglove] = useState(false);
  const [startWithSonarview, setStartWithSonarview] = useState(false);
  const [startWithSimBridge, setStartWithSimBridge] = useState(false);
  /** Landing-page vehicle cards: collapse docker/details, keep yellow header visible. */
  const [vehicleCardCollapsed, setVehicleCardCollapsed] = useState<Record<string, boolean>>({});

  const [topics, setTopics] = useState<string[]>([]);
  const [nodes, setNodes] = useState<string[]>([]);
  const [usbDevices, setUsbDevices] = useState<string[]>([]);
  const [ethernetDevices, setEthernetDevices] = useState<
    { id: string; label: string; status: string; endpoints: { name: string; host: string; status: string }[] }[]
  >([]);
  const [udevMap, setUdevMap] = useState<{ symlink: string; realDevice: string | null; status: string }[]>([]);
  // Per-vehicle caches so switching tabs shows that vehicle's data only.
  const topicsByTargetIdRef = useRef<Record<string, string[]>>({});
  const nodesByTargetIdRef = useRef<Record<string, string[]>>({});
  const usbByTargetIdRef = useRef<Record<string, string[]>>({});
  const ethernetByTargetIdRef = useRef<
    Record<
      string,
      { id: string; label: string; status: string; endpoints: { name: string; host: string; status: string }[] }[]
    >
  >({});
  const udevMapByTargetIdRef = useRef<Record<string, { symlink: string; realDevice: string | null; status: string }[]>>({});
  const sensorRunningByTargetIdRef = useRef<Record<string, Record<string, boolean>>>({});
  const [mrosText, setMrosText] = useState<string>("");
  const mrosWsRef = useRef<WebSocket | null>(null);
  const [topicFilter, setTopicFilter] = useState("");
  const [echoTopic, setEchoTopic] = useState<string>("");

  // rosbridge is assumed to be a persistent service (no GUI-controlled start/stop).

  const FRONT_CAM_TOPIC = "/front/image_raw";
  const BOTTOM_CAM_TOPIC = "/bottom/image_raw";
  const [frontCamUrl, setFrontCamUrl] = useState<string>("");
  const [bottomCamUrl, setBottomCamUrl] = useState<string>("");
  const [frontCamErr, setFrontCamErr] = useState<string>("");
  const [bottomCamErr, setBottomCamErr] = useState<string>("");
  /** Verified ROS publisher presence — false blanks the last MJPEG frame. */
  const [frontCamPublishing, setFrontCamPublishing] = useState(false);
  const [bottomCamPublishing, setBottomCamPublishing] = useState(false);
  /** True after the <img> gets a first MJPEG frame (onLoad). */
  const [frontCamHasFrame, setFrontCamHasFrame] = useState(false);
  const [bottomCamHasFrame, setBottomCamHasFrame] = useState(false);
  /** User intent: show feed after On until Off (or verified crash). Dot stays status-based. */
  const [frontCamWantFeed, setFrontCamWantFeed] = useState(false);
  const [bottomCamWantFeed, setBottomCamWantFeed] = useState(false);
  /** After On/Off, wait 2s before attaching MJPEG so web_video/camera can settle. */
  const [frontCamLoadingFeed, setFrontCamLoadingFeed] = useState(false);
  const [bottomCamLoadingFeed, setBottomCamLoadingFeed] = useState(false);
  const [frontCamFeedReady, setFrontCamFeedReady] = useState(false);
  const [bottomCamFeedReady, setBottomCamFeedReady] = useState(false);
  const [frontCamAttachKey, setFrontCamAttachKey] = useState(0);
  const [bottomCamAttachKey, setBottomCamAttachKey] = useState(0);
  const frontCamLoadTimerRef = useRef<number | null>(null);
  const bottomCamLoadTimerRef = useRef<number | null>(null);
  const frontCamWasRunningRef = useRef(false);
  const bottomCamWasRunningRef = useRef(false);
  /** Bumps to force <img> reload after Stop / vehicle switch. */
  const [camStreamEpoch, setCamStreamEpoch] = useState(0);

  const [modemText, setModemText] = useState<string>("");
  const [modemTopics, setModemTopics] = useState<string[]>([]);
  const [modemTab, setModemTab] = useState(0);
  const [modemLogs, setModemLogs] = useState<Record<string, string>>({});
  const [gsModemRunning, setGsModemRunning] = useState(false);
  const [gsModemDeviceReady, setGsModemDeviceReady] = useState(false);
  const [gsModemPort, setGsModemPort] = useState<string | null>(null);
  const [gsModemBusy, setGsModemBusy] = useState(false);
  const [dvlCalibrated, setDvlCalibrated] = useState(false);
  const [dvlResetDone, setDvlResetDone] = useState(false);
  const [dvlCalibrating, setDvlCalibrating] = useState(false);
  const [dvlResetting, setDvlResetting] = useState(false);
  const [dvlSpeedOfSound, setDvlSpeedOfSound] = useState("1500");
  const [dvlAcousticEnabled, setDvlAcousticEnabled] = useState(true);
  const [dvlDarkModeEnabled, setDvlDarkModeEnabled] = useState(false);
  const [dvlMountingRotationOffset, setDvlMountingRotationOffset] = useState("0");
  const [dvlRangeMode, setDvlRangeMode] = useState("auto");
  const [dvlConfigApplying, setDvlConfigApplying] = useState(false);
  const [dvlConfigDone, setDvlConfigDone] = useState(false);
  const [sbgBusy, setSbgBusy] = useState<null | "prepare" | "start" | "finish" | "save">(null);
  const [sbgMagReady, setSbgMagReady] = useState(false);
  const [sbgMagMapping, setSbgMagMapping] = useState(false);
  const [sbgMagComputed, setSbgMagComputed] = useState(false);
  const [sbgMagSaved, setSbgMagSaved] = useState(false);
  const [sbgMagReport, setSbgMagReport] = useState("");
  const [sbgMagPrepareWarn, setSbgMagPrepareWarn] = useState(false);
  const modemSubRef = useRef<Record<string, any>>({});

  const [rosbagChecked, setRosbagChecked] = useState<Record<string, boolean>>({});
  const [rosbagRecording, setRosbagRecording] = useState(false);
  const [rosbagSelecting, setRosbagSelecting] = useState(false);
  const [rosbagChecking, setRosbagChecking] = useState(false);
  const [rosbagRuns, setRosbagRuns] = useState<string[]>([]);
  /** Per-run description stored as mav_gui_note.txt on the vehicle (see /api/rosbag/runs/:name/label). */
  const [rosbagNotes, setRosbagNotes] = useState<Record<string, string>>({});
  const [rosbagRunsLoading, setRosbagRunsLoading] = useState(false);
  const [rosbagEditRun, setRosbagEditRun] = useState<string | null>(null);
  const [rosbagEditDraft, setRosbagEditDraft] = useState("");
  const [rosbagNoteSaving, setRosbagNoteSaving] = useState(false);
  /** Set while POST /api/rosbag/runs/:name/play is in flight. */
  const [rosbagPlayRun, setRosbagPlayRun] = useState<string | null>(null);
  /** Which run folder is currently played (`GET /api/nav/status` → bagRun). */
  const [bagPlaybackRun, setBagPlaybackRun] = useState<string | null>(null);
  const [rosbagStopBusy, setRosbagStopBusy] = useState(false);
  const [selectedRun, setSelectedRun] = useState<string | null>(null);
  const [selectedRunMetadata, setSelectedRunMetadata] = useState<string>("");
  const [metadataLoading, setMetadataLoading] = useState(false);

  const [echoText, setEchoText] = useState<string>("");
  const [logText, setLogText] = useState<string>("");
  const [bottomTab, setBottomTab] = useState(0);
  const [logFrac, setLogFrac] = useState(0.18);
  const [logCollapsed, setLogCollapsed] = useState(true);
  /** Collapse Front/Bottom camera column to a thin strip on the right. */
  const [camerasCollapsed, setCamerasCollapsed] = useState(false);
  /** Collapse the left-panel Remote Control block (keeps teleop host mounted). */
  const [teleopCollapsed, setTeleopCollapsed] = useState(true);
  /** Bottom share of the left column for Remote Control when expanded. */
  const [teleopFrac, setTeleopFrac] = useState(0.52);
  /** Dashboard columns: left | middle | right — defaults 25% / ~47% / 28%. */
  const [leftColFrac, setLeftColFrac] = useState(0.25);
  const [rightColFrac, setRightColFrac] = useState(0.28);
  /** Expand Front/Bottom cam or Ping360 PPI across middle+right (~75%). */
  const [maximizedCam, setMaximizedCam] = useState<"Front" | "Bottom" | "Ping360" | null>(null);
  /** Persist Plot sub-tab across Ping360 maximize remount. */
  const [sensorPlotTabId, setSensorPlotTabId] = useState("sbg");
  const rightSplitRef = useRef<HTMLDivElement | null>(null);
  const mainSplitRef = useRef<HTMLDivElement | null>(null);
  const leftSplitRef = useRef<HTMLDivElement | null>(null);
  const draggingLogRef = useRef(false);
  const draggingTeleopRef = useRef(false);
  /** 1 = resize left|middle, 2 = resize middle|right */
  const draggingColRef = useRef<0 | 1 | 2>(0);

  const wsBase = useBackendBaseWsUrl();
  const httpBase = useBackendBaseHttpUrl();

  useEffect(() => {
    connectedVehiclesRef.current = connectedVehicles;
  }, [connectedVehicles]);

  const activeDashboard = useMemo(() => {
    if (!activeDashboardTargetId) return null;
    const v = connectedVehicles.find((x) => x.targetId === activeDashboardTargetId);
    if (!v) return null;
    return { targetId: v.targetId, label: v.label, host: v.profile.host };
  }, [activeDashboardTargetId, connectedVehicles]);

  const currentTargetId = activeDashboardTargetId;

  // Open SSH / docker-exec terminal sessions once the active AUV has containers up —
  // don't wait for the user to open the Terminals tab (exec + clear run in the background).
  useEffect(() => {
    if (termsMounted) return;
    const tid = currentTargetId;
    if (tid && (dockerRunningByTarget[tid] === true || dockerRunning === true)) {
      setTermsMounted(true);
      return;
    }
    // Fallback: user opened Terminals while connected (jetson SSH still useful without docker).
    if (page === "gui" && topTab === 2 && connected) {
      setTermsMounted(true);
    }
  }, [
    termsMounted,
    currentTargetId,
    dockerRunningByTarget,
    dockerRunning,
    page,
    topTab,
    connected,
  ]);

  useEffect(() => {
    sensorRunningLiveRef.current = sensorRunning;
  }, [sensorRunning]);

  // Leaving mag mode via Sensors SBG On clears the SBG tab mag-session UI.
  useEffect(() => {
    if (!sensorRunning.sbg) return;
    setSbgMagReady(false);
    setSbgMagMapping(false);
    setSbgMagComputed(false);
    setSbgMagSaved(false);
  }, [sensorRunning.sbg]);

  // Clear prepare-blocked banner once Sensors SBG is Off again.
  useEffect(() => {
    if (!sensorRunning.sbg) setSbgMagPrepareWarn(false);
  }, [sensorRunning.sbg]);

  // Unlock On/Off as soon as the status light matches the pending action (or if busy is stuck).
  useEffect(() => {
    setSensorRowBusyMap((prev) => {
      const busyIds = Object.keys(prev).filter((id) => prev[id]);
      if (busyIds.length === 0) return prev;
      let changed = false;
      const next = { ...prev };
      for (const id of busyIds) {
        const expect = sensorBusyExpectRef.current[id];
        if (typeof expect === "boolean") {
          if (!!sensorRunning[id] !== expect) continue;
          delete sensorBusyExpectRef.current[id];
          delete next[id];
          changed = true;
        } else if (id in sensorRunning) {
          // Busy bit left behind with no expect (e.g. superseded action) — unlock.
          delete next[id];
          changed = true;
        }
      }
      return changed ? next : prev;
    });
  }, [sensorRunning, sensorRowBusyMap]);

  useEffect(() => {
    setMaximizedCam(null);
  }, [activeDashboardTargetId]);

  useEffect(() => {
    // Action confirmation is per active vehicle dashboard.
    setDvlCalibrated(false);
    setDvlResetDone(false);
  }, [currentTargetId]);

  const apiFetch = useMemo(() => {
    return (path: string, init?: RequestInit, targetIdOverride?: string | null) => {
      const tid = targetIdOverride ?? currentTargetId;
      const headers = new Headers(init?.headers ?? undefined);
      if (tid) headers.set("x-target-id", tid);
      return fetch(`${httpBase}${path}`, { ...init, headers });
    };
  }, [currentTargetId, httpBase]);

  const allowDesktopClose = useCallback(() => {
    window.mavGuiDesktop?.allowClose();
  }, []);

  const handleDesktopCloseRequest = useCallback(async () => {
    window.mavGuiDesktop?.holdClose();
    if (exitBusyRef.current) return;
    exitBusyRef.current = true;
    setExitChecking(true);
    setExitDialogOpen(true);
    try {
      const r = await fetch(`${httpBase}/api/vehicles/close-check`);
      const j = (await r.json().catch(() => null)) as
        | null
        | { poweredOn?: boolean; vehicles?: ExitVehicle[] };
      const vehicles = Array.isArray(j?.vehicles) ? j!.vehicles!.filter((v) => v && v.targetId) : [];
      if (!j?.poweredOn || vehicles.length === 0) {
        setExitDialogOpen(false);
        allowDesktopClose();
        return;
      }
      setExitVehicles(vehicles);
    } catch {
      // If the check itself fails, still ask when the GUI thinks a vehicle is connected.
      const fallback = connectedVehiclesRef.current
        .filter((v) => v.targetId !== DEMO_TARGET_ID)
        .map((v) => ({ targetId: v.targetId, label: v.label, host: v.profile.host }));
      if (fallback.length === 0) {
        setExitDialogOpen(false);
        allowDesktopClose();
        return;
      }
      setExitVehicles(fallback);
    } finally {
      setExitChecking(false);
      exitBusyRef.current = false;
    }
  }, [allowDesktopClose, httpBase]);

  useEffect(() => {
    const desktop = window.mavGuiDesktop;
    const onBrowserProbe = () => {
      void handleDesktopCloseRequest();
    };
    window.addEventListener("mav-gui-close-request", onBrowserProbe);
    const unsub = desktop
      ? desktop.onCloseRequested(() => {
          void handleDesktopCloseRequest();
        })
      : undefined;
    return () => {
      window.removeEventListener("mav-gui-close-request", onBrowserProbe);
      unsub?.();
    };
  }, [handleDesktopCloseRequest]);

  const exitGuiAnyway = useCallback(() => {
    setExitDialogOpen(false);
    allowDesktopClose();
  }, [allowDesktopClose]);

  const cancelExitDialog = useCallback(() => {
    setExitDialogOpen(false);
    setExitChecking(false);
    setPage("landing");
  }, []);

  const powerOffVehicle = useCallback(
    async (targetId: string) => {
      if (!targetId || targetId === DEMO_TARGET_ID || powerOffBusyId) return;
      setPowerOffBusyId(targetId);
      setPowerOffErrorByTarget((prev) => ({ ...prev, [targetId]: "" }));
      setPowerOffTargetId(null);
      setPowerOffLabel("");
      try {
        const r = await fetch(`${httpBase}/api/vehicles/shutdown`, {
          method: "POST",
          headers: { "content-type": "application/json", "x-target-id": targetId },
          body: JSON.stringify({ targetIds: [targetId] }),
        });
        const j = (await r.json().catch(() => null)) as null | { ok?: boolean; stderr?: string };
        if (!r.ok || !j?.ok) {
          const err = j?.stderr || "Vehicle power-off failed.";
          setPowerOffErrorByTarget((prev) => ({ ...prev, [targetId]: err }));
          appendLog(`[power] shutdown failed (${targetId})\n${err}\n\n`);
          return;
        }
        appendLog(`[power] stopped containers and sent sudo shutdown now (${targetId})\n\n`);
        setDockerRunningByTarget((prev) => ({ ...prev, [targetId]: false }));
        setDockerCompleteByTarget((prev) => ({ ...prev, [targetId]: false }));
        removeConnectedVehicle(targetId);
      } catch (e) {
        const err = String(e);
        setPowerOffErrorByTarget((prev) => ({ ...prev, [targetId]: err }));
        appendLog(`[power] shutdown error: ${err}\n\n`);
      } finally {
        setPowerOffBusyId(null);
      }
    },
    [httpBase, powerOffBusyId]
  );

  const vehicleExitDialog = (
    <VehicleExitDialog
      open={exitDialogOpen}
      vehicles={exitVehicles}
      checking={exitChecking}
      onExitGui={exitGuiAnyway}
      onCancel={cancelExitDialog}
    />
  );

  const vehiclePowerOffDialog = (
    <Dialog
      open={powerOffTargetId != null}
      onClose={() => {
        if (!powerOffBusyId) {
          setPowerOffTargetId(null);
          setPowerOffLabel("");
        }
      }}
      fullWidth
      maxWidth="xs"
    >
      <DialogTitle sx={{ fontWeight: 800 }}>Power off vehicle?</DialogTitle>
      <DialogContent>
        <Typography variant="body2" sx={{ mb: 1 }}>
          This stops the container, then runs <b>sudo shutdown now</b> on the vehicle.
        </Typography>
        <Typography variant="body2" sx={{ fontFamily: "monospace" }}>
          {powerOffLabel || powerOffTargetId}
        </Typography>
      </DialogContent>
      <DialogActions sx={{ px: 3, pb: 2 }}>
        <Button
          onClick={() => {
            setPowerOffTargetId(null);
            setPowerOffLabel("");
          }}
          disabled={!!powerOffBusyId}
        >
          Cancel
        </Button>
        <Button
          variant="contained"
          color="error"
          startIcon={<PowerSettingsNewIcon />}
          disabled={!powerOffTargetId || !!powerOffBusyId}
          onClick={() => {
            if (powerOffTargetId) void powerOffVehicle(powerOffTargetId);
          }}
        >
          Power off
        </Button>
      </DialogActions>
    </Dialog>
  );

  useEffect(() => {
    let cancelled = false;
    void (async () => {
      try {
        const r = await apiFetch("/api/app/update");
        const j = (await r.json().catch(() => null)) as { currentVersion?: string | null } | null;
        if (cancelled || !r.ok || !j?.currentVersion) return;
        setAppVersion(String(j.currentVersion).replace(/^v/i, ""));
      } catch {
        // ignore — header version is optional
      }
    })();
    return () => {
      cancelled = true;
    };
  }, [apiFetch]);

  function camImageSize(): { w: number; h: number } | null {
    const w = parseParamNumber(camImageWidth, { min: 160, max: 1920, integer: true });
    const h = parseParamNumber(camImageHeight, { min: 120, max: 1080, integer: true });
    return w === null || h === null ? null : { w, h };
  }

  async function loadCamCalib(cam: CalibCamId, w: number, h: number, silent: boolean) {
    const seq = (camCalibSeq.current[cam] = (camCalibSeq.current[cam] ?? 0) + 1);
    try {
      const r = await apiFetch(`/api/sensors/${cam}/calibration/${w}x${h}`);
      const j = (await r.json().catch(() => null)) as Record<string, unknown> | null;
      if (seq !== camCalibSeq.current[cam]) return; // a newer image size was requested meanwhile
      if (!r.ok || !j) {
        if (!silent) appendLog(`[${cam}] calibration load failed: ${r.status}\n\n`);
        return;
      }
      const hasValues = ["fx", "fy", "cx", "cy"].every((k) => typeof j[k] === "number");
      if (hasValues) {
        setCamCalib((prev) => {
          const next = { ...prev[cam] };
          for (const k of Object.keys(CAM_CALIB_DEFAULTS)) next[k] = String(j[k]);
          return { ...prev, [cam]: next };
        });
      }
      const found = j.found === true;
      setCamCalibNote((prev) => ({
        ...prev,
        [cam]: {
          found,
          text: found
            ? `saved intrinsics for ${w}x${h}`
            : typeof j.scaledFrom === "string"
              ? `none saved for ${w}x${h}: values below are scaled from ${j.scaledFrom} (an estimate). SAVE to keep them.`
              : `none saved for ${w}x${h}. Enter the values and SAVE.`,
        },
      }));
    } catch (e) {
      if (!silent) appendLog(`[${cam}] calibration load error: ${String(e)}\n\n`);
    }
  }

  async function saveCamCalib(cam: CalibCamId) {
    const size = camImageSize();
    if (!size) {
      appendLog(`[${cam}] calibration not saved: image_width / image_height are not valid\n\n`);
      return;
    }
    const body: Record<string, number> = {};
    for (const k of Object.keys(CAM_CALIB_DEFAULTS)) {
      if (camCalib[cam][k].trim() === "") {
        appendLog(`[${cam}] calibration not saved: ${k} is empty\n\n`);
        return;
      }
      body[k] = Number(camCalib[cam][k]);
    }
    setCamCalibBusy(true);
    try {
      const r = await apiFetch(`/api/sensors/${cam}/calibration/${size.w}x${size.h}`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(body),
      });
      const j = (await r.json().catch(() => null)) as { stderr?: string; error?: string } | null;
      if (!r.ok) {
        appendLog(`[${cam}] calibration save failed: ${j?.stderr ?? j?.error ?? r.status}\n\n`);
        return;
      }
      setCamCalibNote((prev) => ({
        ...prev,
        [cam]: { found: true, text: `saved intrinsics for ${size.w}x${size.h}` },
      }));
      appendLog(
        cam === "frontcam"
          ? `[frontcam] intrinsics saved for ${size.w}x${size.h}. Perception reads them when it starts.\n\n`
          : `[bottomcam] intrinsics saved for ${size.w}x${size.h}.\n\n`
      );
    } catch (e) {
      appendLog(`[${cam}] calibration save error: ${String(e)}\n\n`);
    } finally {
      setCamCalibBusy(false);
    }
  }

  // Changing image_width / image_height auto-loads the intrinsics saved for that size.
  useEffect(() => {
    const size = camImageSize();
    if (!size) return;
    const t = window.setTimeout(() => {
      void loadCamCalib("frontcam", size.w, size.h, true);
      void loadCamCalib("bottomcam", size.w, size.h, true);
    }, 400);
    return () => window.clearTimeout(t);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [apiFetch, camImageWidth, camImageHeight]);

  const refreshNavStatus = useCallback(async () => {
    if (!currentTargetId) {
      setNavRunning(false);
      setNavStatusView("inactive");
      setBagPlaybackRun(null);
      return;
    }
    try {
      const r = await apiFetch(`/api/nav/status`);
      if (!r.ok) {
        setNavRunning(false);
        setNavStatusView("inactive");
        return;
      }
      const j = (await r.json()) as {
        navigationRunning?: boolean;
        statusTimeout?: boolean;
        bagPlayback?: boolean;
        bagRun?: string | null;
      };
      const running = !!j.navigationRunning;
      setNavRunning(running);
      setNavStatusView(running ? "active" : "inactive");
      const run =
        j.bagPlayback && j.bagRun && typeof j.bagRun === "string" && /^run\d+$/.test(j.bagRun)
          ? j.bagRun
          : null;
      setBagPlaybackRun(run);
    } catch {
      setNavRunning(false);
      setNavStatusView("inactive");
    }
  }, [apiFetch, currentTargetId]);

  const refreshControlStatus = useCallback(async () => {
    if (!currentTargetId) {
      setControl2dRunning(false);
      setControl3dRunning(false);
      setControl2dStatusView("inactive");
      setControl3dStatusView("inactive");
      return;
    }
    const [r2d, r3d] = await Promise.allSettled([
      apiFetch(`/api/control2d/status`),
      apiFetch(`/api/control3d/status`),
    ]);

    if (r2d.status === "fulfilled" && r2d.value.ok) {
      try {
        const j = (await r2d.value.json()) as { running?: boolean };
        const running = !!j.running;
        setControl2dRunning(running);
        setControl2dStatusView(running ? "active" : "inactive");
      } catch {
        setControl2dStatusView("unknown");
      }
    } else {
      setControl2dStatusView("unknown");
    }
    if (r3d.status === "fulfilled" && r3d.value.ok) {
      try {
        const j = (await r3d.value.json()) as { running?: boolean };
        const running = !!j.running;
        setControl3dRunning(running);
        setControl3dStatusView(running ? "active" : "inactive");
      } catch {
        setControl3dStatusView("unknown");
      }
    } else {
      setControl3dStatusView("unknown");
    }
  }, [apiFetch, currentTargetId]);

  useEffect(() => {
    if (!currentTargetId) return;
    setNavStatusView("checking");
    setControl2dStatusView("checking");
    setControl3dStatusView("checking");
  }, [currentTargetId]);

  useEffect(() => {
    if (!currentTargetId || page !== "gui") return;
    void refreshNavStatus();
    const id = window.setInterval(() => void refreshNavStatus(), 2000);
    return () => window.clearInterval(id);
  }, [refreshNavStatus, currentTargetId, page]);

  useEffect(() => {
    if (!currentTargetId || page !== "gui") return;
    void refreshControlStatus();
    const id = window.setInterval(() => void refreshControlStatus(), 2000);
    return () => window.clearInterval(id);
  }, [refreshControlStatus, currentTargetId, page]);

  // When switching vehicle tabs, swap displayed lists to that vehicle's cached data.
  useEffect(() => {
    const tid = currentTargetId;
    if (!tid) return;
    setTopics(topicsByTargetIdRef.current[tid] ?? []);
    setNodes(nodesByTargetIdRef.current[tid] ?? []);
    setUsbDevices(usbByTargetIdRef.current[tid] ?? []);
    setEthernetDevices(ethernetByTargetIdRef.current[tid] ?? []);
    setUdevMap(udevMapByTargetIdRef.current[tid] ?? []);
    setSensorRunning(sensorRunningByTargetIdRef.current[tid] ?? {});
  }, [currentTargetId]);

  useEffect(() => {
    void (async () => {
      try {
        const r = await apiFetch(`/api/health`);
        const j = (await r.json().catch(() => null)) as { connected?: boolean; target?: string } | null;
        if (j && typeof j.connected === "boolean") {
          setConnected(j.connected);
          if (j.connected && j.target) setConnectedLabel(j.target);
          else if (!j.connected) setConnectedLabel("not connected");
        }
      } catch {
        /* ignore */
      }
    })();
  }, [httpBase]);

  const wsRef = useRef<WebSocket | null>(null);
  const teleRosRef = useRef<any | null>(null);
  const teleRosHostRef = useRef<string | null>(null);
  /** Skip log spam when we close rosbridge on purpose (host/vehicle switch, unmount). */
  const teleRosQuietCloseRef = useRef(false);
  const teleRosFailLogTimerRef = useRef<number | null>(null);

  const closeTeleRosQuietly = useCallback(() => {
    teleRosQuietCloseRef.current = true;
    if (teleRosFailLogTimerRef.current != null) {
      window.clearTimeout(teleRosFailLogTimerRef.current);
      teleRosFailLogTimerRef.current = null;
    }
    try {
      teleRosRef.current?.close?.();
    } catch {}
    teleRosRef.current = null;
    teleRosHostRef.current = null;
    // Allow a tick so the close handler sees the quiet flag.
    window.setTimeout(() => {
      teleRosQuietCloseRef.current = false;
    }, 0);
  }, []);
  const echoSubRef = useRef<any | null>(null);
  const sensorPlotsRef = useRef<SensorPlotsSectionHandle | null>(null);
  const connectInFlightRef = useRef(false);
  const rosGraphLoadingCountRef = useRef(0);
  const rosGraphInFlightRef = useRef(false);
  const rosGraphPendingRef = useRef(false);
  const rosGraphPendingManualRef = useRef(false);
  const sensorStatusChainRef = useRef<Promise<void>>(Promise.resolve());
  const rosbridgeReachable = status?.rosbridgeTcpMs !== null && status?.rosbridgeTcpMs !== undefined;

  const filteredTopics = useMemo(() => {
    const q = topicFilter.trim();
    if (!q) return topics;
    return topics.filter((t) => t.includes(q));
  }, [topics, topicFilter]);

  function appendEcho(s: string) {
    setEchoText((prev) => {
      const next = prev + s;
      // keep last ~200k chars
      return next.length > 200_000 ? next.slice(next.length - 200_000) : next;
    });
  }

  function appendLog(s: string) {
    setLogText((prev) => {
      const next = prev + s;
      return next.length > 200_000 ? next.slice(next.length - 200_000) : next;
    });
  }

  function appendMros(s: string) {
    setMrosText((prev) => {
      const next = prev + s;
      return next.length > 200_000 ? next.slice(next.length - 200_000) : next;
    });
  }

  function stopMros() {
    const ws = mrosWsRef.current;
    mrosWsRef.current = null;
    if (ws) ws.close();
  }

  function startMros() {
    stopMros();
    setMrosText("");
    const qs = new URLSearchParams();
    if (currentTargetId) qs.set("targetId", currentTargetId);
    const ws = new WebSocket(`${wsBase}/ws/mros${qs.toString() ? `?${qs.toString()}` : ""}`);
    mrosWsRef.current = ws;
    ws.onmessage = (ev) => {
      try {
        const msg = JSON.parse(ev.data as string) as { type: string; chunk?: string; message?: string };
        if (msg.type === "status" && msg.message) appendMros(`[status] ${msg.message}\n`);
        if (msg.type === "out" && msg.chunk) appendMros(msg.chunk);
        if (msg.type === "err" && msg.chunk) appendMros(`[stderr] ${msg.chunk}`);
      } catch {
        appendMros(String(ev.data));
      }
    };
    ws.onclose = () => appendMros("\n[status] connection closed\n");
    ws.onerror = () => appendMros("\n[status] websocket error\n");
  }

  const getTeleRos = useCallback((): any | null => {
    const host = (activeDashboard?.host ?? jetsonHost).trim();
    if (!host) {
      setLogText((prev) => {
        const next = prev + "[rosbridge] missing jetson host\n";
        return next.length > 200_000 ? next.slice(next.length - 200_000) : next;
      });
      return null;
    }
    // If selected vehicle changed, drop the previous rosbridge connection so we don't
    // keep echo/plot/modem attached to the old vehicle.
    if (teleRosRef.current && teleRosHostRef.current && teleRosHostRef.current !== host) {
      closeTeleRosQuietly();
    }
    if (teleRosRef.current) return teleRosRef.current;

    const ros = new ROSLIB.Ros({ url: `ws://${host}:9090` });
    teleRosRef.current = ros;
    teleRosHostRef.current = host;

    // "Rosbridge: reachable" is a backend TCP probe. This WebSocket is from the browser
    // and can briefly error/close during StrictMode remounts or host switches — don't spam.
    ros.on("connection", () => {
      if (teleRosFailLogTimerRef.current != null) {
        window.clearTimeout(teleRosFailLogTimerRef.current);
        teleRosFailLogTimerRef.current = null;
      }
    });
    ros.on("error", () => {
      if (teleRosQuietCloseRef.current) return;
      if (teleRosFailLogTimerRef.current != null) return;
      teleRosFailLogTimerRef.current = window.setTimeout(() => {
        teleRosFailLogTimerRef.current = null;
        const still = teleRosRef.current;
        if (still && typeof still.isConnected === "boolean" && still.isConnected) return;
        if (teleRosQuietCloseRef.current) return;
        setLogText((prev) => {
          const next =
            prev + "[rosbridge] connection error (is rosbridge running? port 9090 reachable?)\n";
          return next.length > 200_000 ? next.slice(next.length - 200_000) : next;
        });
      }, 1500);
    });
    ros.on("close", () => {
      const quiet = teleRosQuietCloseRef.current;
      if (teleRosRef.current === ros) {
        teleRosRef.current = null;
        teleRosHostRef.current = null;
      }
      if (quiet) return;
      // Unexpected drop after we had a socket — keep a single line, no pair with bogus error.
      setLogText((prev) => {
        if (prev.endsWith("[rosbridge] connection closed\n")) return prev;
        const next = prev + "[rosbridge] connection closed\n";
        return next.length > 200_000 ? next.slice(next.length - 200_000) : next;
      });
    });
    return ros;
  }, [activeDashboard?.host, jetsonHost, closeTeleRosQuietly]);

  const teleopControlLocked = control2dRunning || control3dRunning;
  const [teleopArmed, setTeleopArmed] = useState({ keyboard: false, joy: false });
  // The teleop panel lives in a detached host node that is re-attached into the dashboard layout, so
  // switching to VISUALIZER / TERMINALS does not unmount it (unmounting would disarm the thrusters).
  const teleopHostRef = useRef<HTMLDivElement | null>(null);
  if (!teleopHostRef.current && typeof document !== "undefined") {
    const host = document.createElement("div");
    host.style.cssText = "height:100%;width:100%;min-height:0;";
    teleopHostRef.current = host;
  }
  const attachTeleopHost = useCallback((el: HTMLElement | null) => {
    const host = teleopHostRef.current;
    if (el && host && host.parentElement !== el) el.appendChild(host);
  }, []);

  function onStartDragLog() {
    draggingLogRef.current = true;
  }

  function onStartDragTeleop() {
    draggingTeleopRef.current = true;
  }

  function onStartDragCol(which: 1 | 2) {
    draggingColRef.current = which;
  }

  useEffect(() => {
    const onMove = (e: MouseEvent) => {
      if (draggingLogRef.current) {
        const el = rightSplitRef.current;
        if (!el) return;
        const r = el.getBoundingClientRect();
        const y = e.clientY - r.top;
        const frac = 1 - y / r.height;
        const clamped = Math.max(0.12, Math.min(0.75, frac));
        setLogFrac(clamped);
      }
      if (draggingTeleopRef.current) {
        const el = leftSplitRef.current;
        if (!el) return;
        const r = el.getBoundingClientRect();
        const y = e.clientY - r.top;
        const frac = 1 - y / r.height;
        setTeleopFrac(Math.max(0.22, Math.min(0.78, frac)));
      }
      const which = draggingColRef.current;
      if (which) {
        const el = mainSplitRef.current;
        if (!el) return;
        const r = el.getBoundingClientRect();
        const x = e.clientX - r.left;
        const minL = 0.15;
        const minM = 0.3;
        const minR = 0.12;
        if (which === 1) {
          // Move left|middle boundary; keep right fixed.
          const maxL = 1 - rightColFrac - minM;
          const next = Math.max(minL, Math.min(maxL, x / r.width));
          setLeftColFrac(next);
        } else {
          // Move middle|right boundary; keep left fixed.
          const nextRight = Math.max(minR, Math.min(1 - leftColFrac - minM, 1 - x / r.width));
          setRightColFrac(nextRight);
        }
      }
    };
    const onUp = () => {
      draggingLogRef.current = false;
      draggingTeleopRef.current = false;
      draggingColRef.current = 0;
    };
    window.addEventListener("mousemove", onMove);
    window.addEventListener("mouseup", onUp);
    return () => {
      window.removeEventListener("mousemove", onMove);
      window.removeEventListener("mouseup", onUp);
    };
  }, [leftColFrac, rightColFrac]);

  function enterDemoMode() {
    const targetId = DEMO_TARGET_ID;
    const profile: VesselProfile = {
      user: "demo",
      host: "offline",
      port: "22",
      password: "",
      auvDir: "/demo",
      networkMode: "lan",
    };
    const entry: ConnectedVehicle = {
      id: `demo-${Date.now()}`,
      vessel: "AUV",
      targetId,
      profile,
      label: "demo@offline (preview)",
      connectedAtMs: Date.now(),
    };
    setConnectedVehicles((prev) => [entry, ...prev.filter((e) => e.targetId !== DEMO_TARGET_ID)]);
    setConnected(true);
    setConnectedLabel("demo@offline (preview)");
    setActiveVessel("AUV");
    setDetectedContainer(null);
    setActiveDashboardTargetId(targetId);
    setOpenDashboards([targetId]);
    setPage("gui");
    setTopTab(0);
    setAuvConnectErr(null);
    setAsvConnectErr(null);
    appendLog("[demo] offline preview — layout only; live sensors/ROS unavailable\n\n");
  }

  async function connect(profileOverride?: VesselProfile, vesselOverride?: VesselKey) {
    if (connectInFlightRef.current) return;
    const vessel = vesselOverride ?? activeVessel;
    const profile = profileOverride ?? (vessel === "AUV" ? auvProfile : asvProfile);

    // Offline layout preview — no SSH / vehicle required.
    if (profile.password.trim().toLowerCase() === DEMO_PASSWORD) {
      enterDemoMode();
      return;
    }

    if (vessel === "AUV") setAuvConnectErr(null);
    else setAsvConnectErr(null);
    // Prevent duplicates (especially for adding multiple AUVs)
    if (vessel === "AUV") {
      const u = profile.user.trim();
      const h = profile.host.trim();
      if (u && h) {
        const dup = connectedVehicles.some(
          (e) => e.vessel === "AUV" && e.profile.user.trim() === u && e.profile.host.trim() === h
        );
        if (dup) {
          appendLog(`[connect] skipped: vehicle already connected (${u}@${h})\n\n`);
          setAuvConnectErr("Vehicle already connected");
          return;
        }
      }
    }
    connectInFlightRef.current = true;
    setBusy("/api/connect");
    try {
      const r = await fetch(`${httpBase}/api/connect`, {
        method: "POST",
        headers: { "content-type": "application/json" },
        body: JSON.stringify({
          host: profile.host.trim(),
          user: profile.user.trim(),
          port: Number(profile.port || "22"),
          password: profile.password,
          auvDir: profile.auvDir.trim(),
          networkMode: profile.networkMode ?? DEFAULT_NETWORK_MODE,
        })
      });
      const j = (await r.json()) as {
        ok?: boolean;
        stderr?: string;
        target?: string;
        containerName?: string;
        targetId?: string;
        docker?: {
          running?: boolean;
          stackRunning?: boolean;
          stackComplete?: boolean;
          containers?: { name: string; image: string; status: string; id: string }[];
        } | null;
      };
      if (!r.ok || !j.ok) {
        setConnected(false);
        setConnectedLabel("not connected");
        appendLog(`[connect] failed\n${j.stderr ?? "unknown error"}\n\n`);
        if (vessel === "AUV") setAuvConnectErr(j.stderr ?? "Connect failed");
        else setAsvConnectErr(j.stderr ?? "Connect failed");
        return;
      }
      const targetId = String(j.targetId ?? "").trim();
      if (!targetId) {
        throw new Error("backend did not return targetId");
      }
      setActiveVessel(vessel);
      setConnected(true);
      setConnectedLabel(j.target ?? "connected");
      setDetectedContainer(j.containerName ?? null);
      appendLog(`[connect] ok: ${j.target ?? ""}\n\n`);

      // Apply docker snapshot from connect (no 500ms wait / second SSH round-trip).
      const d = j.docker;
      if (d) {
        const running = typeof d.stackRunning === "boolean" ? d.stackRunning : !!d.running;
        const complete = d.stackComplete === true;
        setDockerRunningByTarget((prev) => ({ ...prev, [targetId]: running }));
        setDockerCompleteByTarget((prev) => ({ ...prev, [targetId]: complete }));
        setDockerRunning(running);
        if (Array.isArray(d.containers)) setAllContainers(d.containers);
        if (complete) {
          appendLog(`[docker] core stack already running\n\n`);
        }
      }

      // Track connected vehicles (client-side list). Backend remains single-target; we can switch between entries.
      const newEntry: ConnectedVehicle = {
        id: `${Date.now()}-${Math.random().toString(16).slice(2)}`,
        vessel,
        targetId,
        profile: { ...profile, password: "" }, // don't keep password in the list
        label: j.target ?? `${profile.user}@${profile.host}:${profile.port}`,
        connectedAtMs: Date.now(),
      };
      setConnectedVehicles((prev) => {
        // de-dupe by host+user+port+dir+vessel
        const key = `${vessel}|${profile.user}|${profile.host}|${profile.port}|${profile.auvDir}`;
        const filtered = prev.filter((e) => `${e.vessel}|${e.profile.user}|${e.profile.host}|${e.profile.port}|${e.profile.auvDir}` !== key);
        return [newEntry, ...filtered];
      });

      // Clear AUV fields after successful AUV connection so another AUV can be added quickly.
      if (vessel === "AUV") {
        setAuvProfile({
          user: "timi",
          host: NETWORK_MODE_LAN_IP,
          port: "22",
          password: DEFAULT_JETSON_PASSWORD,
          auvDir: "/home/timi/AUV",
          networkMode: "lan",
        });
      } else {
        setAsvProfile((p) => ({ ...p, host: "", password: "" }));
      }

      // Do NOT auto-open a dashboard on connect.
      // Dashboard tabs are created only when user clicks "Dashboard" for a vehicle.

      // Refresh only if connect did not already return a docker snapshot.
      if (!d) {
        void fetchDockerStatusFor(targetId);
      } else if (!Array.isArray(d.containers)) {
        void fetchContainerList();
      }
      void fetchRosbagStatus();
    } catch (e) {
      setConnected(false);
      setConnectedLabel("not connected");
      appendLog(`[connect] error: ${String(e)}\n\n`);
      if (vessel === "AUV") setAuvConnectErr(String(e));
      else setAsvConnectErr(String(e));
    } finally {
      setBusy(null);
      connectInFlightRef.current = false;
    }
  }

  function closeDashboardTab(targetId: string) {
    // Closing a dashboard tab only hides that dashboard view (keeps vehicle connected).
    setOpenDashboards((prev) => {
      const next = prev.filter((id) => id !== targetId);
      if (next.length === 0) {
        setActiveDashboardTargetId(null);
        setPage("landing");
        stopEcho();
        stopPlot();
        stopCamera();
        stopModemEchos();
        stopMros();
      } else if (activeDashboardTargetId === targetId) {
        setActiveDashboardTargetId(next[0]);
      }
      return next;
    });
  }

  async function ensureBackendConnected(): Promise<boolean> {
    try {
      const r = await apiFetch(`/api/health`);
      const j = (await r.json().catch(() => null)) as null | { connected?: boolean; target?: string };
      const ok = !!j?.connected;
      if (ok) return true;
    } catch {
      // fall through to reconnect attempt
    }

    // Backend lost state (restart) or never connected; re-run connect using current form values.
    await connect();
    try {
      const r2 = await apiFetch(`/api/health`);
      const j2 = (await r2.json().catch(() => null)) as null | { connected?: boolean };
      return !!j2?.connected;
    } catch {
      return false;
    }
  }

  async function postJson(path: string) {
    const isSensorsBulk = path === "/api/sensors/activate" || path === "/api/sensors/deactivate";
    const expectRunning = path === "/api/sensors/activate";
    if (isSensorsBulk) setSensorsBulkBusy(true);
    else setBusy(path);

    // Poll status often during/after Activate·Deactivate All so dots flip as processes
    // appear, instead of waiting on the 5s background interval (and the old script sleep 5).
    let rapidPollId: number | undefined;
    if (isSensorsBulk) {
      void fetchSensorStatus();
      rapidPollId = window.setInterval(() => {
        void fetchSensorStatus();
      }, 700);
    }

    try {
      const r = await apiFetch(path, { method: "POST" });
      const j = (await r.json()) as { code: number; stdout?: string; stderr?: string };
      appendLog(`[${path}] exit=${j.code}\n`);
      if (j.stdout) appendLog(j.stdout);
      if (j.stderr) appendLog(`\n[stderr]\n${j.stderr}\n`);
      appendLog("\n");

      if (isSensorsBulk) {
        // Hold the busy state until lights catch up (or timeout). ROS nodes start over several seconds.
        const deadline = Date.now() + (expectRunning ? 18_000 : 8_000);
        const ids = [
          "dvl",
          "sbg",
          "ping2",
          "ping360",
          "frontcam",
          "bottomcam",
          "modem",
          "bar30_ps",
          "uno_light",
          "sidescan",
          "frontscan",
        ];
        while (Date.now() < deadline) {
          const live = sensorRunningLiveRef.current;
          if (ids.every((id) => !!live[id] === expectRunning)) break;
          await new Promise((resolve) => setTimeout(resolve, 700));
        }
        refreshRosGraphAfterSensorChange();
      }
    } catch (e) {
      appendEcho(`[${path}] error: ${String(e)}\n\n`);
      if (isSensorsBulk) {
        void fetchSensorStatus();
        refreshRosGraphAfterSensorChange();
      }
    } finally {
      if (rapidPollId != null) window.clearInterval(rapidPollId);
      if (isSensorsBulk) {
        void fetchSensorStatus();
        setSensorsBulkBusy(false);
      } else setBusy(null);
    }
  }

  async function waitUntilSensorRunning(
    sensorId: string,
    expectRunning: boolean,
    timeoutMs = 12_000,
    intervalMs = 100
  ): Promise<boolean> {
    const deadline = Date.now() + timeoutMs;
    let probeInFlight = false;

    const runProbe = () => {
      if (probeInFlight) return;
      probeInFlight = true;
      void (async () => {
        try {
          // Keep probe short so a slow SSH fallback cannot block the wait loop for seconds.
          const r = await apiFetch(`/api/sensors/status/${sensorId}`, {
            signal: AbortSignal.timeout(2_000),
          });
          if (!r.ok) return;
          const j = (await r.json()) as { running?: boolean };
          if (typeof j.running !== "boolean") return;
          // Only apply when it confirms what we're waiting for — never clobber a green
          // poll result with a lagging "stopped" probe (that left buttons stuck on …).
          if (j.running !== expectRunning) return;
          const tid = currentTargetId;
          const next = { ...sensorRunningLiveRef.current, [sensorId]: j.running };
          sensorRunningLiveRef.current = next;
          setSensorRunning((prev) => {
            const merged = { ...prev, [sensorId]: j.running! };
            if (tid) sensorRunningByTargetIdRef.current[tid] = merged;
            return merged;
          });
        } catch {
          /* ignore */
        } finally {
          probeInFlight = false;
        }
      })();
    };

    while (Date.now() < deadline) {
      if (sensorRunningLiveRef.current[sensorId] === expectRunning) {
        return true;
      }
      runProbe();
      await new Promise((resolve) => setTimeout(resolve, intervalMs));
    }
    return sensorRunningLiveRef.current[sensorId] === expectRunning;
  }

  function ping360StartBody() {
    return {
      angle_sector: paramNumberOr(ping360AngleSector, 360, { min: 60, max: 360 }),
      angle_center: paramNumberOr(ping360AngleCenter, 180, { min: 0, max: 359 }),
      angle_step: paramNumberOr(ping360AngleStep, 1, { min: 1, max: 20 }),
      range_max: paramNumberOr(ping360RangeMax, 2, { min: 1, max: 50 }),
      gain: paramNumberOr(ping360Gain, 1, { min: 0, max: 2 }),
    };
  }

  function ping2StartBody() {
    return {
      speed: paramNumberOr(ping2Speed, 1450000, { min: 1400000, max: 1600000 }),
      gain_num: paramNumberOr(ping2GainNum, 1, { min: 0, max: 6 }),
      scan_start: paramNumberOr(ping2ScanStart, 100, { min: 30, max: 200 }),
      scan_length: paramNumberOr(ping2ScanLength, 3000, { min: 2000, max: 10000 }),
    };
  }

  function camStartBody() {
    return {
      image_width: paramNumberOr(camImageWidth, 640, { min: 160, max: 1920 }),
      image_height: paramNumberOr(camImageHeight, 480, { min: 120, max: 1080 }),
      framerate: paramNumberOr(camFramerate, 20, { min: 1, max: 60 }),
    };
  }

  function sidescanStartBody() {
    return {
      speed_of_sound_mm: paramNumberOr(ssSpeedOfSoundMm, 1482000, { min: 1482000, max: 1500000 }),
      start_mm: paramNumberOr(ssStartMm, 0, { min: 0, max: 5000 }),
      length_mm: paramNumberOr(ssLengthMm, 5000, { min: 0, max: 300000 }),
      msec_per_ping: paramNumberOr(ssMsecPerPing, 0, { min: 0, max: 10 }),
      pulse_len_percent: paramNumberOr(ssPulseLenPercent, 0.002, {
        min: 0.002,
        max: 0.004,
        integer: false,
      }),
      filter_duration_percent: paramNumberOr(ssFilterDurationPercent, 0.0015, {
        min: 0.0015,
        max: 0.0016,
        integer: false,
      }),
      gain_index: paramNumberOr(ssGainIndex, -1, { min: -1, max: 7 }),
      num_results: paramNumberOr(ssNumResults, 600, { min: 200, max: 1200 }),
    };
  }

  function sensorStartBody(id: string): Record<string, unknown> | undefined {
    if (id === "ping360") return ping360StartBody();
    if (id === "ping2") return ping2StartBody();
    if (id === "frontcam" || id === "bottomcam") return camStartBody();
    if (id === "sidescan" || id === "frontscan") return sidescanStartBody();
    return undefined;
  }

  async function postSensorAction(
    path: string,
    sensorId: string,
    expectRunning: boolean,
    body?: Record<string, unknown>
  ) {
    const gen = (sensorActionGenRef.current[sensorId] ?? 0) + 1;
    sensorActionGenRef.current[sensorId] = gen;
    sensorBusyExpectRef.current[sensorId] = expectRunning;
    setSensorRowBusyMap((prev) => ({ ...prev, [sensorId]: true }));

    const clearBusyIfCurrent = () => {
      if (sensorActionGenRef.current[sensorId] !== gen) return;
      delete sensorBusyExpectRef.current[sensorId];
      setSensorRowBusyMap((prev) => {
        if (!prev[sensorId]) return prev;
        const next = { ...prev };
        delete next[sensorId];
        return next;
      });
    };

    // Cameras: update feed pane immediately (dot still waits for verified status).
    if (sensorId === "frontcam") {
      if (expectRunning) {
        setFrontCamWantFeed(true);
        setFrontCamHasFrame(false);
        setFrontCamErr("");
      } else {
        setFrontCamWantFeed(false);
        setFrontCamHasFrame(false);
        setFrontCamPublishing(false);
        setFrontCamUrl("");
        setFrontCamErr("");
        setCamStreamEpoch((n) => n + 1);
      }
    } else if (sensorId === "bottomcam") {
      if (expectRunning) {
        setBottomCamWantFeed(true);
        setBottomCamHasFrame(false);
        setBottomCamErr("");
      } else {
        setBottomCamWantFeed(false);
        setBottomCamHasFrame(false);
        setBottomCamPublishing(false);
        setBottomCamUrl("");
        setBottomCamErr("");
        setCamStreamEpoch((n) => n + 1);
      }
    }

    // Poll status in parallel with start/stop. Unlock as soon as the light matches —
    // do not keep On/Off on "…" waiting for HTTP/ROS-graph to finish.
    const waitMs = sensorId === "frontcam" || sensorId === "bottomcam" ? 25_000 : 12_000;
    appendLog(`[${path}] ${expectRunning ? "starting…" : "stopping…"}\n`);
    const waitPromise = waitUntilSensorRunning(sensorId, expectRunning, waitMs).then((ok) => {
      if (ok) {
        clearBusyIfCurrent();
        appendLog(`[${path}] status ${expectRunning ? "running" : "stopped"}\n`);
      }
      return ok;
    });

    try {
      const r = await apiFetch(path, {
        method: "POST",
        headers: body ? { "Content-Type": "application/json" } : undefined,
        body: body ? JSON.stringify(body) : undefined,
        signal: AbortSignal.timeout(45_000),
      });
      const j = (await r.json()) as {
        code: number;
        stdout?: string;
        stderr?: string;
      };
      appendLog(`[${path}] exit=${j.code}\n`);
      if (j.stdout) appendLog(j.stdout);
      if (j.stderr) appendLog(`\n[stderr]\n${j.stderr}\n`);
      appendLog("\n");

      if (sensorActionGenRef.current[sensorId] !== gen) return;
      const ok = await waitPromise;
      if (sensorActionGenRef.current[sensorId] !== gen) return;
      if (!ok) await fetchSensorStatus();
      // Defer heavy ros2 graph SSH so it doesn't compete with status probes right after On.
      window.setTimeout(() => refreshRosGraphAfterSensorChange(), 500);
    } catch (e) {
      appendEcho(`[${path}] error: ${String(e)}\n\n`);
      if (sensorActionGenRef.current[sensorId] === gen) {
        void fetchSensorStatus();
        window.setTimeout(() => refreshRosGraphAfterSensorChange(), 500);
      }
    } finally {
      clearBusyIfCurrent();
    }
  }

  async function fetchSensorStatus(): Promise<void> {
    const task = sensorStatusChainRef.current.catch(() => undefined).then(async () => {
      const tid = currentTargetId;
      try {
        const r = await apiFetch(`/api/sensors/status`, { signal: AbortSignal.timeout(30_000) });
        if (!r.ok) return;
        const j = (await r.json()) as { status?: Record<string, boolean> };
        if (!j.status || typeof j.status !== "object") return;
        setSensorRunning((prev) => {
          const next = { ...prev, ...j.status };
          sensorRunningLiveRef.current = next;
          if (tid) sensorRunningByTargetIdRef.current[tid] = next;
          return next;
        });
      } catch {
        // Keep last known state on timeout/error.
      }
    });
    sensorStatusChainRef.current = task.catch(() => undefined);
    await task;
  }

  function applyTopicsList(next: string[]) {
    setTopics(next);
    if (currentTargetId) topicsByTargetIdRef.current[currentTargetId] = next;
  }

  function applyRosGraph(nextTopics: string[], nextNodes: string[]) {
    setTopics(nextTopics);
    setNodes(nextNodes);
    if (currentTargetId) {
      topicsByTargetIdRef.current[currentTargetId] = nextTopics;
      nodesByTargetIdRef.current[currentTargetId] = nextNodes;
    }
  }

  /** Prefer rosbridge/rosapi; fall back to SSH `ros2 topic/node list`. */
  async function refreshTopics(opts?: { logErrors?: boolean }): Promise<string[] | null> {
    try {
      const ros = getTeleRos();
      const tryRosapi = Boolean(ros && (ros.isConnected || rosbridgeReachable));
      if (tryRosapi && ros) {
        try {
          const list = await getTopicsViaRosapi(ros);
          applyTopicsList(list);
          return list;
        } catch {
          /* SSH fallback below */
        }
      }
      const r = await apiFetch(`/api/ros/topics`, { signal: AbortSignal.timeout(40_000) });
      const j = (await r.json()) as TopicsResponse;
      if ("topics" in j) {
        applyTopicsList(j.topics);
        return j.topics;
      }
      if (opts?.logErrors) appendLog(`[topics] failed (exit=${j.code})\n${j.stderr}\n\n`);
      return null;
    } catch (e) {
      if (opts?.logErrors) appendLog(`[topics] error: ${String(e)}\n\n`);
      return null;
    }
  }

  async function refreshRosGraph(opts?: { showLoading?: boolean }) {
    if (rosGraphInFlightRef.current) {
      rosGraphPendingRef.current = true;
      if (opts?.showLoading) rosGraphPendingManualRef.current = true;
      return;
    }
    rosGraphInFlightRef.current = true;
    if (opts?.showLoading) {
      rosGraphLoadingCountRef.current += 1;
      setRosGraphLoading(true);
    }
    try {
      const ros = getTeleRos();
      const tryRosapi = Boolean(ros && (ros.isConnected || rosbridgeReachable));
      if (tryRosapi && ros) {
        try {
          const { topics: nextTopics, nodes: nextNodes } = await getRosGraphViaRosapi(ros);
          applyRosGraph(nextTopics, nextNodes);
          return;
        } catch (e) {
          if (opts?.showLoading) {
            appendLog(`[ros graph] rosapi unavailable (${String(e)}); trying SSH…\n`);
          }
        }
      }

      const r = await apiFetch(`/api/ros/graph`, { signal: AbortSignal.timeout(50_000) });
      const j = (await r.json()) as RosGraphResponse;
      if ("topics" in j && "nodes" in j) {
        applyRosGraph(j.topics, j.nodes);
      } else if (opts?.showLoading) {
        appendLog(`[ros graph] failed (exit=${j.code})\n${j.stderr}\n\n`);
      }
    } catch (e) {
      if (opts?.showLoading) appendLog(`[ros graph] error: ${String(e)}\n\n`);
    } finally {
      rosGraphInFlightRef.current = false;
      if (opts?.showLoading) {
        rosGraphLoadingCountRef.current = Math.max(0, rosGraphLoadingCountRef.current - 1);
        if (rosGraphLoadingCountRef.current === 0) setRosGraphLoading(false);
      }
      if (rosGraphPendingRef.current) {
        rosGraphPendingRef.current = false;
        const manual = rosGraphPendingManualRef.current;
        rosGraphPendingManualRef.current = false;
        void refreshRosGraph(manual ? { showLoading: true } : undefined);
      }
    }
  }

  /** After sensor start/stop: refresh once status is known, then follow up as publishers appear. */
  function refreshRosGraphAfterSensorChange() {
    void refreshRosGraph();
    window.setTimeout(() => void refreshRosGraph(), 2000);
    window.setTimeout(() => void refreshRosGraph(), 5000);
  }

  /** After `ros2 bag play`, publishers need a moment to appear in `ros2 topic list`. */
  function refreshRosGraphAfterBagPlay() {
    void refreshRosGraph();
    window.setTimeout(() => void refreshRosGraph(), 1200);
  }

  async function syncBagPlaybackFromServer() {
    await refreshNavStatus();
  }

  async function refreshUsbDevices() {
    setBusy("/api/devices/usb");
    try {
      const [usbR, ethR] = await Promise.all([
        apiFetch(`/api/devices/usb`, { signal: AbortSignal.timeout(20_000) }),
        apiFetch(`/api/devices/ethernet`, { signal: AbortSignal.timeout(8_000) }),
      ]);
      const usbJ = (await usbR.json()) as UsbDevicesResponse & { stderr?: string; code?: number };
      const ethJ = (await ethR.json()) as {
        devices?: {
          id: string;
          label: string;
          status: string;
          endpoints: { name: string; host: string; status: string }[];
        }[];
        code?: number;
        stderr?: string;
      };
      if (usbR.ok && "devices" in usbJ && Array.isArray(usbJ.devices)) {
        setUsbDevices(usbJ.devices);
        if (currentTargetId) usbByTargetIdRef.current[currentTargetId] = usbJ.devices;
        appendLog(`[devices] listed ${usbJ.devices.length} USB device(s)\n`);
      } else {
        appendLog(`[devices] USB failed (exit=${usbJ.code ?? usbR.status})\n${usbJ.stderr ?? ""}\n`);
      }
      if (ethR.ok && Array.isArray(ethJ.devices)) {
        setEthernetDevices(ethJ.devices);
        if (currentTargetId) ethernetByTargetIdRef.current[currentTargetId] = ethJ.devices;
        appendLog(`[devices] ethernet: ${ethJ.devices.map((d) => `${d.label}=${d.status}`).join(", ")}\n\n`);
      } else {
        appendLog(`[devices] ethernet failed (exit=${ethJ.code ?? ethR.status})\n${ethJ.stderr ?? ""}\n\n`);
      }
    } catch (e) {
      appendLog(`[devices] error: ${String(e)}\n\n`);
    } finally {
      setBusy(null);
    }
  }

  /** Silent load for Devices tab open — no global busy, no terminal spam. */
  async function fetchUsbDevicesQuiet() {
    try {
      const r = await apiFetch(`/api/devices/usb`, { signal: AbortSignal.timeout(20_000) });
      const j = (await r.json()) as UsbDevicesResponse & { stderr?: string; code?: number };
      if (r.ok && "devices" in j && Array.isArray(j.devices)) {
        setUsbDevices(j.devices);
        if (currentTargetId) usbByTargetIdRef.current[currentTargetId] = j.devices;
      }
    } catch {
      /* keep last known list */
    }
  }

  async function fetchEthernetDevicesQuiet() {
    try {
      const r = await apiFetch(`/api/devices/ethernet`, { signal: AbortSignal.timeout(8_000) });
      const j = (await r.json()) as {
        devices?: {
          id: string;
          label: string;
          status: string;
          endpoints: { name: string; host: string; status: string }[];
        }[];
      };
      if (r.ok && Array.isArray(j.devices)) {
        setEthernetDevices(j.devices);
        if (currentTargetId) ethernetByTargetIdRef.current[currentTargetId] = j.devices;
      }
    } catch {
      /* keep last known list */
    }
  }

  async function fetchUdevMap(): Promise<
    { symlink: string; realDevice: string | null; status: string }[]
  > {
    try {
      const r = await apiFetch(`/api/devices/udev-map`, { signal: AbortSignal.timeout(12_000) });
      const j = (await r.json()) as { mappings: { symlink: string; realDevice: string | null; status: string }[] };
      const list = j.mappings ?? [];
      setUdevMap(list);
      if (currentTargetId) udevMapByTargetIdRef.current[currentTargetId] = list;
      return list;
    } catch {
      // Keep the last good map. A failed poll used to blank the Symlink tab.
      return currentTargetId ? udevMapByTargetIdRef.current[currentTargetId] ?? [] : [];
    }
  }

  async function activateEligibleSensors() {
    setSensorsBulkBusy(true);
    const rapidPollId = window.setInterval(() => {
      void fetchSensorStatus();
    }, 700);
    try {
      const map = await fetchUdevMap();
      await fetchEthernetDevicesQuiet();
      const eth = ethernetByTargetIdRef.current[currentTargetId ?? ""] ?? ethernetDevices;
      const ids = SENSOR_ROWS.map((s) => s.id).filter(
        (id) => sensorEligible(id, map, eth) && !sensorRunningLiveRef.current[id]
      );
      if (ids.length === 0) {
        appendLog(`[sensors] Activate All: no eligible sensors (symlink / SS450)\n\n`);
        return;
      }
      appendLog(`[sensors] Activate All: starting ${ids.join(", ")}\n`);
      await Promise.all(
        ids.map((id) =>
          postSensorAction(`/api/sensors/start/${id}`, id, true, sensorStartBody(id))
        )
      );
    } finally {
      window.clearInterval(rapidPollId);
      void fetchSensorStatus();
      setSensorsBulkBusy(false);
    }
  }

  async function deactivateEligibleSensors() {
    setSensorsBulkBusy(true);
    const rapidPollId = window.setInterval(() => {
      void fetchSensorStatus();
    }, 700);
    try {
      const map = await fetchUdevMap();
      await fetchEthernetDevicesQuiet();
      const eth = ethernetByTargetIdRef.current[currentTargetId ?? ""] ?? ethernetDevices;
      // Prefer eligible+running; still stop any running USB sensor (symlink may have dropped).
      const ids = SENSOR_ROWS.map((s) => s.id).filter((id) => {
        if (!sensorRunningLiveRef.current[id]) return false;
        if (sensorEligible(id, map, eth)) return true;
        // USB may still need Off after unplug; SS450 Off allowed even if sonars dropped.
        return SENSOR_UDEV_NAMES[id] !== null || id === "sidescan" || id === "frontscan" || id === "dvl";
      });
      if (ids.length === 0) {
        appendLog(`[sensors] Deactivate All: nothing running to stop\n\n`);
        return;
      }
      appendLog(`[sensors] Deactivate All: stopping ${ids.join(", ")}\n`);
      await Promise.all(ids.map((id) => postSensorAction(`/api/sensors/stop/${id}`, id, false)));
    } finally {
      window.clearInterval(rapidPollId);
      void fetchSensorStatus();
      setSensorsBulkBusy(false);
    }
  }

  function applyUdevMappings(
    mappings: { symlink: string; realDevice: string | null; status: string }[] | undefined
  ) {
    const list = mappings ?? [];
    setUdevMap(list);
    if (currentTargetId) udevMapByTargetIdRef.current[currentTargetId] = list;
  }

  async function applyUdevRules() {
    setBusy("/api/devices/udev");
    try {
      const r = await apiFetch(`/api/devices/udev`, {
        method: "POST",
        signal: AbortSignal.timeout(35_000),
      });
      const j = (await r.json()) as {
        code: number;
        stdout?: string;
        stderr?: string;
        ok?: boolean;
        mappings?: { symlink: string; realDevice: string | null; status: string }[];
      };
      if (!r.ok || j.code !== 0) {
        const why = j.stderr || (r.status === 504 ? "timeout — SSH queue unblocked; retry Apply Udev Rules" : "");
        appendLog(`[udev] failed (exit=${j.code ?? r.status})\n${why}\n\n`);
      } else {
        appendLog(`[udev] rules applied successfully\n${j.stdout ? j.stdout + "\n" : ""}\n`);
        // Mappings come back in the same response — no second SSH wait.
        applyUdevMappings(j.mappings);
      }
    } catch (e) {
      appendLog(`[udev] error: ${String(e)}\n\n`);
    } finally {
      setBusy(null);
    }
  }

  function stopEcho() {
    const ws = wsRef.current;
    wsRef.current = null;
    if (ws) ws.close();
    try {
      echoSubRef.current?.unsubscribe();
    } catch {}
    echoSubRef.current = null;
  }

  async function startEcho() {
    const topic = echoTopic.trim();
    if (!topic) {
      appendEcho("[echo] pick a topic first\n\n");
      return;
    }

    stopEcho();
    setEchoText("");
    appendEcho(`[echo] subscribing via rosbridge: ${topic}\n`);

    const ros = getTeleRos();
    if (!ros) return;

    try {
      const messageType = await getTopicTypeViaRosapi(ros, topic);
      const roslibType = normalizeRoslibMessageType(messageType);
      appendEcho(`[echo] type: ${messageType}${roslibType !== messageType ? ` (roslib: ${roslibType})` : ""}\n`);
      const sub = new ROSLIB.Topic({ ros, name: topic, messageType: roslibType });
      echoSubRef.current = sub;
      sub.subscribe((msg: any) => {
        try {
          appendEcho(JSON.stringify(msg) + "\n");
        } catch {
          appendEcho(String(msg) + "\n");
        }
      });
    } catch (e) {
      appendEcho(`[echo] error: ${String(e)}\n`);
    }
  }

  function stopPlot() {
    sensorPlotsRef.current?.stopAll();
  }

  // (start/stop rosbridge removed)

  function stopCamera() {
    setFrontCamUrl("");
    setBottomCamUrl("");
    setFrontCamErr("");
    setBottomCamErr("");
    setFrontCamPublishing(false);
    setBottomCamPublishing(false);
    setFrontCamHasFrame(false);
    setBottomCamHasFrame(false);
    setFrontCamWantFeed(false);
    setBottomCamWantFeed(false);
    setCamStreamEpoch((n) => n + 1);
  }

  function mjpegStreamUrl(topic: string, epoch: number): string {
    // Proxy via MAV-GUI backend so closing the <img> tears down the upstream MJPEG
    // connection to web_video_server (direct browser→:8080 often leaves sockets half-open).
    const tid = currentTargetId ? `&targetId=${encodeURIComponent(currentTargetId)}` : "";
    return `${httpBase}/api/camera/stream?topic=${encodeURIComponent(topic)}&_=${epoch}${tid}`;
  }

  function stopModemEchos() {
    const m = modemSubRef.current;
    for (const k of Object.keys(m)) {
      try {
        m[k].unsubscribe();
      } catch {}
    }
    modemSubRef.current = {};
  }

  async function ensureModemEchos(nextTopics: string[]) {
    const desired = nextTopics.slice(0, 4);
    setModemTopics(desired);
    setModemTab((t) => (t >= desired.length ? 0 : t));

    // close removed
    for (const existing of Object.keys(modemSubRef.current)) {
      if (!desired.includes(existing)) {
        try {
          modemSubRef.current[existing].unsubscribe();
        } catch {}
        delete modemSubRef.current[existing];
      }
    }

    const ros = getTeleRos();
    if (!ros) return;

    for (const topic of desired) {
      if (modemSubRef.current[topic]) continue;
      setModemLogs((prev) => ({ ...prev, [topic]: prev[topic] ?? "" }));

      try {
        const messageType = await getTopicTypeViaRosapi(ros, topic);
        const roslibType = normalizeRoslibMessageType(messageType);
        const sub = new ROSLIB.Topic({ ros, name: topic, messageType: roslibType });
        modemSubRef.current[topic] = sub;
        sub.subscribe((msg: any) => {
          setModemLogs((prev) => {
            const cur = prev[topic] ?? "";
            const line = (() => {
              try {
                return JSON.stringify(msg);
              } catch {
                return String(msg);
              }
            })();
            const next = (cur + line + "\n").slice(-80_000);
            return { ...prev, [topic]: next };
          });
        });
      } catch (e) {
        appendLog(`[modem] subscribe error for ${topic}: ${String(e)}\n`);
      }
    }
  }

  async function fetchGsModemStatus() {
    try {
      const r = await apiFetch(`/api/gs/modem/status`, { signal: AbortSignal.timeout(4_000) });
      const j = (await r.json()) as {
        running?: boolean;
        deviceReady?: boolean;
        port?: string | null;
      };
      if (r.ok) {
        setGsModemRunning(!!j.running);
        setGsModemDeviceReady(!!j.deviceReady);
        setGsModemPort(j.port ?? null);
      }
    } catch {
      /* ignore */
    }
  }

  async function postGsModem(action: "start" | "stop") {
    setGsModemBusy(true);
    try {
      const r = await apiFetch(`/api/gs/modem/${action}`, { method: "POST", signal: AbortSignal.timeout(12_000) });
      const j = (await r.json()) as { code?: number; stdout?: string; stderr?: string };
      appendLog(`[gs modem ${action}] exit=${j.code ?? r.status}\n`);
      if (j.stdout) appendLog(j.stdout);
      if (j.stderr) appendLog(`${j.stderr}\n`);
      appendLog("\n");
      await fetchGsModemStatus();
    } catch (e) {
      appendLog(`[gs modem ${action}] error: ${String(e)}\n\n`);
    } finally {
      setGsModemBusy(false);
    }
  }

  async function sendModem(via: "pc" | "auv") {
    const data = modemText.trim();
    if (!data) {
      appendLog("[modem] enter up to 8 characters\n\n");
      return;
    }
    const path = via === "pc" ? "/api/gs/modem/send" : "/api/modem/send";
    setBusy(path);
    try {
      const r = await apiFetch(path, {
        method: "POST",
        headers: { "content-type": "application/json" },
        body: JSON.stringify({ data })
      });
      const j = (await r.json()) as { code: number; stderr?: string; stdout?: string };
      appendLog(`[${path}] exit=${j.code}\n`);
      if (j.stdout) appendLog(j.stdout);
      if (j.stderr) appendLog(`\n[stderr]\n${j.stderr}\n`);
      appendLog("\n");

      const list = (await refreshTopics({ logErrors: true })) ?? [];
      const available = list.filter((t) => t.includes("/modem/"));
      void ensureModemEchos(available);
    } catch (e) {
      appendLog(`[${path}] error: ${String(e)}\n\n`);
    } finally {
      setBusy(null);
    }
  }

  async function runDvlCommand(path: "/api/dvl/calibrate" | "/api/dvl/reset") {
    const isCalibrate = path === "/api/dvl/calibrate";
    const isReset = path === "/api/dvl/reset";
    if (isCalibrate && dvlCalibrating) return;
    if (isReset && dvlResetting) return;
    let verifyTimer = 0;
    try {
      const expectedResponseTo = path === "/api/dvl/calibrate" ? "calibrate_gyro" : "reset_dead_reckoning";
      if (isCalibrate) {
        setDvlCalibrated(false);
        setDvlCalibrating(true);
      }
      if (isReset) {
        setDvlResetDone(false);
        setDvlResetting(true);
      }
      const ros = getTeleRos();
      let sub: any | null = null;
      const verifyTimeoutMs = (isCalibrate || isReset) ? 30000 : 10000;
      let finishVerify: ((result: boolean | null) => void) | null = null;
      const verifiedPromise = new Promise<boolean | null>((resolve) => {
        let done = false;
        finishVerify = (result: boolean | null) => {
          if (done) return;
          done = true;
          try {
            sub?.unsubscribe();
          } catch {}
          resolve(result);
        };
      });
      verifyTimer = window.setTimeout(() => finishVerify?.(null), verifyTimeoutMs);
      if (ros) {
        try {
          const messageType = await getTopicTypeViaRosapi(ros, "/dvl/command/response");
          const roslibType = normalizeRoslibMessageType(messageType);
          sub = new ROSLIB.Topic({
            ros,
            name: "/dvl/command/response",
            messageType: roslibType,
            qos: { reliability: "best_effort", durability: "volatile", history: "keep_last", depth: 5 },
          } as any);
          sub.subscribe((msg: any) => {
            const responseTo = String(msg?.response_to ?? "").trim().toLowerCase();
            const norm = (s: string) => s.replace(/[^a-z0-9]/g, "");
            const expectedNorm = norm(expectedResponseTo);
            const responseNorm = norm(responseTo);
            const matchesExpected =
              responseNorm === expectedNorm ||
              responseNorm.includes(expectedNorm) ||
              expectedNorm.includes(responseNorm);
            // Some drivers report variant command keys or even blank response_to.
            // Accept success for current waiting command if response_to is missing.
            if (!matchesExpected && responseNorm.length > 0) return;
            appendLog(`[dvl] response_to=${responseTo || "<empty>"} success=${msg?.success === true}\n`);
            window.clearTimeout(verifyTimer);
            finishVerify?.(msg?.success === true);
          });
        } catch {
          window.clearTimeout(verifyTimer);
          finishVerify?.(null);
        }
      }

      const controller = new AbortController();
      const reqTimeout = window.setTimeout(() => controller.abort(), isReset ? 15000 : 20000);
      const r = await apiFetch(path, { method: "POST", signal: controller.signal });
      window.clearTimeout(reqTimeout);
      const j = (await r.json().catch(() => null)) as {
        code?: number;
        stdout?: string;
        stderr?: string;
        response?: { success?: boolean; response_to?: string };
      } | null;
      const code = Number(j?.code ?? (r.ok ? 0 : 1));
      appendLog(`[${path}] exit=${code}\n`);
      if (j?.stdout) appendLog(j.stdout);
      if (j?.stderr) appendLog(`\n[stderr]\n${j.stderr}\n`);
      appendLog("\n");
      if (code !== 0) {
        window.clearTimeout(verifyTimer);
        finishVerify?.(null);
        if (isCalibrate) setDvlCalibrating(false);
        if (isReset) setDvlResetting(false);
        return;
      }

      // The vehicle agent waits for the DVL reply before this request returns.
      // Accept that confirmation even if the rosbridge sample already passed.
      if (j?.response?.success === true) {
        window.clearTimeout(verifyTimer);
        finishVerify?.(true);
      }

      appendLog(`[dvl] command sent, verifying /dvl/command/response (${expectedResponseTo})...\n`);
      if (!ros && j?.response?.success !== true) {
        appendLog("[dvl] rosbridge unavailable; cannot verify command response.\n\n");
        window.clearTimeout(verifyTimer);
        finishVerify?.(null);
        if (isCalibrate) setDvlCalibrating(false);
        if (isReset) setDvlResetting(false);
        return;
      }
      void (async () => {
        const verified = await verifiedPromise;

        if (verified === true) {
          appendLog(`[dvl] ${expectedResponseTo}: success=true\n\n`);
          if (path === "/api/dvl/calibrate") {
            setDvlCalibrated(true);
            setDvlCalibrating(false);
            window.setTimeout(() => setDvlCalibrated(false), 2000);
          }
          if (path === "/api/dvl/reset") {
            setDvlResetDone(true);
            setDvlResetting(false);
            window.setTimeout(() => setDvlResetDone(false), 2000);
          }
        } else if (verified === false) {
          appendLog(`[dvl] ${expectedResponseTo}: success=false\n\n`);
          if (isCalibrate) setDvlCalibrating(false);
          if (isReset) setDvlResetting(false);
        } else {
          appendLog(
            `[dvl] no matching command response for ${expectedResponseTo} within ${(verifyTimeoutMs / 1000).toFixed(0)}s (timeout/error)\n\n`
          );
          if (isCalibrate) setDvlCalibrating(false);
          if (isReset) setDvlResetting(false);
        }
      })();
    } catch (e) {
      if (verifyTimer) window.clearTimeout(verifyTimer);
      appendLog(
        `[${path}] error: ${
          e instanceof DOMException && e.name === "AbortError"
            ? "request timed out - backend/SSH might be stuck"
            : String(e)
        }\n\n`
      );
      if (path === "/api/dvl/calibrate") setDvlCalibrated(false);
      if (isCalibrate) setDvlCalibrating(false);
      if (path === "/api/dvl/reset") setDvlResetDone(false);
      if (isReset) setDvlResetting(false);
    }
  }

  async function applyDvlConfig() {
    if (dvlConfigApplying) return;
    setDvlConfigApplying(true);
    setDvlConfigDone(false);
    try {
      const body = {
        speed_of_sound: paramNumberOr(dvlSpeedOfSound, 1500, { min: 1300, max: 1700 }),
        acoustic_enabled: dvlAcousticEnabled,
        dark_mode_enabled: dvlDarkModeEnabled,
        mounting_rotation_offset: paramNumberOr(dvlMountingRotationOffset, 0, {
          min: -360,
          max: 360,
          integer: false,
        }),
        range_mode: dvlRangeMode.trim() || "auto",
      };
      const r = await apiFetch(`/api/dvl/config`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(body),
        signal: AbortSignal.timeout(45_000),
      });
      const j = (await r.json().catch(() => null)) as {
        code?: number;
        stdout?: string;
        stderr?: string;
        applied?: string[];
      } | null;
      const code = Number(j?.code ?? (r.ok ? 0 : 1));
      appendLog(`[dvl config] exit=${code} applied=${(j?.applied ?? []).join(",") || "none"}\n`);
      if (j?.stdout) appendLog(j.stdout);
      if (j?.stderr) appendLog(`\n[stderr]\n${j.stderr}\n`);
      appendLog("\n");
      if (code === 0) {
        setDvlConfigDone(true);
        window.setTimeout(() => setDvlConfigDone(false), 2000);
      }
    } catch (e) {
      appendLog(`[dvl config] error: ${String(e)}\n\n`);
    } finally {
      setDvlConfigApplying(false);
    }
  }

  async function runSbgMagAction(action: "prepare" | "start" | "finish" | "save") {
    if (sbgBusy) return;
    if (action === "prepare" && !!sensorRunningLiveRef.current.sbg) {
      const msg =
        "SBG ROS2 driver is On (Sensors tab). Turn SBG Off first, then press PREPARE again.";
      appendLog(`[sbg mag prepare] ${msg}\n\n`);
      setSbgMagPrepareWarn(true);
      return;
    }
    setSbgBusy(action);
    try {
      const r = await apiFetch(`/api/sbg/mag/${action}`, {
        method: "POST",
        signal: AbortSignal.timeout(action === "prepare" ? 60_000 : 45_000),
      });
      const j = (await r.json().catch(() => null)) as {
        code?: number;
        stdout?: string;
        stderr?: string;
        message?: string;
        success?: boolean;
        report?: string;
      } | null;
      const code = Number(j?.code ?? (r.ok ? 0 : 1));
      // Bottom Log: short service status only (not the full Quality report).
      appendLog(`[sbg mag ${action}] exit=${code}\n`);
      if (j?.message) appendLog(`${j.message}\n`);
      if (j?.stderr && j.stderr !== j.message) appendLog(`${j.stderr}\n`);
      appendLog("\n");
      if (code !== 0) return;

      if (action === "prepare") {
        setSbgMagPrepareWarn(false);
        setSbgMagReady(true);
        setSbgMagMapping(false);
        setSbgMagComputed(false);
        setSbgMagSaved(false);
        setSbgMagReport("");
      } else if (action === "start") {
        setSbgMagMapping(true);
        setSbgMagComputed(false);
        setSbgMagSaved(false);
        setSbgMagReport("");
      } else if (action === "finish") {
        setSbgMagMapping(false);
        setSbgMagComputed(true);
        setSbgMagReport((j?.report ?? "").trim() || "No Quality/Confidence report found. Re-run FINISH after more yaw circles, or check vehicle for mag_calib_*.txt.");
      } else if (action === "save") {
        // Stay locked for this report until PREPARE/START (new session) or Sensors SBG On.
        setSbgMagSaved(true);
        if ((j?.report ?? "").trim()) setSbgMagReport(j!.report!.trim());
      }
    } catch (e) {
      appendLog(`[sbg mag ${action}] error: ${String(e)}\n\n`);
    } finally {
      setSbgBusy(null);
    }
  }

  async function fetchDockerStatus() {
    if (!currentTargetId) {
      setDockerRunning(null);
      return;
    }
    await fetchDockerStatusFor(currentTargetId);
  }

  async function fetchDockerStatusFor(
    targetId: string,
    opts?: { refreshList?: boolean }
  ): Promise<{ running: boolean | null; complete: boolean }> {
    try {
      const r = await apiFetch(`/api/docker/status`, undefined, targetId);
      const j = (await r.json()) as {
        running: boolean;
        stackRunning?: boolean;
        stackComplete?: boolean;
        rosbridgeRunning?: boolean;
        webVideoRunning?: boolean;
        containerName?: string;
      };
      const running = typeof j.stackRunning === "boolean" ? j.stackRunning : !!j.running;
      const complete = typeof j.stackComplete === "boolean" ? j.stackComplete : running;
      setDockerRunningByTarget((prev) => ({ ...prev, [targetId]: running }));
      setDockerCompleteByTarget((prev) => ({ ...prev, [targetId]: complete }));
      if (targetId === currentTargetId) {
        setDockerRunning(running);
        if (j.containerName) setDetectedContainer(j.containerName);
      }
      if (opts?.refreshList !== false) void fetchContainerList();
      return { running, complete };
    } catch {
      setDockerRunningByTarget((prev) => ({ ...prev, [targetId]: null }));
      setDockerCompleteByTarget((prev) => ({ ...prev, [targetId]: false }));
      if (targetId === currentTargetId) setDockerRunning(null);
      if (opts?.refreshList !== false) void fetchContainerList();
      return { running: null, complete: false };
    }
  }

  async function startContainer(networkMode?: NetworkMode, targetId?: string) {
    const tid = targetId ?? currentTargetId;
    setBusy("/api/docker/start");
    try {
      const r = await apiFetch(
        `/api/docker/start`,
        {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({
            networkMode: networkMode ?? activeNetworkMode,
            foxglove: startWithFoxglove,
            sonarview: startWithSonarview,
            simBridge: startWithSimBridge,
          }),
        },
        tid
      );
      const j = (await r.json()) as {
        code?: number;
        stdout?: string;
        stderr?: string;
        containerName?: string;
        composeFiles?: string[];
        stackRunning?: boolean;
        stackComplete?: boolean;
        alreadyRunning?: boolean;
      };
      if (!r.ok || (typeof j.code === "number" && j.code !== 0)) {
        const errText = j.stderr ?? j.stdout ?? JSON.stringify(j);
        appendLog(
          `[docker] start failed (${networkModeLabel(networkMode ?? activeNetworkMode)})\n` +
            `${errText}\n\n`
        );
        if (tid) setDockerErrorByTarget((prev) => ({ ...prev, [tid]: errText }));
        return;
      }
      if (tid) setDockerErrorByTarget((prev) => ({ ...prev, [tid]: "" }));
      appendLog(
        j.alreadyRunning
          ? `[docker] stack already running — skipped recreate (${networkModeLabel(networkMode ?? activeNetworkMode)})\n\n`
          : `[docker] container started (${networkModeLabel(networkMode ?? activeNetworkMode)})\n\n`
      );
      if (j.containerName) setDetectedContainer(j.containerName);
      if (tid && typeof j.stackRunning === "boolean") {
        setDockerRunningByTarget((prev) => ({ ...prev, [tid]: j.stackRunning === true }));
        setDockerCompleteByTarget((prev) => ({
          ...prev,
          [tid]: j.stackComplete === true,
        }));
      }
      void fetchContainerList();
      if (tid) void fetchDockerStatusFor(tid, { refreshList: false });
      else void fetchDockerStatus();
    } catch (e) {
      appendLog(`[docker] start error: ${String(e)}\n\n`);
    } finally {
      setBusy(null);
    }
  }

  async function stopContainer(networkMode?: NetworkMode, targetId?: string) {
    const tid = targetId ?? currentTargetId;
    setBusy("/api/docker/stop");
    try {
      const r = await apiFetch(
        `/api/docker/stop`,
        {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ networkMode: networkMode ?? activeNetworkMode }),
        },
        tid
      );
      const j = (await r.json()) as { code?: number; stderr?: string; stdout?: string };
      if (!r.ok || (typeof j.code === "number" && j.code !== 0)) {
        appendLog(`[docker] stop failed\n${j.stderr ?? j.stdout ?? JSON.stringify(j)}\n\n`);
        return;
      }
      appendLog(`[docker] container stopped\n\n`);
      if (tid) setDockerErrorByTarget((prev) => ({ ...prev, [tid]: "" }));
      if (tid) await fetchDockerStatusFor(tid);
      else await fetchDockerStatus();
      fetchContainerList();
    } catch (e) {
      appendLog(`[docker] stop error: ${String(e)}\n\n`);
    } finally {
      setBusy(null);
    }
  }

  async function fetchContainerList() {
    try {
      const r = await apiFetch(`/api/docker/list`);
      const j = (await r.json()) as { containers: { name: string; image: string; status: string; id: string }[] };
      setAllContainers(j.containers ?? []);
    } catch {
      setAllContainers([]);
    }
  }

  async function killContainer(name: string) {
    setBusy(`/api/docker/kill/${name}`);
    try {
      await apiFetch(`/api/docker/kill`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ name }),
      });
      appendLog(`[docker] killed & removed: ${name}\n\n`);
      await fetchContainerList();
      await fetchDockerStatus();
    } catch (e) {
      appendLog(`[docker] kill error: ${String(e)}\n\n`);
    } finally {
      setBusy(null);
    }
  }

  async function fetchRosbagStatus() {
    setRosbagChecking(true);
    try {
      const r = await apiFetch(`/api/rosbag/status`);
      if (!r.ok) {
        setRosbagRecording(false);
        return;
      }
      const j = (await r.json()) as { recording: boolean; bagName?: string | null };
      setRosbagRecording(j.recording);
      if (j.recording) setRosbagSelecting(false);
    } catch (e) {
      setRosbagRecording(false);
    } finally {
      setRosbagChecking(false);
    }
  }

  async function fetchRosbagRuns() {
    setRosbagRunsLoading(true);
    try {
      const r = await apiFetch(`/api/rosbag/runs`);
      if (r.ok) {
        const j = (await r.json()) as { runs: string[]; notes?: Record<string, string> };
        setRosbagRuns(j.runs ?? []);
        setRosbagNotes(j.notes ?? {});
      }
    } catch {
      /* ignore */
    } finally {
      setRosbagRunsLoading(false);
    }
  }

  function openRosbagNoteEditor(run: string) {
    setRosbagEditRun(run);
    setRosbagEditDraft(rosbagNotes[run] ?? "");
  }

  async function saveRosbagNote() {
    const run = rosbagEditRun;
    if (!run) return;
    setRosbagNoteSaving(true);
    try {
      const r = await apiFetch(`/api/rosbag/runs/${encodeURIComponent(run)}/label`, {
        method: "PUT",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ note: rosbagEditDraft }),
      });
      if (r.ok) {
        setRosbagNotes((prev) => ({ ...prev, [run]: rosbagEditDraft }));
        setRosbagEditRun(null);
        appendLog(`[rosbag] saved label for ${run}\n\n`);
      } else {
        const j = (await r.json().catch(() => null)) as { stderr?: string } | null;
        appendLog(`[rosbag] failed to save label: ${j?.stderr ?? r.status}\n\n`);
      }
    } catch (e) {
      appendLog(`[rosbag] error saving label: ${String(e)}\n\n`);
    } finally {
      setRosbagNoteSaving(false);
    }
  }

  async function fetchRunMetadata(name: string) {
    setSelectedRun(name);
    setSelectedRunMetadata("");
    setMetadataLoading(true);
    try {
      const r = await apiFetch(`/api/rosbag/runs/${encodeURIComponent(name)}/metadata`);
      if (r.ok) {
        const j = (await r.json()) as { metadata: string };
        setSelectedRunMetadata(j.metadata);
      } else {
        setSelectedRunMetadata("metadata.yaml not found");
      }
    } catch {
      setSelectedRunMetadata("Failed to fetch metadata");
    } finally {
      setMetadataLoading(false);
    }
  }

  async function playRosbagRun(name: string) {
    setRosbagPlayRun(name);
    try {
      const r = await apiFetch(`/api/rosbag/runs/${encodeURIComponent(name)}/play`, { method: "POST" });
      const j = (await r.json().catch(() => null)) as { code?: number; stderr?: string } | null;
      if (!r.ok || j?.code !== 0) {
        appendLog(`[rosbag] play failed (${name}): ${j?.stderr ?? r.status}\n\n`);
        return;
      }
      appendLog(`[rosbag] playing ${name}\n\n`);
      setBagPlaybackRun(name);
      refreshRosGraphAfterBagPlay();
      window.setTimeout(() => void syncBagPlaybackFromServer(), 400);
    } catch (e) {
      appendLog(`[rosbag] play error (${name}): ${String(e)}\n\n`);
    } finally {
      setRosbagPlayRun(null);
    }
  }

  async function stopRosbagPlayback() {
    const stoppedRun = bagPlaybackRun;
    setRosbagStopBusy(true);
    try {
      const r = await apiFetch(`/api/rosbag/playback/stop`, { method: "POST" });
      const j = (await r.json().catch(() => null)) as { code?: number } | null;
      if (!r.ok || j?.code !== 0) {
        appendLog(`[rosbag] stop failed: ${r.status}\n\n`);
        return;
      }
      appendLog(`[rosbag] stopped ${stoppedRun ?? "playback"}\n\n`);
      setBagPlaybackRun(null);
      refreshRosGraphAfterBagPlay();
      await syncBagPlaybackFromServer();
    } catch (e) {
      appendLog(`[rosbag] stop error: ${String(e)}\n\n`);
    } finally {
      setRosbagStopBusy(false);
    }
  }

  async function deleteRosbagRun(name: string) {
    if (!confirm(`Delete ${name}? This cannot be undone.`)) return;
    try {
      const r = await apiFetch(`/api/rosbag/runs/${encodeURIComponent(name)}`, { method: "DELETE" });
      if (r.ok) {
        appendLog(`[rosbag] deleted ${name}\n\n`);
        if (selectedRun === name) {
          setSelectedRun(null);
          setSelectedRunMetadata("");
        }
        fetchRosbagRuns();
      } else {
        appendLog(`[rosbag] failed to delete ${name}\n\n`);
      }
    } catch (e) {
      appendLog(`[rosbag] error deleting ${name}: ${String(e)}\n\n`);
    }
  }

  async function startRosbag() {
    const selected = topics.filter((t) => rosbagChecked[t]);
    if (selected.length === 0) {
      appendLog("[rosbag] select at least one topic\n\n");
      return;
    }
    setBusy("/api/rosbag/start");
    try {
      const r = await apiFetch(`/api/rosbag/start`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ topics: selected }),
      });
      const j = (await r.json()) as { code: number; stdout?: string; stderr?: string; bagName?: string };
      if (j.code !== 0) {
        appendLog(`[rosbag] error: ${j.stderr ?? "unknown"}\n\n`);
        return;
      }
      setRosbagRecording(true);
      setRosbagSelecting(false);
      appendLog(`[rosbag] data collection started → ${j.bagName ?? "rosbags/"}\n\n`);
    } catch (e) {
      appendLog(`[rosbag] error: ${String(e)}\n\n`);
    } finally {
      setBusy(null);
    }
  }

  async function stopRosbag() {
    setBusy("/api/rosbag/stop");
    try {
      const r = await apiFetch(`/api/rosbag/stop`, { method: "POST" });
      const j = (await r.json()) as {
        code: number;
        stdout?: string;
        bagName?: string | null;
        recording?: boolean;
      };
      // Prefer server truth after stop; don't leave sticky "already running".
      const still = typeof j.recording === "boolean" ? j.recording : false;
      setRosbagRecording(still);
      setRosbagSelecting(false);
      if (still) {
        appendLog(
          `[rosbag] stop incomplete — still recording (${j.bagName ?? "run?"}): ${j.stdout ?? ""}\n\n`
        );
      } else {
        appendLog(`[rosbag] data collection stopped → ${j.bagName ?? "run?"}\n\n`);
      }
      fetchRosbagRuns();
      await fetchRosbagStatus();
    } catch (e) {
      appendLog(`[rosbag] error: ${String(e)}\n\n`);
      await fetchRosbagStatus();
    } finally {
      setBusy(null);
    }
  }

  useEffect(() => {
    const id = window.setInterval(async () => {
      try {
        const r = await apiFetch(`/api/status`);
        const j = (await r.json()) as {
          ok?: boolean;
          sshTcpMs?: number | null;
          rosbridgeTcpMs?: number | null;
          webVideoTcpMs?: number | null;
          foxgloveTcpMs?: number | null;
          sonarlinkTcpMs?: number | null;
        };
        if (typeof j.ok === "boolean") {
          setStatus({
            ok: j.ok,
            sshTcpMs: j.sshTcpMs ?? null,
            rosbridgeTcpMs: j.rosbridgeTcpMs ?? null,
            webVideoTcpMs: j.webVideoTcpMs ?? null,
            foxgloveTcpMs: j.foxgloveTcpMs ?? null,
            sonarlinkTcpMs: j.sonarlinkTcpMs ?? null,
          });
        }
      } catch {
        setStatus(null);
      }
    }, 2000);
    return () => {
      window.clearInterval(id);
      stopEcho();
      stopPlot();
      stopCamera();
      stopModemEchos();
      stopMros();
      closeTeleRosQuietly();
    };
  }, [apiFetch, closeTeleRosQuietly]);

  // When switching the active vehicle dashboard tab, disconnect live streams so the UI
  // can't show data from the previously selected vehicle.
  // Important: do NOT tear down on the first null→id open — child panels already connect
  // rosbridge in the same commit, and a close here caused instant error/closed log spam.
  const prevDashboardTargetRef = useRef<string | null>(null);
  useEffect(() => {
    const prev = prevDashboardTargetRef.current;
    prevDashboardTargetRef.current = currentTargetId;
    if (prev == null || prev === currentTargetId) return;
    stopEcho();
    stopPlot();
    stopCamera();
    stopModemEchos();
    stopMros();
    closeTeleRosQuietly();
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [currentTargetId, closeTeleRosQuietly]);

  function removeConnectedVehicle(targetId: string) {
    const cur = connectedVehiclesRef.current;
    const entry = cur.find((x) => x.targetId === targetId) ?? null;
    if (!entry) return;

    // Remove from client-side list and close any dashboard tab for it.
    setConnectedVehicles((prev) => prev.filter((x) => x.targetId !== targetId));
    setOpenDashboards((prev) => prev.filter((id) => id !== targetId));
    setActiveDashboardTargetId((curTid) => {
      if (curTid !== targetId) return curTid;
      const next = connectedVehiclesRef.current.find((x) => x.targetId !== targetId);
      return next?.targetId ?? null;
    });

    // Tell backend to delete the session (best-effort).
    void apiFetch(`/api/disconnect`, { method: "POST" }, targetId).catch(() => null);

    // If this was active, clean up dashboard resources and reflect disconnected state.
    if (activeDashboardTargetId === targetId) {
      stopEcho();
      stopPlot();
      stopCamera();
      stopModemEchos();
      stopMros();
      setConnected(false);
      setConnectedLabel("not connected");
    }

    delete dropFailCountRef.current[targetId];
    setVehicleNet((prev) => {
      const next = { ...prev };
      delete next[targetId];
      return next;
    });
  }

  // Auto-prune vehicles that drop off the network.
  useEffect(() => {
    const intervalMs = 4000;
    const maxConsecutiveFails = 3;
    let cancelled = false;

    const tick = async () => {
      const list = connectedVehiclesRef.current;
      if (list.length === 0) return;
      await Promise.allSettled(
        list.map(async (v) => {
          if (v.targetId === DEMO_TARGET_ID) return;
          try {
            const r = await fetch(`${httpBase}/api/status`, { headers: { "x-target-id": v.targetId } });
            const j = (await r.json().catch(() => null)) as
              | null
              | { ok?: boolean; sshTcpMs?: number | null; rosbridgeTcpMs?: number | null };
            const ok = !!j?.ok;
            setVehicleNet((prev) => ({
              ...prev,
              [v.targetId]: {
                ok,
                sshTcpMs: typeof j?.sshTcpMs === "number" ? j!.sshTcpMs! : null,
                rosbridgeTcpMs: typeof j?.rosbridgeTcpMs === "number" ? j!.rosbridgeTcpMs! : null,
                updatedAtMs: Date.now(),
              },
            }));
            const curFails = dropFailCountRef.current[v.targetId] ?? 0;
            dropFailCountRef.current[v.targetId] = ok ? 0 : curFails + 1;
            if (!ok && (dropFailCountRef.current[v.targetId] ?? 0) >= maxConsecutiveFails && !cancelled) {
              removeConnectedVehicle(v.targetId);
            }
          } catch {
            const curFails = dropFailCountRef.current[v.targetId] ?? 0;
            dropFailCountRef.current[v.targetId] = curFails + 1;
            if ((dropFailCountRef.current[v.targetId] ?? 0) >= maxConsecutiveFails && !cancelled) {
              removeConnectedVehicle(v.targetId);
            }
          }
        })
      );
    };

    const id = window.setInterval(() => {
      void tick();
    }, intervalMs);

    return () => {
      cancelled = true;
      window.clearInterval(id);
    };
  }, [httpBase]);

  useEffect(() => {
    if (page === "gui" && topTab === 0 && rightTab === 3) {
      fetchRosbagStatus();
      fetchRosbagRuns();
      setSelectedRun(null);
      setSelectedRunMetadata("");
    }
    if (page === "gui" && topTab === 0 && rightTab === 4) {
      void refreshTopics({ logErrors: false });
    }
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [page, topTab, rightTab]);

  // Devices / Symlink / Sensors: poll like Topics·Nodes (vehicle agent :9123 — cheap).
  useEffect(() => {
    if (page !== "gui" || topTab !== 0 || !currentTargetId) return;
    const pollUsb = leftTab === 0;
    const pollUdev = leftTab === 1 || leftTab === 2;
    if (!pollUsb && !pollUdev) return;

    const tick = () => {
      if (pollUsb) {
        void fetchUsbDevicesQuiet();
        void fetchEthernetDevicesQuiet();
      }
      if (pollUdev) {
        void fetchUdevMap();
        // SS450 unlock on Sensors tab depends on ethernet ACTIVE.
        if (leftTab === 2) void fetchEthernetDevicesQuiet();
      }
    };
    tick();
    const id = window.setInterval(tick, 5000);
    return () => window.clearInterval(id);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [page, topTab, leftTab, currentTargetId]);

  useEffect(() => {
    if (page !== "gui" || topTab !== 0 || rightTab !== 2 || sensorConfigTab !== 2) return;
    void fetchGsModemStatus();
    const id = window.setInterval(() => void fetchGsModemStatus(), 3000);
    return () => window.clearInterval(id);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [page, topTab, rightTab, sensorConfigTab]);

  useEffect(() => {
    if (page !== "gui" || topTab !== 0) return;
    void fetchSensorStatus();
    const id = window.setInterval(() => {
      void fetchSensorStatus();
    }, 5000);
    return () => window.clearInterval(id);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [page, topTab, currentTargetId]);

  useEffect(() => {
    if (page !== "gui" || topTab !== 0 || (leftTab !== 2 && leftTab !== 4 && leftTab !== 5)) return;
    void refreshRosGraph();
    const id = window.setInterval(() => {
      void refreshRosGraph();
    }, 5000);
    return () => window.clearInterval(id);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [page, topTab, leftTab, currentTargetId]);

  const webVideoReachable = status?.webVideoTcpMs !== null && status?.webVideoTcpMs !== undefined;
  const foxgloveReachable = status?.foxgloveTcpMs !== null && status?.foxgloveTcpMs !== undefined;
  const sonarlinkReachable = status?.sonarlinkTcpMs !== null && status?.sonarlinkTcpMs !== undefined;

  const CAM_FEED_SETTLE_MS = 2000;

  function armCamFeedSettle(
    wantFeed: boolean,
    timerRef: { current: number | null },
    setLoading: (v: boolean) => void,
    setReady: (v: boolean) => void,
    setHasFrame: (v: boolean) => void,
    setAttachKey: (fn: (n: number) => number) => void
  ) {
    if (timerRef.current != null) {
      window.clearTimeout(timerRef.current);
      timerRef.current = null;
    }
    setReady(false);
    setHasFrame(false);
    if (wantFeed) {
      setLoading(true);
      timerRef.current = window.setTimeout(() => {
        timerRef.current = null;
        setAttachKey((n) => n + 1);
        setReady(true);
        setLoading(false);
      }, CAM_FEED_SETTLE_MS);
    } else {
      setLoading(false);
    }
  }

  useEffect(() => {
    armCamFeedSettle(
      frontCamWantFeed,
      frontCamLoadTimerRef,
      setFrontCamLoadingFeed,
      setFrontCamFeedReady,
      setFrontCamHasFrame,
      setFrontCamAttachKey
    );
    return () => {
      if (frontCamLoadTimerRef.current != null) {
        window.clearTimeout(frontCamLoadTimerRef.current);
        frontCamLoadTimerRef.current = null;
      }
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [frontCamWantFeed]);

  useEffect(() => {
    armCamFeedSettle(
      bottomCamWantFeed,
      bottomCamLoadTimerRef,
      setBottomCamLoadingFeed,
      setBottomCamFeedReady,
      setBottomCamHasFrame,
      setBottomCamAttachKey
    );
    return () => {
      if (bottomCamLoadTimerRef.current != null) {
        window.clearTimeout(bottomCamLoadTimerRef.current);
        bottomCamLoadTimerRef.current = null;
      }
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [bottomCamWantFeed]);

  // Bind MJPEG URLs only while the pane is actually showing the stream
  // (Sensors On + settle done). Clearing on Off drops the proxy client so
  // web_video_server can release its ROS subscription.
  useEffect(() => {
    if (!currentTargetId || !webVideoReachable) {
      setFrontCamUrl("");
      setBottomCamUrl("");
      setFrontCamHasFrame(false);
      setBottomCamHasFrame(false);
      return;
    }
    setFrontCamErr("");
    setBottomCamErr("");

    const frontLive = frontCamWantFeed && frontCamFeedReady;
    const bottomLive = bottomCamWantFeed && bottomCamFeedReady;

    if (frontLive) {
      const nextFront = mjpegStreamUrl(FRONT_CAM_TOPIC, camStreamEpoch);
      setFrontCamUrl((prev) => {
        if (prev !== nextFront) setFrontCamHasFrame(false);
        return nextFront;
      });
    } else {
      setFrontCamUrl("");
      setFrontCamHasFrame(false);
    }

    if (bottomLive) {
      const nextBottom = mjpegStreamUrl(BOTTOM_CAM_TOPIC, camStreamEpoch);
      setBottomCamUrl((prev) => {
        if (prev !== nextBottom) setBottomCamHasFrame(false);
        return nextBottom;
      });
    } else {
      setBottomCamUrl("");
      setBottomCamHasFrame(false);
    }
  }, [
    webVideoReachable,
    currentTargetId,
    httpBase,
    camStreamEpoch,
    frontCamWantFeed,
    bottomCamWantFeed,
    frontCamFeedReady,
    bottomCamFeedReady,
  ]);

  // Tie feed panes to verified process status:
  // - green after refresh/poll → start feed (wantFeed true)
  // - turns red (crash / Off confirmed) → stop feed
  // Off click still clears wantFeed immediately while the dot catches up.
  useEffect(() => {
    if (sensorRunning.frontcam) {
      setFrontCamWantFeed(true);
    } else if (frontCamWasRunningRef.current) {
      setFrontCamWantFeed(false);
      setFrontCamHasFrame(false);
      setFrontCamPublishing(false);
      setFrontCamUrl("");
      setCamStreamEpoch((n) => n + 1);
    } else {
      setFrontCamHasFrame(false);
    }
    frontCamWasRunningRef.current = !!sensorRunning.frontcam;
  }, [sensorRunning.frontcam]);
  useEffect(() => {
    if (sensorRunning.bottomcam) {
      setBottomCamWantFeed(true);
    } else if (bottomCamWasRunningRef.current) {
      setBottomCamWantFeed(false);
      setBottomCamHasFrame(false);
      setBottomCamPublishing(false);
      setBottomCamUrl("");
      setCamStreamEpoch((n) => n + 1);
    } else {
      setBottomCamHasFrame(false);
    }
    bottomCamWasRunningRef.current = !!sensorRunning.bottomcam;
  }, [sensorRunning.bottomcam]);

  const frontCamWantFeedRef = useRef(false);
  const bottomCamWantFeedRef = useRef(false);
  useEffect(() => {
    frontCamWantFeedRef.current = frontCamWantFeed;
  }, [frontCamWantFeed]);
  useEffect(() => {
    bottomCamWantFeedRef.current = bottomCamWantFeed;
  }, [bottomCamWantFeed]);

  // Diagnose missing feeds: is the ROS image topic actually publishing?
  // During On→first-frame startup, do NOT show "No publishers" (topic probe lags DDS).
  useEffect(() => {
    if (!currentTargetId || !webVideoReachable || page !== "gui" || topTab !== 0) {
      setFrontCamPublishing(false);
      setBottomCamPublishing(false);
      return;
    }
    let cancelled = false;
    const missRef = { front: 0, bottom: 0 };
    const prevLiveRef = { front: false, bottom: false };
    const check = async (
      topic: string,
      which: "front" | "bottom",
      setErr: (updater: string | ((prev: string) => string)) => void,
      setPublishing: (v: boolean) => void,
      wantFeedRef: { current: boolean }
    ) => {
      try {
        let live: boolean | null = null;
        const ros = getTeleRos();
        if (ros && (ros.isConnected || rosbridgeReachable)) {
          try {
            live = await topicHasPublishersViaRosapi(ros, topic);
          } catch {
            live = null; // fall back to SSH
          }
        }
        if (live === null) {
          const r = await apiFetch(
            `/api/camera/topic_status?topic=${encodeURIComponent(topic)}`,
            undefined,
            currentTargetId
          );
          const j = (await r.json()) as { publishing?: boolean };
          live = !!j.publishing;
        }
        if (cancelled) return;
        if (live) {
          missRef[which] = 0;
          setPublishing(true);
          prevLiveRef[which] = true;
          setErr((prev) =>
            prev.startsWith("No publishers") || prev.startsWith("Stream failed") ? "" : prev
          );
        } else {
          missRef[which] += 1;
          if (missRef[which] >= 2) {
            setPublishing(false);
            prevLiveRef[which] = false;
            // Cam just turned On: process green / stream connecting, but DDS may not
            // report publishers yet — keep "Starting…" instead of a false yellow alarm.
            if (wantFeedRef.current) {
              setErr((prev) => (prev.startsWith("No publishers") ? "" : prev));
              return;
            }
            setErr(`No publishers on ${topic} — turn On in Sensors, check device + udev`);
          }
        }
      } catch {
        /* ignore probe errors */
      }
    };
    const tick = () => {
      void check(FRONT_CAM_TOPIC, "front", setFrontCamErr, setFrontCamPublishing, frontCamWantFeedRef);
      void check(BOTTOM_CAM_TOPIC, "bottom", setBottomCamErr, setBottomCamPublishing, bottomCamWantFeedRef);
    };
    tick();
    const id = window.setInterval(tick, 4000);
    return () => {
      cancelled = true;
      window.clearInterval(id);
    };
  }, [currentTargetId, webVideoReachable, page, topTab, apiFetch, getTeleRos, rosbridgeReachable]);

  // Landing page (multi-vessel + SSH/Docker)
  if (page === "landing") {
    const renderDockerDetails = (
      auvDir: string,
      opts: {
        targetId: string;
        networkMode: NetworkMode;
        onStart: () => void;
        onStop: () => void;
        onRefresh: () => void;
      }
    ) => {
      const op = dockerOp[opts.targetId] ?? null;
      const overrideFile = composeOverrideFilename(opts.networkMode);
      const vehicleRunning = dockerRunningByTarget[opts.targetId];
      const vehicleComplete = dockerCompleteByTarget[opts.targetId] === true;
      const vehicleError = dockerErrorByTarget[opts.targetId];
      return (
        <Box sx={{ display: "flex", flexDirection: "column", gap: 2, mt: 1 }}>
          <Typography variant="body2" sx={{ opacity: 0.7 }}>
            Compose: <code>{auvDir}/.devcontainer/docker-compose.yml</code> +{" "}
            <code>{overrideFile}</code>
            {!vehicleComplete && startWithSonarview ? (
              <>
                {" "}
                + <code>docker-compose.sonarview.yml</code>
              </>
            ) : null}
          </Typography>

          {vehicleRunning === null && !vehicleComplete ? (
            <Alert severity="info">Checking Docker stack…</Alert>
          ) : null}

          {!vehicleComplete && vehicleRunning !== null ? (
            <Box
              sx={{
                display: "flex",
                flexDirection: "column",
                gap: 0.15,
                px: 1.25,
                py: 1,
                border: 1,
                borderColor: "divider",
                borderRadius: 1,
                bgcolor: "action.hover",
              }}
            >
              <Typography variant="caption" sx={{ fontWeight: 700, letterSpacing: 0.4, mb: 0.5 }}>
                Containers to start
              </Typography>
              {(
                [
                  ["auv", "Main vehicle ROS"],
                  ["rosbridge", "GUI live ROS (9090)"],
                  ["web_video_server", "Camera MJPEG (8080)"],
                  ["vehicle_agent", "GUI sensor helper (9123)"],
                ] as const
              ).map(([name, blurb]) => (
                <FormControlLabel
                  key={name}
                  disabled
                  control={
                    <Checkbox
                      size="small"
                      checked
                      color="success"
                      sx={{
                        color: "success.main",
                        "&.Mui-checked": { color: "success.main" },
                        "&.Mui-disabled": { color: "success.main" },
                      }}
                    />
                  }
                  label={
                    <Typography variant="body2">
                      <Box component="span" sx={{ fontWeight: 600 }}>
                        {name}
                      </Box>
                      <Box component="span" sx={{ opacity: 0.65 }}>
                        {" "}
                        — {blurb} (always)
                      </Box>
                    </Typography>
                  }
                />
              ))}
              <FormControlLabel
                control={
                  <Checkbox
                    size="small"
                    color="success"
                    checked={startWithFoxglove}
                    onChange={(_, v) => setStartWithFoxglove(v)}
                    disabled={op === "starting" || op === "stopping"}
                    sx={{
                      color: "success.main",
                      "&.Mui-checked": { color: "success.main" },
                    }}
                  />
                }
                label={
                  <Typography variant="body2">
                    <Box component="span" sx={{ fontWeight: 600 }}>
                      foxglove_bridge
                    </Box>
                    <Box component="span" sx={{ opacity: 0.65 }}>
                      {" "}
                      — Foxglove Studio (8765) (optional)
                    </Box>
                  </Typography>
                }
              />
              <FormControlLabel
                control={
                  <Checkbox
                    size="small"
                    color="success"
                    checked={startWithSonarview}
                    onChange={(_, v) => setStartWithSonarview(v)}
                    disabled={op === "starting" || op === "stopping"}
                    sx={{
                      color: "success.main",
                      "&.Mui-checked": { color: "success.main" },
                    }}
                  />
                }
                label={
                  <Typography variant="body2">
                    <Box component="span" sx={{ fontWeight: 600 }}>
                      sonarview
                    </Box>
                    <Box component="span" sx={{ opacity: 0.65 }}>
                      {" "}
                      — SonarLink / SonarView (optional)
                    </Box>
                  </Typography>
                }
              />
              <FormControlLabel
                control={
                  <Checkbox
                    size="small"
                    color="success"
                    checked={startWithSimBridge}
                    onChange={(_, v) => setStartWithSimBridge(v)}
                    disabled={op === "starting" || op === "stopping"}
                    sx={{
                      color: "success.main",
                      "&.Mui-checked": { color: "success.main" },
                    }}
                  />
                }
                label={
                  <Typography variant="body2">
                    <Box component="span" sx={{ fontWeight: 600 }}>
                      sim_bridge
                    </Box>
                    <Box component="span" sx={{ opacity: 0.65 }}>
                      {" "}
                      — Simulator topics, thruster_cmd → /timi_01/actuator_cmd (optional)
                    </Box>
                  </Typography>
                }
              />
            </Box>
          ) : null}

          <Box sx={{ display: "flex", gap: 1, alignItems: "center", flexWrap: "wrap" }}>
            <Button
              variant="contained"
              color="success"
              disabled={!!busy || op === "starting" || op === "stopping" || vehicleComplete}
              onClick={opts.onStart}
            >
              {op === "starting" ? "Starting..." : "Start Container"}
            </Button>
            <Button
              variant="contained"
              color="error"
              disabled={!!busy || op === "starting" || op === "stopping" || vehicleRunning !== true}
              onClick={opts.onStop}
            >
              {op === "stopping" ? "Stopping..." : "Stop Container"}
            </Button>
            <Button variant="outlined" disabled={!!busy || op === "refreshing"} onClick={opts.onRefresh}>
              {op === "refreshing" ? "Refreshing..." : "Refresh"}
            </Button>
          </Box>
          {op === "stopping" && <Alert severity="info">Stopping container… refreshing status.</Alert>}
          {!!vehicleError && (
            <Alert severity="error" sx={{ whiteSpace: "pre-wrap", fontFamily: "monospace", fontSize: 12 }}>
              {vehicleError}
            </Alert>
          )}
          {vehicleComplete && (
            <Alert severity="success">
              Core compose stack is running (auv + rosbridge + web_video + vehicle_agent).
            </Alert>
          )}
          {vehicleRunning === true && !vehicleComplete && (
            <Alert severity="warning">
              Some containers are running, but the core stack is not fully up yet (need auv + rosbridge +
              web_video_server + vehicle_agent). Stop or Start again after pulling latest compose/image.
            </Alert>
          )}
          {vehicleRunning === false && <Alert severity="info">Compose stack is not running.</Alert>}
          {vehicleRunning === null && <Alert severity="info">Docker status unknown. Click Refresh.</Alert>}

          <Divider sx={{ my: 0.5 }} />

          <Typography variant="subtitle1">All Running Containers</Typography>
          {allContainers.length === 0 ? (
            <Typography variant="body2" sx={{ opacity: 0.6 }}>
              No running containers found.
            </Typography>
          ) : (
            (() => {
              const { runtime, bridges, other } = classifyDockerContainers(allContainers);
              const renderGroup = (
                title: string,
                subtitle: string,
                items: { c: DockerContainerInfo; blurb: string }[]
              ) =>
                items.length === 0 ? null : (
                  <Box key={title} sx={{ display: "flex", flexDirection: "column", gap: 1 }}>
                    <Box>
                      <Typography variant="subtitle2" sx={{ fontWeight: 700 }}>
                        {title}
                      </Typography>
                      <Typography variant="caption" sx={{ opacity: 0.65, display: "block" }}>
                        {subtitle}
                      </Typography>
                    </Box>
                    <Box
                      sx={{
                        display: "flex",
                        flexDirection: "row",
                        flexWrap: "wrap",
                        gap: 1,
                        alignItems: "stretch",
                      }}
                    >
                      {items.map(({ c, blurb }) => (
                        <Paper
                          key={c.id}
                          variant="outlined"
                          sx={{
                            p: 1.25,
                            flex: "1 1 220px",
                            minWidth: 200,
                            maxWidth: 360,
                            display: "flex",
                            flexDirection: "column",
                            gap: 0.5,
                          }}
                        >
                          <Typography
                            variant="subtitle2"
                            sx={{
                              fontFamily: "monospace",
                              fontSize: 13,
                              wordBreak: "break-all",
                              color: "warning.main",
                            }}
                          >
                            {c.name}
                          </Typography>
                          <Typography variant="body2" sx={{ color: "info.light", fontSize: 12, lineHeight: 1.35 }}>
                            {blurb}
                          </Typography>
                          <Typography
                            variant="body2"
                            sx={{ opacity: 0.65, fontFamily: "monospace", fontSize: 11, wordBreak: "break-all" }}
                          >
                            {c.image}
                          </Typography>
                          <Typography variant="body2" sx={{ opacity: 0.65, fontSize: 11 }}>
                            {c.status}
                          </Typography>
                        </Paper>
                      ))}
                    </Box>
                  </Box>
                );
              return (
                <Box sx={{ display: "flex", flexDirection: "column", gap: 2 }}>
                  {renderGroup(
                    "1. Vehicle runtime",
                    "Where the robot stack actually runs",
                    runtime
                  )}
                  {renderGroup(
                    "2. Operator bridges",
                    "Sidecars that connect the vehicle to the GUI and tools",
                    bridges
                  )}
                  {renderGroup("Other", "Containers not part of the AUV compose stack", other)}
                </Box>
              );
            })()
          )}
        </Box>
      );
    };

    return (
      <Box sx={{ height: "100vh", display: "flex", flexDirection: "column" }}>
        {apiFetch ? <GroundStationSetupOverlay apiFetch={apiFetch} /> : null}
        {apiFetch ? <AppUpdateBanner apiFetch={apiFetch} /> : null}
        <AppBar position="static" sx={{ backgroundColor: "#1565c0" }}>
          <Toolbar
            variant="dense"
            sx={{
              position: "relative",
              justifyContent: "center",
              minHeight: 40,
              py: 0,
              px: 2,
            }}
          >
            <Typography variant="subtitle1" sx={{ fontWeight: 800, letterSpacing: 0.6 }}>
              Marine Autonomous Vehicles Laboratory GUI
            </Typography>
            {appVersion ? (
              <Typography
                variant="caption"
                sx={{
                  position: "absolute",
                  right: 16,
                  top: "50%",
                  transform: "translateY(-50%)",
                  fontWeight: 700,
                  letterSpacing: 0.4,
                  opacity: 0.95,
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, monospace",
                }}
              >
                v{appVersion}
              </Typography>
            ) : null}
          </Toolbar>
        </AppBar>

        <Landing
          auv={auvProfile}
          asv={asvProfile}
          busy={!!busy}
          auvErrorText={auvConnectErr}
          asvErrorText={asvConnectErr}
          onChange={(vessel, next) => {
            if (vessel === "AUV") {
              setAuvProfile(next);
              setAuvConnectErr(null);
            } else {
              setAsvProfile(next);
              setAsvConnectErr(null);
            }
          }}
          onConnect={(vessel) => {
            setActiveVessel(vessel);
            void connect(vessel === "AUV" ? auvProfile : asvProfile, vessel);
          }}
          rightPane={
            <Paper
              variant="outlined"
              sx={{
                p: 2.5,
                backgroundColor: "rgba(21, 101, 192, 0.03)",
                borderColor: "rgba(21, 101, 192, 0.35)",
              }}
            >
              <Typography variant="h6" sx={{ mb: 1, fontWeight: 800, textTransform: "uppercase", letterSpacing: 0.6 }}>
                Connected vehicles
              </Typography>
              {connectedVehicles.length === 0 ? (
                <Typography variant="body2" sx={{ opacity: 0.7 }}>
                  No vehicles connected yet.
                </Typography>
              ) : (
                <Box sx={{ display: "flex", flexDirection: "column", gap: 1 }}>
                  {connectedVehicles.map((e) => {
                    const isActive = e.targetId === activeDashboardTargetId;
                    const net = vehicleNet[e.targetId] ?? null;
                    const pingMs = typeof net?.sshTcpMs === "number" ? net!.sshTcpMs : null;
                    const cardCollapsed = !!vehicleCardCollapsed[e.targetId];
                    const bars = (() => {
                      if (!net?.ok) return 0;
                      if (pingMs === null) return 1;
                      if (pingMs < 80) return 4;
                      if (pingMs < 150) return 3;
                      if (pingMs < 250) return 2;
                      return 1;
                    })();
                    return (
                      <Paper
                        key={e.id}
                        variant="outlined"
                        sx={{
                          p: 1.5,
                          borderColor: "rgba(245, 214, 0, 0.55)",
                          borderWidth: 1.5,
                        }}
                      >
                        <Box
                          sx={{
                            display: "flex",
                            alignItems: "center",
                            justifyContent: "space-between",
                            gap: 1,
                            p: 1,
                            borderRadius: 1,
                            // Always highlight connected vehicles; use border to hint which one is active.
                            backgroundColor: "rgba(245, 214, 0, 0.95)",
                            border: isActive ? "2px solid rgba(0,0,0,0.55)" : "1px solid rgba(0,0,0,0.25)",
                          }}
                        >
                          <Box sx={{ minWidth: 0 }}>
                            <Typography
                              variant="subtitle2"
                              sx={{
                                fontFamily: "monospace",
                                color: "rgba(0,0,0,0.92)",
                              }}
                            >
                              <Box component="span" sx={{ fontWeight: 800 }}>
                                {e.vessel}
                              </Box>{" "}
                              — {e.profile.user}@{e.profile.host}:{e.profile.port}
                            </Typography>
                            <Typography
                              variant="body2"
                              sx={{
                                opacity: 0.9,
                                fontFamily: "monospace",
                                color: "rgba(0,0,0,0.85)",
                              }}
                            >
                              dir: {e.profile.auvDir}
                            </Typography>
                          </Box>
                          <Box sx={{ display: "flex", alignItems: "center", gap: 0.75, flexShrink: 0 }}>
                            {e.vessel === "AUV" && (
                              (e.profile.networkMode ?? DEFAULT_NETWORK_MODE) === "wifi" ? (
                                <WifiIcon sx={{ fontSize: 34, color: "rgba(0,0,0,0.75)" }} />
                              ) : (
                                <LanIcon sx={{ fontSize: 34, color: "rgba(0,0,0,0.75)" }} />
                              )
                            )}
                            <Chip
                              size="small"
                              variant="outlined"
                              label={
                                <Box sx={{ display: "flex", alignItems: "center", gap: 1 }}>
                                  <Box sx={{ display: "flex", alignItems: "flex-end", gap: 0.35 }}>
                                    {[1, 2, 3, 4].map((i) => (
                                      <Box
                                        key={i}
                                        sx={{
                                          width: 4,
                                          height: 4 + i * 3,
                                          borderRadius: 0.5,
                                          backgroundColor:
                                            i <= bars ? "rgba(0,0,0,0.92)" : "rgba(0,0,0,0.25)",
                                        }}
                                      />
                                    ))}
                                  </Box>
                                  <Typography
                                    variant="caption"
                                    sx={{ fontFamily: "monospace", color: "rgba(0,0,0,0.92)", fontSize: 13 }}
                                  >
                                    {pingMs === null ? "— ms" : `${pingMs} ms`}
                                  </Typography>
                                </Box>
                              }
                              sx={{ color: "rgba(0,0,0,0.92)" }}
                            />
                            <Tooltip
                              title={
                                e.targetId === DEMO_TARGET_ID
                                  ? "Power off is not available in demo"
                                  : "Power off vehicle"
                              }
                            >
                              <span>
                                <IconButton
                                  size="small"
                                  aria-label="Power off vehicle"
                                  disabled={
                                    e.targetId === DEMO_TARGET_ID || !!busy || powerOffBusyId != null
                                  }
                                  onClick={() => {
                                    if (e.targetId === DEMO_TARGET_ID) return;
                                    setPowerOffErrorByTarget((prev) => ({ ...prev, [e.targetId]: "" }));
                                    setPowerOffLabel(`${e.profile.user}@${e.profile.host}`);
                                    setPowerOffTargetId(e.targetId);
                                  }}
                                  sx={{
                                    color: "#fff",
                                    bgcolor: "#d32f2f",
                                    width: 36,
                                    height: 36,
                                    "&:hover": { bgcolor: "#b71c1c" },
                                    "&.Mui-disabled": {
                                      bgcolor: "rgba(211,47,47,0.35)",
                                      color: "rgba(255,255,255,0.75)",
                                    },
                                  }}
                                >
                                  {powerOffBusyId === e.targetId ? (
                                    <CircularProgress size={16} sx={{ color: "#fff" }} />
                                  ) : (
                                    <PowerSettingsNewIcon fontSize="small" />
                                  )}
                                </IconButton>
                              </span>
                            </Tooltip>
                            <IconButton
                              size="small"
                              aria-label={cardCollapsed ? "Expand vehicle details" : "Collapse vehicle details"}
                              title={cardCollapsed ? "Expand" : "Collapse"}
                              onClick={() =>
                                setVehicleCardCollapsed((prev) => ({
                                  ...prev,
                                  [e.targetId]: !prev[e.targetId],
                                }))
                              }
                              sx={{ color: "rgba(0,0,0,0.8)" }}
                            >
                              {cardCollapsed ? <ExpandMoreIcon /> : <ExpandLessIcon />}
                            </IconButton>
                          </Box>
                        </Box>

                        {powerOffErrorByTarget[e.targetId] ? (
                          <Alert severity="error" sx={{ mt: 1 }}>
                            {powerOffErrorByTarget[e.targetId]}
                          </Alert>
                        ) : null}

                        <Collapse in={!cardCollapsed} timeout="auto" unmountOnExit>
                          <Box sx={{ display: "flex", gap: 1, mt: 1, flexWrap: "wrap" }}>
                            <Button
                              size="small"
                              variant="outlined"
                              disabled={!!busy}
                              onClick={() => {
                                void (async () => {
                                  setActiveDashboardTargetId(e.targetId);
                                  setOpenDashboards((prev) =>
                                    prev.includes(e.targetId) ? prev : [e.targetId, ...prev]
                                  );
                                  setPage("gui");
                                })();
                              }}
                            >
                              Dashboard
                            </Button>
                            <Button
                              size="small"
                              variant="outlined"
                              color="error"
                              disabled={!!busy || powerOffBusyId === e.targetId}
                              onClick={() => {
                                const tid = e.targetId;
                                setConnectedVehicles((prev) => prev.filter((x) => x.id !== e.id));
                                setOpenDashboards((prev) => prev.filter((id) => id !== tid));
                                setActiveDashboardTargetId((cur) => {
                                  if (cur !== tid) return cur;
                                  // Switch to another connected vehicle if available.
                                  const next = connectedVehicles.find((x) => x.targetId !== tid);
                                  return next?.targetId ?? null;
                                });
                                // Tell backend to delete the session.
                                void apiFetch(`/api/disconnect`, { method: "POST" }, tid).catch(() => null);
                                // If this is currently active, mark disconnected in UI.
                                if (isActive) {
                                  stopEcho();
                                  stopPlot();
                                  stopCamera();
                                  stopModemEchos();
                                  stopMros();
                                  setConnected(false);
                                  setConnectedLabel("not connected");
                                }
                              }}
                            >
                              Disconnect
                            </Button>
                          </Box>

                          <Box sx={{ mt: 1 }}>
                            {renderDockerDetails(e.profile.auvDir, {
                              targetId: e.targetId,
                              networkMode: e.profile.networkMode ?? DEFAULT_NETWORK_MODE,
                              onStart: () => {
                                void (async () => {
                                  const mode = e.profile.networkMode ?? DEFAULT_NETWORK_MODE;
                                  const tid = e.targetId;
                                  setActiveDashboardTargetId(tid);
                                  setDockerOp((prev) => ({ ...prev, [tid]: "starting" }));
                                  try {
                                    const r = await apiFetch(
                                      `/api/docker/start`,
                                      {
                                        method: "POST",
                                        headers: { "Content-Type": "application/json" },
                                        body: JSON.stringify({
                                          networkMode: mode,
                                          foxglove: startWithFoxglove,
                                          sonarview: startWithSonarview,
                                          simBridge: startWithSimBridge,
                                        }),
                                      },
                                      tid
                                    );
                                    const j = (await r.json()) as {
                                      code?: number;
                                      stderr?: string;
                                      stdout?: string;
                                      stackRunning?: boolean;
                                      stackComplete?: boolean;
                                      containerName?: string;
                                      alreadyRunning?: boolean;
                                    };
                                    if (!r.ok || (typeof j.code === "number" && j.code !== 0)) {
                                      const errText = j.stderr ?? j.stdout ?? JSON.stringify(j);
                                      setDockerErrorByTarget((prev) => ({ ...prev, [tid]: errText }));
                                      appendLog(
                                        `[docker] start failed (${networkModeLabel(mode)})\n` +
                                          `${errText}\n\n`
                                      );
                                    } else {
                                      setDockerErrorByTarget((prev) => ({ ...prev, [tid]: "" }));
                                      appendLog(
                                        j.alreadyRunning
                                          ? `[docker] stack already running — skipped recreate (${networkModeLabel(mode)})\n\n`
                                          : `[docker] container started (${networkModeLabel(mode)})\n\n`
                                      );
                                      // Apply start response immediately — don't wait on a second status round-trip.
                                      if (typeof j.stackRunning === "boolean") {
                                        setDockerRunningByTarget((prev) => ({
                                          ...prev,
                                          [tid]: j.stackRunning === true,
                                        }));
                                      }
                                      if (typeof j.stackComplete === "boolean") {
                                        setDockerCompleteByTarget((prev) => ({
                                          ...prev,
                                          [tid]: j.stackComplete === true,
                                        }));
                                      }
                                      if (j.containerName) setDetectedContainer(j.containerName);
                                      void fetchContainerList();
                                      void fetchDockerStatusFor(tid, { refreshList: false });
                                    }
                                  } catch (err) {
                                    const errText = String(err);
                                    setDockerErrorByTarget((prev) => ({ ...prev, [tid]: errText }));
                                    appendLog(`[docker] start error: ${errText}\n\n`);
                                    await fetchDockerStatusFor(tid);
                                  }
                                  setDockerOp((prev) => ({ ...prev, [tid]: null }));
                                })();
                              },
                              onStop: () => {
                                void (async () => {
                                  const mode = e.profile.networkMode ?? DEFAULT_NETWORK_MODE;
                                  const tid = e.targetId;
                                  setActiveDashboardTargetId(tid);
                                  setDockerOp((prev) => ({ ...prev, [tid]: "stopping" }));
                                  let stoppedOk = false;
                                  try {
                                    const r = await apiFetch(
                                      `/api/docker/stop`,
                                      {
                                        method: "POST",
                                        headers: { "Content-Type": "application/json" },
                                        body: JSON.stringify({ networkMode: mode }),
                                      },
                                      tid
                                    );
                                    const j = (await r.json()) as {
                                      code?: number;
                                      stderr?: string;
                                      stdout?: string;
                                      stackRunning?: boolean;
                                    };
                                    if (!r.ok || (typeof j.code === "number" && j.code !== 0)) {
                                      appendLog(
                                        `[docker] stop failed\n${j.stderr ?? j.stdout ?? JSON.stringify(j)}\n\n`
                                      );
                                    } else {
                                      stoppedOk = true;
                                      appendLog(`[docker] container stopped\n\n`);
                                      // Optimistic UI — don't wait on a broken poll of stale React state.
                                      if (j.stackRunning === false) {
                                        setDockerRunningByTarget((prev) => ({ ...prev, [tid]: false }));
                                        setDockerCompleteByTarget((prev) => ({ ...prev, [tid]: false }));
                                        if (tid === currentTargetId) setDockerRunning(false);
                                        setAllContainers([]);
                                      }
                                    }
                                  } catch (err) {
                                    appendLog(`[docker] stop error: ${String(err)}\n\n`);
                                  }

                                  if (!stoppedOk) {
                                    const st = await fetchDockerStatusFor(tid);
                                    if (st.running !== false) {
                                      for (let i = 0; i < 4; i++) {
                                        await new Promise((r) => setTimeout(r, 250));
                                        const again = await fetchDockerStatusFor(tid, {
                                          refreshList: i === 3,
                                        });
                                        if (again.running === false) break;
                                      }
                                    }
                                  } else {
                                    // Confirm once (fast path); clear Stopping immediately after.
                                    void fetchDockerStatusFor(tid);
                                  }
                                  setDockerOp((prev) => ({ ...prev, [tid]: null }));
                                })();
                              },
                              onRefresh: () => {
                                void (async () => {
                                  setActiveDashboardTargetId(e.targetId);
                                  setDockerOp((prev) => ({ ...prev, [e.targetId]: "refreshing" }));
                                  await fetchDockerStatusFor(e.targetId);
                                  setDockerOp((prev) => ({ ...prev, [e.targetId]: null }));
                                })();
                              },
                            })}
                          </Box>
                        </Collapse>
                      </Paper>
                    );
                  })}
                </Box>
              )}
            </Paper>
          }
        />
        {vehicleExitDialog}
        {vehiclePowerOffDialog}
      </Box>
    );
  }

  return (
    <Box sx={{ height: "100vh", display: "flex", flexDirection: "column" }}>
      {vehicleExitDialog}
      {vehiclePowerOffDialog}
      {apiFetch ? <GroundStationSetupOverlay apiFetch={apiFetch} /> : null}
        {apiFetch ? <AppUpdateBanner apiFetch={apiFetch} /> : null}
      {teleopHostRef.current
        ? createPortal(
            <ThrusterTeleopPanel
              getRos={getTeleRos}
              rosbridgeReachable={rosbridgeReachable}
              controlLocked={teleopControlLocked}
              onArmedChange={setTeleopArmed}
              collapsed={teleopCollapsed}
              onHide={() => setTeleopCollapsed(true)}
              onShow={() => setTeleopCollapsed(false)}
            />,
            teleopHostRef.current,
          )
        : null}
      {/* Match landing page: only the top title strip is blue */}
      <AppBar position="static" elevation={0} sx={{ backgroundColor: "transparent" }}>
        <Toolbar
          variant="dense"
          sx={{
            position: "relative",
            justifyContent: "center",
            backgroundColor: "#1565c0",
            minHeight: 40,
            py: 0,
          }}
        >
          <IconButton
            size="small"
            color="inherit"
            onClick={() => {
              stopEcho();
              stopPlot();
              stopCamera();
              stopModemEchos();
              stopMros();
              setPage("landing");
            }}
            aria-label="Back"
            sx={{ position: "absolute", left: 8 }}
          >
            <ArrowBackIcon fontSize="small" />
          </IconButton>
          <Typography variant="subtitle1" sx={{ fontWeight: 800, letterSpacing: 0.6, textAlign: "center" }}>
            Marine Autonomous Vehicles Laboratory GUI
          </Typography>
        </Toolbar>
        {/* Vehicle dashboard tabs (yellow blocks) */}
        {connectedVehicles.length > 0 && (
          <Toolbar
            variant="dense"
            sx={{
              px: 1,
              py: 0.25,
              gap: 1,
              minHeight: 44,
              mt: 0.75,
              // Slightly different shade than header for separation
              backgroundColor: "rgba(13, 71, 161, 0.22)",
            }}
          >
            <Tabs
              value={activeDashboardTargetId ?? false}
              onChange={(_e, v) => setActiveDashboardTargetId(String(v))}
              variant="scrollable"
              scrollButtons="auto"
              sx={{
                minHeight: 40,
                flex: 1,
                "& .MuiTab-root": {
                  textTransform: "none",
                  minHeight: 36,
                  px: 1,
                  borderRadius: 1,
                  mr: 1,
                  bgcolor: "rgba(2, 136, 209, 0.26)",
                  border: "1px solid rgba(2, 136, 209, 0.70)",
                  color: "#fff",
                },
                "& .MuiTab-root.Mui-selected": {
                  bgcolor: "rgba(2, 136, 209, 0.82)",
                  border: "1px solid rgba(2, 136, 209, 0.95)",
                  color: "#fff",
                },
                "& .MuiTabs-indicator": { display: "none" },
              }}
            >
              {openDashboards
                .map((id) => connectedVehicles.find((v) => v.targetId === id) ?? null)
                .filter(Boolean)
                .map((d) => (
                  <Tab
                    key={(d as any).targetId}
                    value={(d as any).targetId}
                    label={
                      <Box sx={{ display: "flex", alignItems: "center", gap: 1 }}>
                        <Typography variant="body2" sx={{ fontWeight: 700 }}>
                          {(d as any).label}
                        </Typography>
                        <IconButton
                          size="small"
                          onClick={(e) => {
                            e.stopPropagation();
                            closeDashboardTab((d as any).targetId);
                          }}
                          sx={{ color: "inherit", p: 0.25, opacity: 0.9 }}
                          aria-label="Close dashboard tab"
                        >
                          <CloseIcon sx={{ fontSize: 16 }} />
                        </IconButton>
                      </Box>
                    }
                  />
                ))}
            </Tabs>

            {topTab === 0 && (
              <>
                <Chip
                  size="small"
                  variant="outlined"
                  color={sonarlinkReachable ? "success" : "error"}
                  label={sonarlinkReachable ? "SonarLink: Active" : "SonarLink: unreachable"}
                />
                <Chip
                  size="small"
                  variant="outlined"
                  color={rosbridgeReachable ? "success" : "error"}
                  label={rosbridgeReachable ? "Rosbridge: reachable" : "Rosbridge: unreachable"}
                />
                <Chip
                  size="small"
                  variant="outlined"
                  color={webVideoReachable ? "success" : "error"}
                  label={webVideoReachable ? "WebVideo: reachable" : "WebVideo: unreachable"}
                />
                <Chip
                  size="small"
                  variant="outlined"
                  color={foxgloveReachable ? "success" : "error"}
                  label={foxgloveReachable ? "Foxglove: reachable" : "Foxglove: unreachable"}
                  title="Foxglove Studio → ws://<vehicle-ip>:8765"
                />
              </>
            )}
            <Chip
              size="small"
              variant="outlined"
              color={
                !status ? "default"
                  : !status.ok ? "error"
                  : status.sshTcpMs !== null && status.sshTcpMs < 80 ? "success"
                  : status.sshTcpMs !== null && status.sshTcpMs < 200 ? "warning"
                  : "error"
              }
              label={
                !status ? "Link: \u2014"
                  : !status.ok ? "Link: down"
                  : `Link: ${status.sshTcpMs ?? "\u2014"} ms`
              }
            />
          </Toolbar>
        )}
        <Tabs
          value={topTab}
          onChange={(_e, v) => setTopTab(v)}
          textColor="inherit"
          sx={{ backgroundColor: "rgba(0,0,0,0.35)" }}
        >
          <Tab label="DASHBOARD" />
          <Tab label="VISUALIZER" />
          <Tab
            icon={<img src="/terminator-icon.png" alt="" style={{ width: 20, height: 20 }} />}
            iconPosition="start"
            label="TERMINALS"
            sx={{ ml: "auto", minHeight: 0 }}
          />
        </Tabs>
      </AppBar>

      {activeDashboardTargetId === DEMO_TARGET_ID && (
        <Alert severity="warning" sx={{ borderRadius: 0 }}>
          <b>Offline preview</b> — layout only. Sensors, ROS, cameras, and SSH actions will not work.
          Go back and connect a real vehicle for live data.
        </Alert>
      )}

      {topTab === 0 && (
      <Box sx={{ flex: 1, display: "flex", flexDirection: "column", gap: 1.5, p: 2, overflow: "hidden" }}>
        {!activeDashboardTargetId && (
          <Alert severity="info">
            Open a dashboard from <b>Connected vehicles</b> on the landing page.
          </Alert>
        )}

        <Box
          ref={mainSplitRef}
          sx={{
            flex: 1,
            display: "grid",
            gridTemplateColumns: maximizedCam
              ? `${leftColFrac * 100}% 3px minmax(0, 1fr)`
              : camerasCollapsed
                ? `${leftColFrac * 100}% 3px minmax(0, 1fr) 36px`
                : `${leftColFrac * 100}% 3px minmax(0, 1fr) 3px ${rightColFrac * 100}%`,
            gap: 0,
            overflow: "hidden",
            minHeight: 0,
            alignItems: "stretch",
          }}
        >
        {/* Left panel — Devices / Sensors / … + teleop */}
        <Paper
          ref={leftSplitRef}
          sx={{
            minWidth: 0,
            display: "grid",
            gridTemplateRows: teleopCollapsed
              ? "minmax(0, 1fr) auto"
              : `minmax(0, ${(1 - teleopFrac) * 100}%) 3px minmax(0, ${teleopFrac * 100}%)`,
            overflow: "hidden",
          }}
        >
          <Box
            sx={{
              minHeight: 0,
              display: "flex",
              flexDirection: "column",
              overflow: "hidden",
            }}
          >
          <Tabs
            value={leftTab}
            onChange={(_e, v) => setLeftTab(v)}
            variant="fullWidth"
            sx={{
              ...SIDE_PANEL_TAB_BAR_SX,
              "& .MuiTab-root": {
                ...SIDE_PANEL_TAB_BAR_SX["& .MuiTab-root"],
                minWidth: 0,
                px: 0.5,
                fontSize: 12,
              },
            }}
          >
            <Tab label="Devices" />
            <Tab label="Symlink" />
            <Tab label="Sensors" />
            <Tab label="Micro-ROS" />
            <Tab label="ROS Topics" />
            <Tab label="ROS Nodes" />
          </Tabs>

          {leftTab === 0 ? (
            <Box sx={{ p: 2, display: "flex", gap: 1 }}>
              <Button
                variant="contained"
                color="warning"
                disabled={!!busy}
                onClick={refreshUsbDevices}
              >
                {busy === "/api/devices/usb" ? "Listing…" : "Refresh Devices"}
              </Button>
            </Box>
          ) : leftTab === 1 ? (
            <Box sx={{ p: 2, display: "flex", gap: 1 }}>
              <Button
                variant="contained"
                color="warning"
                disabled={!!busy}
                onClick={applyUdevRules}
              >
                {busy === "/api/devices/udev" ? "Applying…" : "Apply Udev Rules"}
              </Button>
            </Box>
          ) : leftTab === 2 ? (
            <Box sx={{ p: 2, display: "flex", flexDirection: "column", gap: 1.5 }}>
              <Box sx={{ display: "flex", gap: 1, alignItems: "center" }}>
                <Button
                  size="small"
                  variant="contained"
                  color="primary"
                  disabled={sensorsBulkBusy}
                  onClick={() => void activateEligibleSensors()}
                  sx={{ flex: 1, py: 0.55, fontSize: 13, lineHeight: 1.3 }}
                >
                  {sensorsBulkBusy ? "Activating…" : "Activate All"}
                </Button>
                <Button
                  size="small"
                  variant="outlined"
                  color="error"
                  disabled={sensorsBulkBusy}
                  onClick={() => void deactivateEligibleSensors()}
                  sx={{ flex: 1, py: 0.55, fontSize: 13, lineHeight: 1.3 }}
                >
                  {sensorsBulkBusy ? "Stopping…" : "Deactivate All"}
                </Button>
                <Tooltip title="Refresh">
                  <span>
                    <IconButton
                      size="small"
                      aria-label="Refresh"
                      disabled={rosGraphLoading}
                      onClick={() => {
                        void refreshRosGraph({ showLoading: true });
                        void fetchSensorStatus();
                      }}
                      sx={{ color: "rgba(255,255,255,0.75)" }}
                    >
                      <RefreshIcon sx={{ fontSize: 20 }} />
                    </IconButton>
                  </span>
                </Tooltip>
              </Box>
            </Box>
          ) : leftTab === 3 ? (
            <Box sx={{ p: 2, display: "flex", gap: 1 }}>
              <Button
                variant="contained"
                color="warning"
                disabled={!!busy}
                onClick={startMros}
              >
                Connect to Arduino using Micro ROS
              </Button>
              <Button variant="outlined" onClick={stopMros}>
                Stop
              </Button>
            </Box>
          ) : leftTab === 4 ? (
            <Box sx={{ p: 2, display: "flex", gap: 1 }}>
              <Button
                variant="contained"
                disabled={rosGraphLoading}
                onClick={() => void refreshRosGraph({ showLoading: true })}
              >
                {rosGraphLoading ? "Refreshing…" : "Refresh"}
              </Button>
              <TextField
                size="small"
                label="Filter"
                value={topicFilter}
                onChange={(e) => setTopicFilter(e.target.value)}
                fullWidth
              />
            </Box>
          ) : (
            <Box sx={{ p: 2, display: "flex", gap: 1 }}>
              <Button
                variant="contained"
                disabled={rosGraphLoading}
                onClick={() => void refreshRosGraph({ showLoading: true })}
              >
                {rosGraphLoading ? "Refreshing…" : "Refresh"}
              </Button>
            </Box>
          )}

          <Divider />

          <Box sx={{ flex: 1, overflow: "auto" }}>
            {leftTab === 0
              ? (
                <Box>
                  <Typography
                    variant="caption"
                    sx={{
                      px: 2,
                      pt: 1.5,
                      pb: 0.5,
                      display: "block",
                      letterSpacing: 0.6,
                      color: "#ff9800",
                      fontWeight: 700,
                    }}
                  >
                    ETHERNET
                  </Typography>
                  {ethernetDevices.length === 0 ? (
                    <Typography variant="body2" sx={{ px: 2, py: 1, opacity: 0.6 }}>
                      Checking SS450 / DVL / FS450 / UGPS…
                    </Typography>
                  ) : (
                    <Box
                      sx={{
                        display: "grid",
                        gridTemplateColumns: "repeat(4, 1fr)",
                        gap: 0,
                        px: 1,
                        pb: 1,
                      }}
                    >
                      {ethernetDevices.map((d, i) => (
                        <Box
                          key={d.id}
                          sx={{
                            px: 1,
                            py: 1,
                            borderRight: i < ethernetDevices.length - 1 ? "1px solid" : "none",
                            borderColor: "divider",
                            minWidth: 0,
                          }}
                        >
                          <Box sx={{ display: "flex", gap: 0.75, alignItems: "center", mb: 0.5, flexWrap: "wrap" }}>
                            <Chip
                              size="small"
                              label={
                                d.status === "active"
                                  ? "ACTIVE"
                                  : d.status === "partial"
                                    ? "PARTIAL"
                                    : "INACTIVE"
                              }
                              color={
                                d.status === "active"
                                  ? "success"
                                  : d.status === "partial"
                                    ? "warning"
                                    : "default"
                              }
                              sx={{ fontFamily: "monospace", fontSize: 10, height: 22 }}
                            />
                            <Typography variant="body2" sx={{ fontFamily: "monospace", fontWeight: 700, fontSize: 13 }}>
                              {d.label}
                            </Typography>
                          </Box>
                          {d.endpoints.map((ep) => (
                            <Box
                              key={`${d.id}-${ep.host}`}
                              sx={{ display: "flex", gap: 0.75, alignItems: "center", py: 0.2, flexWrap: "wrap" }}
                            >
                              <Chip
                                size="small"
                                label={ep.status === "active" ? "UP" : "DOWN"}
                                color={ep.status === "active" ? "success" : "default"}
                                variant="outlined"
                                sx={{ width: 52, fontFamily: "monospace", fontSize: 10, height: 20 }}
                              />
                              <Typography variant="body2" sx={{ fontFamily: "monospace", fontSize: 11, opacity: 0.85 }}>
                                {ep.host}
                              </Typography>
                            </Box>
                          ))}
                        </Box>
                      ))}
                    </Box>
                  )}
                  <Divider />
                  <Typography
                    variant="caption"
                    sx={{
                      px: 2,
                      pt: 1.5,
                      pb: 0.5,
                      display: "block",
                      letterSpacing: 0.6,
                      color: "#ff9800",
                      fontWeight: 700,
                    }}
                  >
                    USB
                  </Typography>
                  {usbDevices.length === 0 ? (
                    <Typography variant="body2" sx={{ px: 2, py: 1, opacity: 0.6 }}>
                      No USB devices listed yet.
                    </Typography>
                  ) : (
                    usbDevices.map((d) => (
                      <Box key={d} sx={{ px: 2, py: 1 }}>
                        <Typography variant="body2">{d}</Typography>
                      </Box>
                    ))
                  )}
                </Box>
              )
              : leftTab === 1
              ? (
                <Box sx={{ px: 2, py: 1.5 }}>
                  {udevMap.length === 0 ? (
                    <Typography variant="body2" sx={{ opacity: 0.7 }}>
                      No symlink mappings yet. Click Apply Udev Rules.
                    </Typography>
                  ) : (
                    udevMap.map((m) => (
                      <Box key={m.symlink} sx={{ display: "flex", gap: 1, alignItems: "center", py: 0.5 }}>
                        <Chip
                          size="small"
                          label={m.status === "active" ? "ACTIVE" : "NOT FOUND"}
                          color={m.status === "active" ? "success" : "default"}
                          sx={{ width: 90, fontFamily: "monospace", fontSize: 11 }}
                        />
                        <Typography variant="body2" sx={{ fontFamily: "monospace", fontSize: 13, minWidth: 130 }}>
                          {m.symlink}
                        </Typography>
                        <Typography variant="body2" sx={{ opacity: 0.5 }}>{"\u2192"}</Typography>
                        <Typography variant="body2" sx={{ fontFamily: "monospace", fontSize: 13 }}>
                          {m.realDevice ?? "—"}
                        </Typography>
                      </Box>
                    ))
                  )}
                </Box>
              )
              : leftTab === 2
              ? (
                <Box
                  sx={{
                    p: 2,
                    display: "flex",
                    flexDirection: "column",
                    gap: 0.5,
                  }}
                >
                    {SENSOR_ROWS.map((s) => {
                      const running = !!sensorRunning[s.id];
                      const eligible = sensorEligible(s.id, udevMap, ethernetDevices);
                      const rowBusy = !!sensorRowBusyMap[s.id] || sensorsBulkBusy;
                      const onDisabled = !eligible || running || rowBusy;
                      // Allow Off while running even if symlink / ethernet dropped (recovery).
                      const offDisabled = !running || rowBusy;
                      const lockHint =
                        s.id === "sidescan"
                          ? "SS450 locked — both sonars (192.168.194.92 / .93) must be ACTIVE"
                          : s.id === "frontscan"
                            ? "FS450 locked — 192.168.194.90 must be ACTIVE"
                            : s.id === "dvl"
                              ? "DVL locked — 192.168.194.95 must be ACTIVE"
                              : "Device symlink not active — apply udev / plug in device";
                      const startBody = sensorStartBody(s.id);
                      const hasParams = SENSOR_HAS_PARAMS.has(s.id);
                      // Inactive: params start collapsed and can be toggled. Running: always shown.
                      const paramsOpen = hasParams && (running || !!sensorParamsOpen[s.id]);
                      return (
                        <Box
                          key={s.id}
                          sx={{
                            borderBottom: "1px solid",
                            borderColor: "divider",
                            opacity: eligible || running ? 1 : 0.45,
                          }}
                          title={eligible ? undefined : lockHint}
                        >
                          <Box
                            sx={{
                              display: "flex",
                              alignItems: "center",
                              gap: 0.5,
                              py: 0.75,
                              minWidth: 0,
                            }}
                          >
                            <FiberManualRecordIcon
                              sx={{
                                fontSize: 14,
                                color: running ? "success.main" : "error.main",
                                flexShrink: 0,
                              }}
                            />
                            <Typography
                              variant="body2"
                              sx={{
                                flex: 1,
                                fontFamily: "monospace",
                                letterSpacing: 0.5,
                                fontSize: 12,
                                overflow: "hidden",
                                textOverflow: "ellipsis",
                                whiteSpace: "nowrap",
                                minWidth: 0,
                              }}
                            >
                              {s.label}
                            </Typography>
                            {hasParams && !running ? (
                              <IconButton
                                size="small"
                                aria-label={paramsOpen ? "Hide params" : "Show params"}
                                onClick={() =>
                                  setSensorParamsOpen((prev) => ({
                                    ...prev,
                                    [s.id]: !prev[s.id],
                                  }))
                                }
                                sx={{ p: 0.25, flexShrink: 0 }}
                              >
                                {paramsOpen ? (
                                  <ExpandLessIcon sx={{ fontSize: 18 }} />
                                ) : (
                                  <ExpandMoreIcon sx={{ fontSize: 18 }} />
                                )}
                              </IconButton>
                            ) : null}
                            <Button
                              size="small"
                              variant={running ? "contained" : "outlined"}
                              color={running ? "success" : "primary"}
                              disabled={onDisabled}
                              onClick={() =>
                                postSensorAction(`/api/sensors/start/${s.id}`, s.id, true, startBody)
                              }
                              sx={{ minWidth: 58, px: 1.5, fontSize: 11, flexShrink: 0 }}
                            >
                              {sensorRowBusyMap[s.id] ? "…" : "On"}
                            </Button>
                            <Button
                              size="small"
                              variant="outlined"
                              color="error"
                              disabled={offDisabled}
                              onClick={() => postSensorAction(`/api/sensors/stop/${s.id}`, s.id, false)}
                              sx={{ minWidth: 58, px: 1.5, fontSize: 11, flexShrink: 0 }}
                            >
                              {sensorRowBusyMap[s.id] ? "…" : "Off"}
                            </Button>
                          </Box>
                          {s.id === "ping360" ? (
                            <Collapse in={paramsOpen} timeout="auto" unmountOnExit>
                              <Box
                                sx={{
                                  display: "grid",
                                  gridTemplateColumns: "repeat(3, minmax(0, 1fr))",
                                  gap: 0.75,
                                  pt: 1.5,
                                  pb: 1.5,
                                  pl: 2.5,
                                }}
                              >
                                <SensorParamField
                                  label="angle_sector"
                                  helperText="60–360° total width"
                                  value={ping360AngleSector}
                                  defaultValue="360"
                                  disabled={running || rowBusy}
                                  min={60}
                                  max={360}
                                  onChange={setPing360AngleSector}
                                />
                                <SensorParamField
                                  label="angle_center"
                                  helperText="0–359° · 180 = front"
                                  value={ping360AngleCenter}
                                  defaultValue="180"
                                  disabled={running || rowBusy}
                                  min={0}
                                  max={359}
                                  onChange={setPing360AngleCenter}
                                />
                                <SensorParamField
                                  label="angle_step"
                                  helperText="1–20°"
                                  value={ping360AngleStep}
                                  defaultValue="1"
                                  disabled={running || rowBusy}
                                  min={1}
                                  max={20}
                                  onChange={setPing360AngleStep}
                                />
                                <SensorParamField
                                  label="range_max"
                                  helperText="1–50 m"
                                  value={ping360RangeMax}
                                  defaultValue="2"
                                  disabled={running || rowBusy}
                                  min={1}
                                  max={50}
                                  onChange={setPing360RangeMax}
                                />
                                <SensorParamField
                                  label="gain"
                                  helperText="0 low · 1 mid · 2 high"
                                  value={ping360Gain}
                                  defaultValue="1"
                                  disabled={running || rowBusy}
                                  min={0}
                                  max={2}
                                  onChange={setPing360Gain}
                                />
                              </Box>
                            </Collapse>
                          ) : s.id === "ping2" ? (
                            <Collapse in={paramsOpen} timeout="auto" unmountOnExit>
                              <Box
                                sx={{
                                  display: "grid",
                                  gridTemplateColumns: "repeat(2, minmax(0, 1fr))",
                                  gap: 0.75,
                                  pt: 1.5,
                                  pb: 1.5,
                                  pl: 2.5,
                                }}
                              >
                                <SensorParamField
                                  label="speed"
                                  helperText="mm/s (SoS)"
                                  value={ping2Speed}
                                  defaultValue="1450000"
                                  disabled={running || rowBusy}
                                  min={1400000}
                                  max={1600000}
                                  onChange={setPing2Speed}
                                />
                                <SensorParamField
                                  label="gain_num"
                                  helperText="0–6"
                                  value={ping2GainNum}
                                  defaultValue="1"
                                  disabled={running || rowBusy}
                                  min={0}
                                  max={6}
                                  onChange={setPing2GainNum}
                                />
                                <SensorParamField
                                  label="scan_start"
                                  helperText="30–200 mm"
                                  value={ping2ScanStart}
                                  defaultValue="100"
                                  disabled={running || rowBusy}
                                  min={30}
                                  max={200}
                                  onChange={setPing2ScanStart}
                                />
                                <SensorParamField
                                  label="scan_length"
                                  helperText="2000–10000 mm"
                                  value={ping2ScanLength}
                                  defaultValue="3000"
                                  disabled={running || rowBusy}
                                  min={2000}
                                  max={10000}
                                  onChange={setPing2ScanLength}
                                />
                              </Box>
                            </Collapse>
                          ) : s.id === "frontcam" || s.id === "bottomcam" ? (
                            <Collapse in={paramsOpen} timeout="auto" unmountOnExit>
                              <Box
                                sx={{
                                  display: "grid",
                                  gridTemplateColumns: "repeat(3, minmax(0, 1fr))",
                                  gap: 0.75,
                                  pt: 1.5,
                                  pb: 1.5,
                                  pl: 2.5,
                                }}
                              >
                                <SensorParamField
                                  label="image_width"
                                  helperText="image_size W"
                                  value={camImageWidth}
                                  defaultValue="640"
                                  disabled={running || rowBusy}
                                  min={160}
                                  max={1920}
                                  onChange={setCamImageWidth}
                                />
                                <SensorParamField
                                  label="image_height"
                                  helperText="image_size H"
                                  value={camImageHeight}
                                  defaultValue="480"
                                  disabled={running || rowBusy}
                                  min={120}
                                  max={1080}
                                  onChange={setCamImageHeight}
                                />
                                <SensorParamField
                                  label="framerate"
                                  helperText="1–60 Hz"
                                  value={camFramerate}
                                  defaultValue="20"
                                  disabled={running || rowBusy}
                                  min={1}
                                  max={60}
                                  onChange={setCamFramerate}
                                />
                              </Box>
                              {(s.id === "frontcam" || s.id === "bottomcam") && (
                                <Box sx={{ display: "flex", flexDirection: "column", gap: 1, pl: 2.5, pb: 1.5 }}>
                                  {camCalibNote[s.id as CalibCamId].text && (
                                    <Typography
                                      variant="caption"
                                      sx={{
                                        color: camCalibNote[s.id as CalibCamId].found ? "success.main" : "warning.main",
                                      }}
                                    >
                                      {camCalibNote[s.id as CalibCamId].text}
                                    </Typography>
                                  )}
                                  <Box
                                    sx={{ display: "grid", gridTemplateColumns: "repeat(4, minmax(0, 1fr))", gap: 0.75 }}
                                  >
                                    <SensorParamField
                                      label="fx"
                                      helperText="px"
                                      value={camCalib[s.id as CalibCamId].fx}
                                      defaultValue="560.0"
                                      disabled={camCalibBusy}
                                      min={1}
                                      max={20000}
                                      integer={false}
                                      onChange={(v) =>
                                        setCamCalib((p) => ({
                                          ...p,
                                          [s.id as CalibCamId]: { ...p[s.id as CalibCamId], fx: v },
                                        }))
                                      }
                                    />
                                    <SensorParamField
                                      label="fy"
                                      helperText="px"
                                      value={camCalib[s.id as CalibCamId].fy}
                                      defaultValue="560.0"
                                      disabled={camCalibBusy}
                                      min={1}
                                      max={20000}
                                      integer={false}
                                      onChange={(v) =>
                                        setCamCalib((p) => ({
                                          ...p,
                                          [s.id as CalibCamId]: { ...p[s.id as CalibCamId], fy: v },
                                        }))
                                      }
                                    />
                                    <SensorParamField
                                      label="cx"
                                      helperText="px"
                                      value={camCalib[s.id as CalibCamId].cx}
                                      defaultValue="320.0"
                                      disabled={camCalibBusy}
                                      min={0}
                                      max={8192}
                                      integer={false}
                                      onChange={(v) =>
                                        setCamCalib((p) => ({
                                          ...p,
                                          [s.id as CalibCamId]: { ...p[s.id as CalibCamId], cx: v },
                                        }))
                                      }
                                    />
                                    <SensorParamField
                                      label="cy"
                                      helperText="px"
                                      value={camCalib[s.id as CalibCamId].cy}
                                      defaultValue="240.0"
                                      disabled={camCalibBusy}
                                      min={0}
                                      max={8192}
                                      integer={false}
                                      onChange={(v) =>
                                        setCamCalib((p) => ({
                                          ...p,
                                          [s.id as CalibCamId]: { ...p[s.id as CalibCamId], cy: v },
                                        }))
                                      }
                                    />
                                  </Box>
                                  <Box sx={{ display: "flex", gap: 1 }}>
                                    <Button
                                      size="small"
                                      variant="contained"
                                      disabled={camCalibBusy}
                                      onClick={() => void saveCamCalib(s.id as CalibCamId)}
                                    >
                                      SAVE CALIBRATION
                                    </Button>
                                    <Button
                                      size="small"
                                      variant="outlined"
                                      disabled={camCalibBusy}
                                      onClick={() => {
                                        const size = camImageSize();
                                        if (size) void loadCamCalib(s.id as CalibCamId, size.w, size.h, false);
                                      }}
                                    >
                                      Reload
                                    </Button>
                                  </Box>
                                </Box>
                              )}
                            </Collapse>
                          ) : s.id === "sidescan" || s.id === "frontscan" ? (
                            <Collapse in={paramsOpen} timeout="auto" unmountOnExit>
                              <Box
                                sx={{
                                  display: "grid",
                                  gridTemplateColumns: "repeat(2, minmax(0, 1fr))",
                                  gap: 0.75,
                                  pt: 1.5,
                                  pb: 1.5,
                                  pl: 2.5,
                                }}
                              >
                                <SensorParamField
                                  label="speed_of_sound_mm"
                                  helperText="1482000–1500000"
                                  value={ssSpeedOfSoundMm}
                                  defaultValue="1482000"
                                  disabled={running || rowBusy}
                                  min={1482000}
                                  max={1500000}
                                  onChange={setSsSpeedOfSoundMm}
                                />
                                <SensorParamField
                                  label="start_mm"
                                  helperText="0–5000"
                                  value={ssStartMm}
                                  defaultValue="0"
                                  disabled={running || rowBusy}
                                  min={0}
                                  max={5000}
                                  onChange={setSsStartMm}
                                />
                                <SensorParamField
                                  label="length_mm"
                                  helperText="0–300000"
                                  value={ssLengthMm}
                                  defaultValue="5000"
                                  disabled={running || rowBusy}
                                  min={0}
                                  max={300000}
                                  onChange={setSsLengthMm}
                                />
                                <SensorParamField
                                  label="msec_per_ping"
                                  helperText="0–10"
                                  value={ssMsecPerPing}
                                  defaultValue="0"
                                  disabled={running || rowBusy}
                                  min={0}
                                  max={10}
                                  onChange={setSsMsecPerPing}
                                />
                                <SensorParamField
                                  label="pulse_len_percent"
                                  helperText="0.002–0.004"
                                  value={ssPulseLenPercent}
                                  defaultValue="0.002"
                                  disabled={running || rowBusy}
                                  min={0.002}
                                  max={0.004}
                                  integer={false}
                                  onChange={setSsPulseLenPercent}
                                />
                                <SensorParamField
                                  label="filter_duration_percent"
                                  helperText="0.0015–0.0016"
                                  value={ssFilterDurationPercent}
                                  defaultValue="0.0015"
                                  disabled={running || rowBusy}
                                  min={0.0015}
                                  max={0.0016}
                                  integer={false}
                                  onChange={setSsFilterDurationPercent}
                                />
                                <SensorParamField
                                  label="gain_index"
                                  helperText="-1–7"
                                  value={ssGainIndex}
                                  defaultValue="-1"
                                  disabled={running || rowBusy}
                                  min={-1}
                                  max={7}
                                  onChange={setSsGainIndex}
                                />
                                <SensorParamField
                                  label="num_results"
                                  helperText="200–1200"
                                  value={ssNumResults}
                                  defaultValue="600"
                                  disabled={running || rowBusy}
                                  min={200}
                                  max={1200}
                                  onChange={setSsNumResults}
                                />
                              </Box>
                            </Collapse>
                          ) : null}
                        </Box>
                      );
                    })}
                </Box>
              )
              : leftTab === 3
              ? (
                  <Box
                    component="pre"
                    sx={{
                      m: 0,
                      p: 2,
                      overflow: "auto",
                      fontSize: 12,
                      lineHeight: 1.35
                    }}
                  >
                    {mrosText}
                  </Box>
                )
              : leftTab === 4
              ? filteredTopics.map((t) => (
                  <Box key={t} sx={{ px: 2, py: 0.5 }}>
                    <Typography variant="caption" sx={{ fontFamily: "monospace", fontSize: 11, display: "block" }}>
                      {t}
                    </Typography>
                  </Box>
                ))
              : leftTab === 5
              ? nodes.map((n) => (
                  <Box key={n} sx={{ px: 2, py: 0.5 }}>
                    <Typography variant="caption" sx={{ fontFamily: "monospace", fontSize: 11, display: "block" }}>
                      {n}
                    </Typography>
                  </Box>
                ))
              : null}
          </Box>
          </Box>

          {!teleopCollapsed ? (
            <Box
              onMouseDown={onStartDragTeleop}
              role="separator"
              aria-orientation="horizontal"
              aria-label="Resize remote control panel"
              sx={{
                cursor: "row-resize",
                bgcolor: "rgba(255,255,255,0.55)",
                "&:hover": { bgcolor: "rgba(255,255,255,0.75)" },
                boxShadow: "0 0 0 1px rgba(255,255,255,0.35)",
                flexShrink: 0,
              }}
            />
          ) : null}

          {/* Host stays mounted while collapsed so thrusters remain armed; header bar stays visible. */}
          <Box ref={attachTeleopHost} sx={{ minHeight: 0, overflow: "hidden" }} />
        </Paper>

        <Box
          onMouseDown={() => onStartDragCol(1)}
          role="separator"
          aria-orientation="vertical"
          aria-label="Resize left and middle panels"
          sx={{
            cursor: "col-resize",
            bgcolor: "rgba(255,255,255,0.45)",
            "&:hover": { bgcolor: "rgba(255,255,255,0.65)" },
            flexShrink: 0,
            boxShadow: "0 0 0 1px rgba(255,255,255,0.35)",
          }}
        />

        {maximizedCam === "Ping360" ? (
          <Paper
            sx={{
              minWidth: 0,
              display: "flex",
              flexDirection: "column",
              overflow: "hidden",
              p: 0.75,
              gap: 0.75,
            }}
          >
            <Box
              sx={{
                flex: 1,
                minHeight: 0,
                display: "flex",
                flexDirection: "column",
                bgcolor: "rgba(0,0,0,0.45)",
                borderRadius: 1,
                overflow: "hidden",
                border: "1px solid",
                borderColor: "#42a5f5",
              }}
            >
              <Box
                sx={{
                  display: "flex",
                  alignItems: "center",
                  gap: 0.25,
                  px: 0.75,
                  py: 0.15,
                  bgcolor: "#1e88e5",
                }}
              >
                <Typography
                  variant="caption"
                  sx={{
                    flex: 1,
                    fontFamily: "monospace",
                    fontSize: 12,
                    fontWeight: 700,
                    color: "#fff",
                  }}
                >
                  Ping360 · /scan_echo
                </Typography>
                <IconButton
                  size="small"
                  aria-label="Minimize Ping360"
                  onClick={() => setMaximizedCam(null)}
                  sx={{ color: "#fff", p: 0.25 }}
                >
                  <ZoomInMapRoundedIcon sx={{ fontSize: 18 }} />
                </IconButton>
              </Box>
              <Box sx={{ flex: 1, minHeight: 0, overflow: "hidden", p: 1 }}>
                <Ping360ScanPanel
                  key="ping360-maximized"
                  getRos={getTeleRos}
                  maximized
                  autoStart
                />
              </Box>
            </Box>
          </Paper>
        ) : maximizedCam ? (
          <Paper
            sx={{
              minWidth: 0,
              display: "flex",
              flexDirection: "column",
              overflow: "hidden",
              p: 0.75,
              gap: 0.75,
            }}
          >
            {(() => {
              const cam =
                maximizedCam === "Front"
                  ? {
                      label: "Front" as const,
                      topic: FRONT_CAM_TOPIC,
                      url: frontCamUrl,
                      err: frontCamErr,
                      setErr: setFrontCamErr,
                      wantFeed: frontCamWantFeed,
                      showStream: frontCamWantFeed && frontCamFeedReady && !!frontCamUrl,
                      loadingFeed:
                        frontCamWantFeed &&
                        (frontCamLoadingFeed || !frontCamFeedReady || !frontCamUrl),
                      attachKey: frontCamAttachKey,
                      hasFrame: frontCamHasFrame,
                      setHasFrame: setFrontCamHasFrame,
                      udevHint: "/dev/frontcam",
                    }
                  : {
                      label: "Bottom" as const,
                      topic: BOTTOM_CAM_TOPIC,
                      url: bottomCamUrl,
                      err: bottomCamErr,
                      setErr: setBottomCamErr,
                      wantFeed: bottomCamWantFeed,
                      showStream: bottomCamWantFeed && bottomCamFeedReady && !!bottomCamUrl,
                      loadingFeed:
                        bottomCamWantFeed &&
                        (bottomCamLoadingFeed || !bottomCamFeedReady || !bottomCamUrl),
                      attachKey: bottomCamAttachKey,
                      hasFrame: bottomCamHasFrame,
                      setHasFrame: setBottomCamHasFrame,
                      udevHint: "/dev/bottomcam",
                    };
              return (
                <Box
                  sx={{
                    flex: 1,
                    minHeight: 0,
                    display: "flex",
                    flexDirection: "column",
                    bgcolor: "rgba(0,0,0,0.45)",
                    borderRadius: 1,
                    overflow: "hidden",
                    border: "1px solid",
                    borderColor: "#42a5f5",
                  }}
                >
                  <Box
                    sx={{
                      display: "flex",
                      alignItems: "center",
                      gap: 0.25,
                      px: 0.75,
                      py: 0.15,
                      bgcolor: "#1e88e5",
                    }}
                  >
                    <Typography
                      variant="caption"
                      sx={{
                        flex: 1,
                        fontFamily: "monospace",
                        fontSize: 12,
                        fontWeight: 700,
                        color: "#fff",
                      }}
                    >
                      {cam.label} · {cam.topic}
                    </Typography>
                    <IconButton
                      size="small"
                      aria-label="Minimize camera"
                      onClick={() => setMaximizedCam(null)}
                      sx={{ color: "#fff", p: 0.25 }}
                    >
                      <ZoomInMapRoundedIcon sx={{ fontSize: 18 }} />
                    </IconButton>
                  </Box>
                  <Box
                    sx={{
                      flex: 1,
                      minHeight: 0,
                      display: "flex",
                      alignItems: "center",
                      justifyContent: "center",
                      position: "relative",
                    }}
                  >
                    {cam.loadingFeed ? (
                      <Box sx={{ display: "flex", flexDirection: "column", alignItems: "center", gap: 1 }}>
                        <CircularProgress size={22} sx={{ color: "#90caf9" }} />
                        <Typography variant="body2" sx={{ color: "#90caf9", fontWeight: 700, letterSpacing: 0.6 }}>
                          Loading feed…
                        </Typography>
                      </Box>
                    ) : cam.url && cam.showStream ? (
                      <>
                        <img
                          key={cam.attachKey}
                          src={cam.url}
                          alt={`${cam.label} camera`}
                          style={{
                            width: "100%",
                            height: "100%",
                            objectFit: "contain",
                            background: "#000",
                          }}
                          onLoad={() => {
                            cam.setHasFrame(true);
                            cam.setErr("");
                          }}
                          onError={() => {
                            // MJPEG multipart often fires error on brief stalls / reconnects.
                            // Do NOT clear hasFrame — that puts overlays over the last good frame.
                            cam.setErr(
                              `Stream interrupted — check WebVideo + Sensors cam On + udev (${cam.udevHint})`
                            );
                          }}
                        />
                        {cam.label === "Front" && (
                          <YoloDetectionOverlay
                            getRos={getTeleRos}
                            active={cam.showStream && cam.hasFrame}
                          />
                        )}
                      </>
                    ) : cam.wantFeed ? (
                      !webVideoReachable ? (
                        <Typography
                          variant="body2"
                          sx={{ opacity: 0.85, px: 1, textAlign: "center", color: "#ffcc80" }}
                        >
                          WebVideo unreachable — start stack / check port 8080
                        </Typography>
                      ) : (
                        <Box sx={{ display: "flex", flexDirection: "column", alignItems: "center", gap: 1 }}>
                          <CircularProgress size={22} sx={{ color: "#90caf9" }} />
                          <Typography variant="body2" sx={{ color: "#90caf9", fontWeight: 700, letterSpacing: 0.6 }}>
                            Loading feed…
                          </Typography>
                        </Box>
                      )
                    ) : cam.err && !cam.err.startsWith("No publishers") ? (
                      <Typography
                        variant="body2"
                        sx={{ opacity: 0.85, px: 1, textAlign: "center", color: "#ffcc80" }}
                      >
                        {cam.err}
                      </Typography>
                    ) : (
                      <Box sx={{ px: 1, textAlign: "center" }}>
                        <Box
                          sx={{
                            display: "flex",
                            alignItems: "center",
                            justifyContent: "center",
                            gap: 0.75,
                            mb: 0.5,
                          }}
                        >
                          <WarningAmberIcon sx={{ color: "#f44336", fontSize: 22 }} />
                          <Typography
                            variant="body2"
                            sx={{ color: "#f44336", fontWeight: 800, letterSpacing: 0.6 }}
                          >
                            CAMERA OFF
                          </Typography>
                        </Box>
                        <Typography variant="caption" sx={{ color: "rgba(255,255,255,0.7)" }}>
                          Turn ON the camera from Sensors Tab
                        </Typography>
                      </Box>
                    )}
                    {cam.url && cam.showStream && cam.hasFrame && cam.err && (
                      <Typography
                        variant="caption"
                        sx={{
                          position: "absolute",
                          bottom: 8,
                          left: 8,
                          right: 8,
                          color: "#ffb74d",
                          textAlign: "center",
                        }}
                      >
                        {cam.err}
                      </Typography>
                    )}
                  </Box>
                </Box>
              );
            })()}
          </Paper>
        ) : (
          <>
        {/* Middle panel — Echo / Plot / DVL / … */}
        <Paper sx={{ minWidth: 0, display: "flex", flexDirection: "column", overflow: "hidden" }}>
          <Tabs
            value={rightTab}
            onChange={(_e, v) => setRightTab(v)}
            variant="scrollable"
            scrollButtons="auto"
            sx={{
              ...SIDE_PANEL_TAB_BAR_SX,
              "& .MuiTab-root": {
                ...SIDE_PANEL_TAB_BAR_SX["& .MuiTab-root"],
                minWidth: 0,
                px: 3,
              },
            }}
          >
            <Tab label="Echo" />
            <Tab label="Plot" />
            <Tab label="Sensor Config" />
            <Tab label="Record Data" />
            <Tab label="Navigation" />
            <Tab label="Perception" />
            <Tab label="2D-M" />
            <Tab label="3D-M" />
          </Tabs>

          {/* Main + resizable log split */}
          <Box
            ref={rightSplitRef}
            sx={{
              flex: 1,
              overflow: "hidden",
              display: "grid",
              gridTemplateRows: logCollapsed ? `calc(100% - 24px) 24px 0px` : `${(1 - logFrac) * 100}% 8px ${logFrac * 100}%`
            }}
          >
            <Box sx={{ flex: 1, minHeight: 0, overflow: "hidden", display: "flex", flexDirection: "column" }}>
            {rightTab === 0 && (
              <>
                <Box sx={{ p: 2, display: "flex", gap: 1, alignItems: "center" }}>
                  <Autocomplete
                    options={topics}
                    value={echoTopic || null}
                    onChange={(_e, v) => setEchoTopic(v ?? "")}
                    freeSolo
                    fullWidth
                    renderInput={(params) => (
                      <TextField
                        {...params}
                        size="small"
                        label="Topic"
                        placeholder="Select a topic"
                      />
                    )}
                  />
                  <Button variant="contained" onClick={startEcho}>
                    Echo
                  </Button>
                  <Button variant="outlined" onClick={stopEcho}>
                    Stop
                  </Button>
                  <Button
                    variant="text"
                    onClick={() => setEchoText("")}
                    sx={{ whiteSpace: "nowrap" }}
                  >
                    Clear
                  </Button>
                </Box>
                <Divider />
                <Box
                  component="pre"
                  sx={{
                    flex: 1,
                    m: 0,
                    p: 2,
                    overflow: "auto",
                    fontSize: 12,
                    lineHeight: 1.35
                  }}
                >
                  {echoText}
                </Box>
              </>
            )}

          {rightTab === 1 && (
            <Box sx={{ flex: 1, minHeight: 0, display: "flex", flexDirection: "column", overflow: "hidden" }}>
              <SensorPlotsSection
                ref={sensorPlotsRef}
                topics={topics}
                getRos={getTeleRos}
                activeTabId={sensorPlotTabId}
                onActiveTabIdChange={setSensorPlotTabId}
                onMaximizePing360={() => {
                  setSensorPlotTabId("ping360");
                  setRightTab(1);
                  setMaximizedCam("Ping360");
                }}
              />
            </Box>
          )}

          {rightTab === 2 && (
            <Box sx={{ flex: 1, minHeight: 0, display: "flex", flexDirection: "column", overflow: "hidden" }}>
              <Tabs
                value={sensorConfigTab}
                onChange={(_e, v) => setSensorConfigTab(v)}
                variant="scrollable"
                scrollButtons="auto"
                textColor="inherit"
                TabIndicatorProps={{ sx: { backgroundColor: "#ffeb3b", height: 2 } }}
                sx={{
                  flexShrink: 0,
                  borderBottom: 1,
                  borderColor: "divider",
                  minHeight: 40,
                  "& .MuiTab-root": {
                    minHeight: 40,
                    minWidth: 0,
                    px: 3.5,
                    py: 0.5,
                    textTransform: "none",
                    color: "rgba(255,255,255,0.55)",
                  },
                  "& .MuiTab-root.Mui-selected": {
                    color: "#ffeb3b",
                  },
                }}
              >
                <Tab label="DVL" />
                <Tab label="SBG" />
                <Tab label="Modem" />
                <Tab label="UGPS" />
              </Tabs>
              {sensorConfigTab === 0 && (
            <Box
              sx={{
                flex: 1,
                minHeight: 0,
                overflow: "auto",
                p: 2,
                display: "flex",
                flexDirection: "column",
                gap: 2.5,
              }}
            >
              <Box
                sx={{
                  display: "flex",
                  flexDirection: "column",
                  gap: 1,
                  p: 1.5,
                  borderRadius: 1,
                  border: "1px solid",
                  borderColor: "rgba(255, 235, 59, 0.55)",
                }}
              >
                <Typography variant="subtitle2" sx={{ fontWeight: 700, letterSpacing: 0.4 }}>
                  VIEW DVL GUI
                </Typography>
                <Button
                  variant="contained"
                  component={Link}
                  href="http://192.168.194.95"
                  target="_blank"
                  rel="noreferrer"
                  sx={{
                    width: "fit-content",
                    bgcolor: "#ffeb3b",
                    color: "rgba(0,0,0,0.87)",
                    "&:hover": { bgcolor: "#fdd835" },
                  }}
                >
                  VIEW DVL GUI
                </Button>
                <Alert severity="info">
                  Opens the Water Linked DVL web GUI at{" "}
                  <Link href="http://192.168.194.95" target="_blank" rel="noreferrer">
                    http://192.168.194.95
                  </Link>{" "}
                  (same sensor LAN as this PC).
                </Alert>
              </Box>

              <Divider />

              <Alert severity="warning">
                Note that the DVL should be activated before running calibration, reset, or config. Activate it from the
                Sensors tab.
              </Alert>

              <Box
                sx={{
                  display: "flex",
                  flexDirection: "column",
                  gap: 1,
                  p: 1.5,
                  borderRadius: 1,
                  border: "1px solid",
                  borderColor: "rgba(255, 235, 59, 0.55)",
                }}
              >
                <Typography variant="subtitle2" sx={{ fontWeight: 700, letterSpacing: 0.4 }}>
                  CALIBRATE
                </Typography>
                <Button
                  variant="contained"
                  onClick={() => runDvlCommand("/api/dvl/calibrate")}
                  sx={{
                    width: "fit-content",
                    bgcolor: dvlCalibrating ? "#fb8c00" : dvlCalibrated ? "#43a047" : "#ffeb3b",
                    color: dvlCalibrating || dvlCalibrated ? "#fff" : "rgba(0,0,0,0.87)",
                    "&:hover": {
                      bgcolor: dvlCalibrating ? "#ef6c00" : dvlCalibrated ? "#388e3c" : "#fdd835",
                    },
                  }}
                >
                  {dvlCalibrating ? "CALIBRATING" : dvlCalibrated ? "CALIBRATION SUCCESS" : "CALIBRATE"}
                </Button>
                <Alert severity="info">
                  <b>CALIBRATE</b> sends <code>calibrate_gyro</code> to the DVL to calibrate its gyro.
                </Alert>
              </Box>

              <Divider />

              <Box
                sx={{
                  display: "flex",
                  flexDirection: "column",
                  gap: 1,
                  p: 1.5,
                  borderRadius: 1,
                  border: "1px solid",
                  borderColor: "rgba(255, 235, 59, 0.55)",
                }}
              >
                <Typography variant="subtitle2" sx={{ fontWeight: 700, letterSpacing: 0.4 }}>
                  RESET
                </Typography>
                <Button
                  variant="contained"
                  onClick={() => runDvlCommand("/api/dvl/reset")}
                  sx={{
                    width: "fit-content",
                    bgcolor: dvlResetting ? "#fb8c00" : dvlResetDone ? "#43a047" : "#ffeb3b",
                    color: dvlResetting || dvlResetDone ? "#fff" : "rgba(0,0,0,0.87)",
                    "&:hover": {
                      bgcolor: dvlResetting ? "#ef6c00" : dvlResetDone ? "#388e3c" : "#fdd835",
                    },
                  }}
                >
                  {dvlResetting ? "RESETTING" : dvlResetDone ? "RESET DONE" : "RESET"}
                </Button>
                <Alert severity="info">
                  <b>RESET</b> sends <code>reset_dead_reckoning</code> to reset DVL dead-reckoning.
                </Alert>
              </Box>

              <Divider />

              <Box
                sx={{
                  display: "flex",
                  flexDirection: "column",
                  gap: 1,
                  p: 1.5,
                  borderRadius: 1,
                  border: "1px solid",
                  borderColor: "rgba(255, 235, 59, 0.55)",
                }}
              >
                <Typography variant="subtitle2" sx={{ fontWeight: 700, letterSpacing: 0.4 }}>
                  CONFIG
                </Typography>
                <Box
                  sx={{
                    display: "grid",
                    gridTemplateColumns: "repeat(2, minmax(0, 1fr))",
                    gap: 1,
                  }}
                >
                  <SensorParamField
                    label="speed_of_sound"
                    helperText="1300–1700"
                    value={dvlSpeedOfSound}
                    defaultValue="1500"
                    disabled={dvlConfigApplying}
                    min={1300}
                    max={1700}
                    onChange={setDvlSpeedOfSound}
                  />
                  <SensorParamField
                    label="mounting_rotation_offset"
                    helperText="degrees"
                    value={dvlMountingRotationOffset}
                    defaultValue="0"
                    disabled={dvlConfigApplying}
                    min={-360}
                    max={360}
                    integer={false}
                    onChange={setDvlMountingRotationOffset}
                  />
                  <TextField
                    size="small"
                    type="text"
                    label="range_mode"
                    helperText='e.g. "auto"'
                    FormHelperTextProps={{
                      sx: {
                        fontSize: 10,
                        m: 0,
                        textAlign: "right",
                      },
                    }}
                    value={dvlRangeMode}
                    disabled={dvlConfigApplying}
                    onChange={(e) => setDvlRangeMode(e.target.value)}
                    onBlur={() => {
                      if (!dvlRangeMode.trim()) setDvlRangeMode("auto");
                    }}
                    sx={SENSOR_PARAM_FIELD_SX}
                  />
                  <Box
                    sx={{
                      display: "flex",
                      flexDirection: "row",
                      alignItems: "center",
                      flexWrap: "wrap",
                      gap: 1,
                      gridColumn: "1 / -1",
                    }}
                  >
                    <FormControlLabel
                      control={
                        <Checkbox
                          size="small"
                          checked={dvlAcousticEnabled}
                          disabled={dvlConfigApplying}
                          onChange={(e) => setDvlAcousticEnabled(e.target.checked)}
                        />
                      }
                      label="acoustic_enabled"
                    />
                    <FormControlLabel
                      control={
                        <Checkbox
                          size="small"
                          checked={dvlDarkModeEnabled}
                          disabled={dvlConfigApplying}
                          onChange={(e) => setDvlDarkModeEnabled(e.target.checked)}
                        />
                      }
                      label="dark_mode_enabled"
                    />
                  </Box>
                </Box>
                <Button
                  variant="contained"
                  onClick={() => void applyDvlConfig()}
                  disabled={dvlConfigApplying}
                  sx={{
                    width: "fit-content",
                    bgcolor: dvlConfigApplying ? "#fb8c00" : dvlConfigDone ? "#43a047" : "#ffeb3b",
                    color: dvlConfigApplying || dvlConfigDone ? "#fff" : "rgba(0,0,0,0.87)",
                    "&:hover": {
                      bgcolor: dvlConfigApplying ? "#ef6c00" : dvlConfigDone ? "#388e3c" : "#fdd835",
                    },
                  }}
                >
                  {dvlConfigApplying ? "APPLYING…" : dvlConfigDone ? "CONFIG APPLIED" : "APPLY CONFIG"}
                </Button>
              </Box>
            </Box>
              )}

              {sensorConfigTab === 1 && (
            <Box
              sx={{
                flex: 1,
                minHeight: 0,
                overflow: "auto",
                p: 2,
                display: "flex",
                flexDirection: "column",
                gap: 2,
              }}
            >
              <Paper
                variant="outlined"
                sx={{
                  p: 2,
                  borderRadius: 2,
                  display: "flex",
                  flexDirection: "column",
                  gap: 1.25,
                  bgcolor: "rgba(255,255,255,0.02)",
                }}
              >
                <Box sx={{ display: "flex", alignItems: "center", justifyContent: "space-between", gap: 1 }}>
                  <Typography variant="subtitle2" sx={{ fontWeight: 700, letterSpacing: 0.4 }}>
                    1 · Prepare mag mode
                  </Typography>
                  {sbgMagReady && <Chip size="small" color="success" label="Ready" />}
                </Box>
                <Typography variant="body2" color="text.secondary">
                  Starts the 2D mag-calib node on <code>/dev/sbg</code>. Sensors SBG must be Off.
                </Typography>
                <Button
                  variant="contained"
                  disabled={sbgBusy !== null}
                  onClick={() => void runSbgMagAction("prepare")}
                  sx={{
                    width: "fit-content",
                    bgcolor: sbgMagReady ? "#43a047" : "#ffeb3b",
                    color: sbgMagReady ? "#fff" : "rgba(0,0,0,0.87)",
                    "&:hover": { bgcolor: sbgMagReady ? "#388e3c" : "#fdd835" },
                  }}
                >
                  {sbgBusy === "prepare" ? "PREPARING…" : sbgMagReady ? "MAG MODE READY" : "PREPARE"}
                </Button>
                {sbgMagPrepareWarn && (
                  <Alert severity="warning" sx={{ py: 0.5 }}>
                    SBG ROS2 driver is On (Sensors tab). Turn SBG Off first, then press PREPARE again.
                  </Alert>
                )}
              </Paper>

              <Paper
                variant="outlined"
                sx={{
                  p: 2,
                  borderRadius: 2,
                  display: "flex",
                  flexDirection: "column",
                  gap: 1.5,
                  bgcolor: "rgba(255,255,255,0.02)",
                }}
              >
                <Typography variant="subtitle2" sx={{ fontWeight: 700, letterSpacing: 0.4 }}>
                  2 · Calibrate
                </Typography>
                <Box sx={{ display: "flex", gap: 1, flexWrap: "wrap" }}>
                  <Button
                    variant="contained"
                    disabled={sbgBusy !== null || !sbgMagReady || sbgMagMapping}
                    onClick={() => void runSbgMagAction("start")}
                    sx={{
                      width: "fit-content",
                      bgcolor: sbgMagMapping ? "#fb8c00" : "#ffeb3b",
                      color: sbgMagMapping ? "#fff" : "rgba(0,0,0,0.87)",
                      "&:hover": { bgcolor: sbgMagMapping ? "#ef6c00" : "#fdd835" },
                    }}
                  >
                    {sbgBusy === "start" ? "STARTING…" : sbgMagMapping ? "MAPPING…" : "START CALIBRATION"}
                  </Button>
                  <Button
                    variant="contained"
                    disabled={sbgBusy !== null || !sbgMagMapping}
                    onClick={() => void runSbgMagAction("finish")}
                    sx={{
                      width: "fit-content",
                      bgcolor: sbgMagComputed ? "#43a047" : "#ffeb3b",
                      color: sbgMagComputed ? "#fff" : "rgba(0,0,0,0.87)",
                      "&:hover": { bgcolor: sbgMagComputed ? "#388e3c" : "#fdd835" },
                    }}
                  >
                    {sbgBusy === "finish" ? "FINISHING…" : sbgMagComputed ? "COMPUTED" : "FINISH CALIBRATION"}
                  </Button>
                </Box>
                {sbgMagMapping && (
                  <Alert severity="info">
                    Now rotate the AUV through several full yaw circles on level ground (keep roll/pitch small), then
                    press <b>FINISH CALIBRATION</b>.
                  </Alert>
                )}
                {sbgMagReport && (
                  <SbgMagCalibReport
                    reportText={sbgMagReport}
                    busy={sbgBusy === "save"}
                    saved={sbgMagSaved}
                    canSave={sbgMagComputed}
                    onSave={() => void runSbgMagAction("save")}
                    onDiscard={() => {
                      setSbgMagReport("");
                      setSbgMagComputed(false);
                      appendLog("[sbg mag] discarded calibration report (not saved to device)\n\n");
                    }}
                  />
                )}
              </Paper>
              </Box>
              )}

              {sensorConfigTab === 2 && (
            <Box sx={{ p: 2, display: "flex", flexDirection: "column", gap: 2, overflow: "hidden", flex: 1, minHeight: 0 }}>
              <Box
                sx={{
                  display: "flex",
                  alignItems: "center",
                  gap: 1,
                  flexWrap: "wrap",
                  pb: 1,
                  borderBottom: "1px solid",
                  borderColor: "divider",
                }}
              >
                <FiberManualRecordIcon
                  sx={{ fontSize: 14, color: gsModemRunning ? "success.main" : "error.main" }}
                />
                <Typography variant="body2" sx={{ fontFamily: "monospace", fontWeight: 700 }}>
                  PC MODEM (role a)
                </Typography>
                <Chip
                  size="small"
                  label={gsModemRunning ? "ACTIVE" : "INACTIVE"}
                  color={gsModemRunning ? "success" : "default"}
                  sx={{ fontFamily: "monospace", fontSize: 11 }}
                />
                <Typography variant="caption" sx={{ opacity: 0.75, fontFamily: "monospace" }}>
                  {gsModemPort ?? "no /dev/modem"}
                </Typography>
                <Box sx={{ flex: 1 }} />
                <Button
                  size="small"
                  variant={gsModemRunning ? "contained" : "outlined"}
                  color={gsModemRunning ? "success" : "primary"}
                  disabled={gsModemBusy || gsModemRunning || !gsModemDeviceReady}
                  onClick={() => void postGsModem("start")}
                  sx={{ minWidth: 58 }}
                >
                  {gsModemBusy ? "…" : "On"}
                </Button>
                <Button
                  size="small"
                  variant="outlined"
                  color="error"
                  disabled={gsModemBusy || !gsModemRunning}
                  onClick={() => void postGsModem("stop")}
                  sx={{ minWidth: 58 }}
                >
                  {gsModemBusy ? "…" : "Off"}
                </Button>
              </Box>
              <Typography variant="caption" sx={{ opacity: 0.7 }}>
                USB modem on this PC → <code>/gs/modem/…</code>. Vehicle role b is Sensors → MODEM On.
              </Typography>
              <Box sx={{ display: "flex", gap: 1, alignItems: "center" }}>
                <TextField
                  size="small"
                  label="Send (max 8 chars)"
                  value={modemText}
                  inputProps={{ maxLength: 8 }}
                  onChange={(e) => setModemText(e.target.value)}
                  fullWidth
                />
                <Button
                  variant="contained"
                  color="warning"
                  disabled={!!busy || !gsModemRunning}
                  onClick={() => void sendModem("pc")}
                >
                  Send PC
                </Button>
                <Button
                  variant="outlined"
                  color="warning"
                  disabled={!!busy}
                  onClick={() => void sendModem("auv")}
                >
                  Send AUV
                </Button>
              </Box>

              <Box sx={{ display: "flex", gap: 1 }}>
                <Button
                  variant="outlined"
                  disabled={!!busy}
                  onClick={() => {
                    const available = topics.filter((t) => t.includes("/modem/"));
                    ensureModemEchos(available);
                  }}
                >
                  Attach modem topics
                </Button>
                <Typography variant="body2" sx={{ opacity: 0.75, alignSelf: "center" }}>
                  Echo stays open for up to 4 modem topics (auto-adapts as new topics appear).
                </Typography>
              </Box>

              <Paper sx={{ flex: 1, display: "flex", flexDirection: "column", overflow: "hidden" }}>
                <Tabs value={modemTab} onChange={(_e, v) => setModemTab(v)} variant="scrollable">
                  {modemTopics.length ? (
                    modemTopics.map((t) => <Tab key={t} label={t} />)
                  ) : (
                    <Tab label="No modem topics yet" disabled />
                  )}
                </Tabs>
                <Divider />
                <Box
                  component="pre"
                  sx={{
                    flex: 1,
                    m: 0,
                    p: 2,
                    overflow: "auto",
                    fontSize: 12,
                    lineHeight: 1.35
                  }}
                >
                  {modemTopics[modemTab] ? modemLogs[modemTopics[modemTab]] ?? "" : ""}
                </Box>
              </Paper>
            </Box>
              )}

              {sensorConfigTab === 3 && (
            <Box
              sx={{
                flex: 1,
                minHeight: 0,
                overflow: "auto",
                p: 2,
                display: "flex",
                flexDirection: "column",
                gap: 2.5,
              }}
            >
              <Box
                sx={{
                  display: "flex",
                  flexDirection: "column",
                  gap: 1,
                  p: 1.5,
                  borderRadius: 1,
                  border: "1px solid",
                  borderColor: "rgba(255, 235, 59, 0.55)",
                }}
              >
                <Typography variant="subtitle2" sx={{ fontWeight: 700, letterSpacing: 0.4 }}>
                  VIEW UGPS GUI
                </Typography>
                <Button
                  variant="contained"
                  component={Link}
                  href="http://192.168.194.94"
                  target="_blank"
                  rel="noreferrer"
                  sx={{
                    width: "fit-content",
                    bgcolor: "#ffeb3b",
                    color: "rgba(0,0,0,0.87)",
                    "&:hover": { bgcolor: "#fdd835" },
                  }}
                >
                  VIEW UGPS GUI
                </Button>
                <Alert severity="info">
                  Opens the Water Linked UGPS web GUI at{" "}
                  <Link href="http://192.168.194.94" target="_blank" rel="noreferrer">
                    http://192.168.194.94
                  </Link>{" "}
                  (same sensor LAN as this PC).
                </Alert>
              </Box>
            </Box>
              )}
            </Box>
          )}

          {rightTab === 3 && (
            <Box sx={{ display: "flex", flex: 1, overflow: "hidden" }}>
              {/* ── Left half: Record controls ── */}
              <Box sx={{ flex: 1, p: 2, display: "flex", flexDirection: "column", gap: 1, overflow: "auto", borderRight: 1, borderColor: "divider" }}>
                <Typography variant="h6">Record Data</Typography>

                {rosbagChecking ? (
                  <Alert severity="info">Checking for any running ros2 bag record...</Alert>
                ) : rosbagRecording ? (
                  <>
                    <Alert severity="warning">
                      <strong>Record already running.</strong> Click Stop to end the current recording.
                    </Alert>
                    <Box sx={{ display: "flex", gap: 1 }}>
                      <Button variant="contained" color="error" disabled={!!busy} onClick={stopRosbag}>
                        Stop Recording
                      </Button>
                      <Button variant="outlined" disabled={!!busy} onClick={fetchRosbagStatus}>
                        Refresh Status
                      </Button>
                    </Box>
                  </>
                ) : !rosbagSelecting ? (
                  <>
                    <Alert severity="info">No recording is running.</Alert>
                    <Box sx={{ display: "flex", gap: 1 }}>
                      <Button
                        variant="contained"
                        disabled={!!busy}
                        onClick={() => {
                          setRosbagSelecting(true);
                          setRosbagChecked({});
                        }}
                      >
                        Start a New Record
                      </Button>
                      <Button variant="outlined" disabled={!!busy} onClick={fetchRosbagStatus}>
                        Refresh Status
                      </Button>
                    </Box>
                  </>
                ) : (
                  <>
                    <Typography variant="subtitle2">Select topics to record:</Typography>
                    <Box sx={{ display: "flex", gap: 1, mb: 1 }}>
                      <Button
                        size="small"
                        variant="outlined"
                        onClick={() => {
                          const all: Record<string, boolean> = {};
                          topics.forEach((t) => {
                            all[t] = true;
                          });
                          setRosbagChecked(all);
                        }}
                      >
                        Select All
                      </Button>
                      <Button size="small" variant="outlined" onClick={() => setRosbagChecked({})}>
                        Deselect All
                      </Button>
                      <Box sx={{ flex: 1 }} />
                      <Button size="small" variant="text" disabled={!!busy} onClick={() => setRosbagSelecting(false)}>
                        Cancel
                      </Button>
                    </Box>
                    <Box sx={{ flex: 1, overflow: "auto", border: 1, borderColor: "divider", borderRadius: 1, p: 1 }}>
                      {topics.length === 0 ? (
                        <Typography variant="body2" sx={{ opacity: 0.6 }}>
                          No topics in the list yet — open ROS Topics and press Refresh (or start sensors / play a bag).
                        </Typography>
                      ) : (
                        topics.map((t) => (
                          <FormControlLabel
                            key={t}
                            sx={{ display: "flex", ml: 0, mr: 0 }}
                            control={
                              <Checkbox
                                size="small"
                                checked={!!rosbagChecked[t]}
                                onChange={(e) => setRosbagChecked((prev) => ({ ...prev, [t]: e.target.checked }))}
                              />
                            }
                            label={
                              <Typography variant="body2" sx={{ fontFamily: "monospace", fontSize: 12 }}>
                                {t}
                              </Typography>
                            }
                          />
                        ))
                      )}
                    </Box>
                    <Box sx={{ display: "flex", gap: 1, pt: 1 }}>
                      <Button
                        variant="contained"
                        color="success"
                        disabled={!!busy || topics.filter((t) => rosbagChecked[t]).length === 0}
                        onClick={startRosbag}
                      >
                        Start Recording
                      </Button>
                    </Box>
                  </>
                )}
              </Box>

              {/* ── Right half: Previous Records ── */}
              <Box sx={{ flex: 1, display: "flex", flexDirection: "column", overflow: "hidden" }}>
                <Box sx={{ px: 2, pt: 2, pb: 1, display: "flex", alignItems: "center", gap: 1 }}>
                  <Typography variant="h6" sx={{ flex: 1 }}>Previous Records</Typography>
                  <Button size="small" variant="outlined" disabled={rosbagRunsLoading} onClick={fetchRosbagRuns}>
                    Refresh
                  </Button>
                </Box>

                {selectedRun ? (
                  <Box sx={{ flex: 1, display: "flex", flexDirection: "column", overflow: "hidden", px: 2, pb: 2 }}>
                    <Box sx={{ display: "flex", alignItems: "center", mb: 1 }}>
                      <Typography variant="subtitle2" sx={{ fontFamily: "monospace", flex: 1 }}>
                        {selectedRun}/metadata.yaml
                      </Typography>
                      <IconButton size="small" onClick={() => { setSelectedRun(null); setSelectedRunMetadata(""); }}>
                        <CloseIcon fontSize="small" />
                      </IconButton>
                    </Box>
                    <Box
                      sx={{
                        flex: 1,
                        overflow: "auto",
                        borderRadius: 1,
                        "& pre": { margin: "0 !important", minHeight: "100%" },
                      }}
                    >
                      {metadataLoading ? (
                        <Typography variant="body2" sx={{ opacity: 0.6, p: 1.5 }}>Loading metadata...</Typography>
                      ) : (
                        <SyntaxHighlighter
                          language="yaml"
                          style={vscDarkPlus}
                          showLineNumbers
                          wrapLongLines
                          customStyle={{ fontSize: 12, borderRadius: 4 }}
                        >
                          {selectedRunMetadata}
                        </SyntaxHighlighter>
                      )}
                    </Box>
                  </Box>
                ) : (
                  <Box sx={{ flex: 1, overflow: "auto", px: 2, pb: 2 }}>
                    {rosbagRunsLoading ? (
                      <Typography variant="body2" sx={{ opacity: 0.6 }}>Loading runs...</Typography>
                    ) : rosbagRuns.length === 0 ? (
                      <Typography variant="body2" sx={{ opacity: 0.6 }}>No previous recordings found.</Typography>
                    ) : (
                      rosbagRuns.map((run) => (
                        <Box
                          key={run}
                          sx={{
                            display: "flex",
                            alignItems: "center",
                            gap: 1,
                            px: 1.5,
                            py: 0.5,
                            mb: 0.5,
                            borderRadius: 1,
                            border: 1,
                            borderColor: "divider",
                            "&:hover": { bgcolor: "rgba(255,255,255,0.06)" },
                          }}
                        >
                          <Box
                            sx={{ flex: 1, minWidth: 0, cursor: "pointer" }}
                            onClick={() => fetchRunMetadata(run)}
                          >
                            <Typography variant="body2" sx={{ fontFamily: "monospace", fontSize: 13 }}>
                              📁 {run}
                            </Typography>
                            {rosbagNotes[run] ? (
                              <Typography
                                variant="caption"
                                sx={{ opacity: 0.75, display: "block", mt: 0.25 }}
                                noWrap
                                title={rosbagNotes[run]}
                              >
                                {rosbagNotes[run]}
                              </Typography>
                            ) : null}
                          </Box>
                          {bagPlaybackRun === run ? (
                            <>
                              <Button
                                size="small"
                                variant="contained"
                                color="success"
                                disableElevation
                                sx={{
                                  flexShrink: 0,
                                  minWidth: 88,
                                  pointerEvents: "none",
                                  fontWeight: 700,
                                }}
                              >
                                Playing
                              </Button>
                              <Button
                                size="small"
                                variant="outlined"
                                color="error"
                                disabled={rosbagStopBusy}
                                onClick={(e) => {
                                  e.stopPropagation();
                                  void stopRosbagPlayback();
                                }}
                                sx={{ flexShrink: 0, minWidth: 64 }}
                              >
                                {rosbagStopBusy ? "…" : "Stop"}
                              </Button>
                            </>
                          ) : (
                            <Button
                              size="small"
                              variant="outlined"
                              color="primary"
                              disabled={rosbagPlayRun !== null}
                              onClick={(e) => {
                                e.stopPropagation();
                                void playRosbagRun(run);
                              }}
                              sx={{ flexShrink: 0, minWidth: 88 }}
                            >
                              {rosbagPlayRun === run ? "…" : "Play"}
                            </Button>
                          )}
                          <IconButton
                            size="small"
                            aria-label={`Edit label for ${run}`}
                            onClick={(e) => {
                              e.stopPropagation();
                              openRosbagNoteEditor(run);
                            }}
                            sx={{ opacity: 0.85, "&:hover": { opacity: 1 } }}
                          >
                            <EditIcon fontSize="small" />
                          </IconButton>
                          <IconButton
                            size="small"
                            onClick={(e) => {
                              e.stopPropagation();
                              deleteRosbagRun(run);
                            }}
                            sx={{ color: "error.main", opacity: 0.7, "&:hover": { opacity: 1 } }}
                          >
                            <DeleteIcon fontSize="small" />
                          </IconButton>
                        </Box>
                      ))
                    )}
                  </Box>
                )}
              </Box>
            </Box>
          )}

          {rightTab === 4 && (
            <Box sx={{ flex: 1, minHeight: 0, overflow: "hidden", display: "flex", flexDirection: "column" }}>
              <NavigatePanel
                bagPlaybackRun={bagPlaybackRun}
                navRunning={navRunning}
                navStatusView={navStatusView}
                onRefreshNavStatus={refreshNavStatus}
                apiFetch={apiFetch}
                appendLog={appendLog}
                topics={topics}
                sensorRunning={sensorRunning}
                onRefreshTopics={() => refreshTopics({ logErrors: false })}
                offlinePreview={activeDashboardTargetId === DEMO_TARGET_ID}
              />
            </Box>
          )}
          {rightTab === 5 && (
            <Box sx={{ flex: 1, minHeight: 0, overflow: "auto", display: "flex", flexDirection: "column", gap: 1, p: 1 }}>
              {(() => {
                const available = topicSet(topics);
                const chipSx = (ok: boolean) => ({
                  px: 1.25,
                  py: 0.5,
                  borderRadius: 0.75,
                  fontSize: 12,
                  fontWeight: 700,
                  letterSpacing: 0.4,
                  color: "#fff",
                  bgcolor: ok ? "success.main" : "error.main",
                  minWidth: 56,
                  textAlign: "center" as const,
                });
                // Dedupe by label so shared NAV/FS450 chips appear once.
                const seen = new Set<string>();
                const chips = [...SAFETY_INPUT_CHIPS, ...PERCEPTION_INPUT_CHIPS].filter((c) => {
                  if (seen.has(c.label)) return false;
                  seen.add(c.label);
                  return true;
                });
                return (
                  <Box
                    sx={{
                      display: "flex",
                      gap: 1,
                      alignItems: "center",
                      flexWrap: "wrap",
                      flexShrink: 0,
                    }}
                  >
                    {chips.map((c) => (
                      <Box key={c.label} title={c.topic} sx={chipSx(available.has(c.topic))}>
                        {c.label}
                      </Box>
                    ))}
                    <Box sx={{ flex: 1 }} />
                    <Tooltip title="Refresh topics">
                      <IconButton
                        size="small"
                        aria-label="Refresh topics"
                        onClick={() => void refreshTopics({ logErrors: false })}
                        sx={{ color: "rgba(255,255,255,0.75)" }}
                      >
                        <RefreshIcon sx={{ fontSize: 20 }} />
                      </IconButton>
                    </Tooltip>
                  </Box>
                );
              })()}
              <SafetyPanel
                apiFetch={apiFetch}
                appendLog={appendLog}
                topics={topics}
                onRefreshTopics={() => refreshTopics({ logErrors: false })}
                hideInputChips
              />
              <PerceptionPanel
                apiFetch={apiFetch}
                appendLog={appendLog}
                topics={topics}
                onRefreshTopics={() => refreshTopics({ logErrors: false })}
                hideInputChips
              />
            </Box>
          )}
          {rightTab === 6 && (
            <Box sx={{ flex: 1, minHeight: 0, overflow: "hidden", display: "flex", flexDirection: "column" }}>
              <MissionsPanel
                apiFetch={apiFetch}
                appendLog={appendLog}
                navRunning={navRunning}
                controlRunning={control2dRunning}
                otherControlRunning={control3dRunning}
                navStatusView={navStatusView}
                controlStatusView={control2dStatusView}
                onRefreshControlStatus={refreshControlStatus}
                onMissionStarted={() => setTopTab(1)}
                missionTab={missionTab2d}
                onMissionTabChange={setMissionTab2d}
                mode="2d"
              />
            </Box>
          )}
          {rightTab === 7 && (
            <Box sx={{ flex: 1, minHeight: 0, overflow: "hidden", display: "flex", flexDirection: "column" }}>
              <MissionsPanel
                apiFetch={apiFetch}
                appendLog={appendLog}
                navRunning={navRunning}
                controlRunning={control3dRunning}
                otherControlRunning={control2dRunning}
                navStatusView={navStatusView}
                controlStatusView={control3dStatusView}
                onRefreshControlStatus={refreshControlStatus}
                onMissionStarted={() => setTopTab(1)}
                missionTab={missionTab3d}
                onMissionTabChange={setMissionTab3d}
                mode="3d"
              />
            </Box>
          )}
            </Box>

            {/* Drag handle */}
            <Box
              onMouseDown={logCollapsed ? undefined : onStartDragLog}
              sx={{
                cursor: logCollapsed ? "default" : "row-resize",
                bgcolor: "rgba(255,255,255,0.75)",
                "&:hover": { bgcolor: "rgba(255,255,255,0.9)" },
                boxShadow: "0 0 0 1px rgba(255,255,255,0.35)",
                display: "flex",
                justifyContent: "space-between",
                alignItems: "center",
                px: 0.5,
                minHeight: 0,
              }}
            >
              <Typography
                variant="caption"
                sx={{ fontWeight: 700, color: "rgba(0,0,0,0.87)", pl: 0.5, fontSize: 11, lineHeight: 1 }}
              >
                LOGS
              </Typography>
              <Button
                size="small"
                variant="text"
                aria-label={logCollapsed ? "Show log panel" : "Hide log panel"}
                onClick={(e) => {
                  e.stopPropagation();
                  setLogCollapsed((v) => !v);
                }}
                sx={{
                  minWidth: 28,
                  width: 28,
                  height: 20,
                  p: 0,
                  color: "rgba(0,0,0,0.87)",
                  "&:hover": { bgcolor: "rgba(0,0,0,0.08)" },
                }}
              >
                {logCollapsed ? (
                  <ExpandLessIcon sx={{ fontSize: 20, stroke: "currentColor", strokeWidth: 0.6 }} />
                ) : (
                  <ExpandMoreIcon sx={{ fontSize: 20, stroke: "currentColor", strokeWidth: 0.6 }} />
                )}
              </Button>
            </Box>

            {/* Bottom log panel */}
            {!logCollapsed && (
            <Box sx={{ minHeight: 160, display: "flex", flexDirection: "column", overflow: "hidden" }}>
              <Box sx={{ display: "flex", alignItems: "center" }}>
                <Tabs value={bottomTab} onChange={(_e, v) => setBottomTab(v)}>
                  <Tab label="Log" />
                </Tabs>
                <Box sx={{ flex: 1 }} />
                <Button
                  variant="text"
                  onClick={() => setLogText("")}
                  sx={{ mr: 1, whiteSpace: "nowrap" }}
                >
                  Clear log
                </Button>
              </Box>
              <Divider />
              <Box
                component="pre"
                sx={{
                  flex: 1,
                  m: 0,
                  p: 2,
                  overflow: "auto",
                  fontSize: 12,
                  lineHeight: 1.35,
                  opacity: 0.9
                }}
              >
                {logText}
              </Box>
            </Box>
            )}
          </Box>
        </Paper>

        {!camerasCollapsed && (
        <Box
          onMouseDown={() => onStartDragCol(2)}
          role="separator"
          aria-orientation="vertical"
          aria-label="Resize middle and camera panels"
          sx={{
            cursor: "col-resize",
            bgcolor: "rgba(255,255,255,0.45)",
            "&:hover": { bgcolor: "rgba(255,255,255,0.65)" },
            flexShrink: 0,
            boxShadow: "0 0 0 1px rgba(255,255,255,0.35)",
          }}
        />
        )}

        {/* Right panel — Front / Bottom cams (collapses to a thin strip) */}
        {camerasCollapsed ? (
          <Paper
            sx={{
              minWidth: 0,
              display: "flex",
              flexDirection: "column",
              alignItems: "center",
              justifyContent: "flex-start",
              gap: 1,
              py: 1,
              px: 0.25,
              bgcolor: "#1e88e5",
              overflow: "hidden",
            }}
          >
            <Button
              size="small"
              variant="text"
              aria-label="Show camera panel"
              onClick={() => setCamerasCollapsed(false)}
              sx={{
                minWidth: 0,
                px: 0.25,
                py: 0.75,
                color: "#fff",
                display: "flex",
                flexDirection: "column",
                alignItems: "center",
                gap: 0.5,
              }}
            >
              <ChevronLeftIcon sx={{ fontSize: 20 }} />
              <Typography
                variant="caption"
                sx={{ writingMode: "vertical-rl", transform: "rotate(180deg)", fontWeight: 700, fontSize: 11, letterSpacing: 0.5 }}
              >
                CAMERAS
              </Typography>
            </Button>
          </Paper>
        ) : (
        <Paper
          sx={{
            minWidth: 0,
            display: "flex",
            flexDirection: "column",
            overflow: "hidden",
            p: 0.75,
            gap: 0.75,
          }}
        >
          <Box sx={{ display: "flex", alignItems: "center", gap: 0.5, px: 0.25 }}>
            <Typography variant="caption" sx={{ flex: 1, opacity: 0.85, fontWeight: 600 }}>
              CAMERAS
            </Typography>
            <Button
              size="small"
              variant="text"
              onClick={() => {
                setFrontCamErr("");
                setBottomCamErr("");
                setCamStreamEpoch((n) => n + 1);
              }}
              disabled={!webVideoReachable}
              sx={{ minWidth: 0, px: 0.75, fontSize: 11 }}
            >
              Reload
            </Button>
            <Button
              size="small"
              variant="text"
              aria-label="Hide camera panel"
              onClick={() => {
                setMaximizedCam((m) => (m === "Front" || m === "Bottom" ? null : m));
                setCamerasCollapsed(true);
              }}
              sx={{
                minWidth: 32,
                width: 32,
                height: 28,
                p: 0,
                color: "inherit",
                opacity: 0.9,
                "&:hover": { bgcolor: "rgba(255,255,255,0.08)" },
              }}
            >
              <ChevronRightIcon sx={{ fontSize: 22, stroke: "currentColor", strokeWidth: 0.6 }} />
            </Button>
          </Box>
          <Box
            sx={{
              flex: 1,
              minHeight: 0,
              display: "grid",
              gridTemplateRows: "1fr 1fr",
              gap: 0.75,
            }}
          >
            {(
              [
                {
                  label: "Front" as const,
                  topic: FRONT_CAM_TOPIC,
                  url: frontCamUrl,
                  err: frontCamErr,
                  setErr: setFrontCamErr,
                  wantFeed: frontCamWantFeed,
                  showStream: frontCamWantFeed && frontCamFeedReady && !!frontCamUrl,
                  loadingFeed:
                    frontCamWantFeed &&
                    (frontCamLoadingFeed || !frontCamFeedReady || !frontCamUrl),
                  attachKey: frontCamAttachKey,
                  hasFrame: frontCamHasFrame,
                  setHasFrame: setFrontCamHasFrame,
                  udevHint: "/dev/frontcam",
                },
                {
                  label: "Bottom" as const,
                  topic: BOTTOM_CAM_TOPIC,
                  url: bottomCamUrl,
                  err: bottomCamErr,
                  setErr: setBottomCamErr,
                  wantFeed: bottomCamWantFeed,
                  showStream: bottomCamWantFeed && bottomCamFeedReady && !!bottomCamUrl,
                  loadingFeed:
                    bottomCamWantFeed &&
                    (bottomCamLoadingFeed || !bottomCamFeedReady || !bottomCamUrl),
                  attachKey: bottomCamAttachKey,
                  hasFrame: bottomCamHasFrame,
                  setHasFrame: setBottomCamHasFrame,
                  udevHint: "/dev/bottomcam",
                },
              ] as const
            ).map((cam) => (
              <Box
                key={cam.label}
                sx={{
                  minHeight: 0,
                  display: "flex",
                  flexDirection: "column",
                  bgcolor: "rgba(0,0,0,0.45)",
                  borderRadius: 1,
                  overflow: "hidden",
                  border: "1px solid",
                  borderColor: "#42a5f5",
                }}
              >
                <Box
                  sx={{
                    display: "flex",
                    alignItems: "center",
                    gap: 0.25,
                    px: 0.75,
                    py: 0.15,
                    bgcolor: "#1e88e5",
                  }}
                >
                  <Typography
                    variant="caption"
                    sx={{
                      flex: 1,
                      fontFamily: "monospace",
                      fontSize: 11,
                      fontWeight: 700,
                      color: "#fff",
                    }}
                  >
                    {cam.label}
                  </Typography>
                  <IconButton
                    size="small"
                    aria-label={`Maximize ${cam.label} camera`}
                    onClick={() => setMaximizedCam(cam.label)}
                    sx={{ color: "#fff", p: 0.25 }}
                  >
                    <ZoomOutMapRoundedIcon sx={{ fontSize: 18 }} />
                  </IconButton>
                </Box>
                <Box
                  sx={{
                    flex: 1,
                    minHeight: 0,
                    display: "flex",
                    alignItems: "center",
                    justifyContent: "center",
                    position: "relative",
                  }}
                >
                  {cam.loadingFeed ? (
                    <Box sx={{ display: "flex", flexDirection: "column", alignItems: "center", gap: 0.75 }}>
                      <CircularProgress size={18} sx={{ color: "#90caf9" }} />
                      <Typography variant="caption" sx={{ color: "#90caf9", fontWeight: 700, letterSpacing: 0.5 }}>
                        Loading feed…
                      </Typography>
                    </Box>
                  ) : cam.url && cam.showStream ? (
                    <>
                      <img
                        key={cam.attachKey}
                        src={cam.url}
                        alt={`${cam.label} camera`}
                        style={{
                          width: "100%",
                          height: "100%",
                          objectFit: "contain",
                          background: "#000",
                        }}
                        onLoad={() => {
                          cam.setHasFrame(true);
                          cam.setErr("");
                        }}
                        onError={() => {
                          // MJPEG multipart often fires error on brief stalls / reconnects.
                          // Do NOT clear hasFrame — that puts overlays over the last good frame.
                          cam.setErr(
                            `Stream interrupted — check WebVideo + Sensors cam On + udev (${cam.udevHint})`
                          );
                        }}
                      />
                      {cam.label === "Front" && (
                        <YoloDetectionOverlay
                          getRos={getTeleRos}
                          active={cam.showStream && cam.hasFrame}
                        />
                      )}
                    </>
                  ) : cam.wantFeed ? (
                    !webVideoReachable ? (
                      <Typography
                        variant="caption"
                        sx={{ opacity: 0.85, px: 1, textAlign: "center", color: "#ffcc80" }}
                      >
                        WebVideo unreachable — start stack / check port 8080
                      </Typography>
                    ) : (
                      <Box sx={{ display: "flex", flexDirection: "column", alignItems: "center", gap: 0.75 }}>
                        <CircularProgress size={18} sx={{ color: "#90caf9" }} />
                        <Typography variant="caption" sx={{ color: "#90caf9", fontWeight: 700, letterSpacing: 0.5 }}>
                          Loading feed…
                        </Typography>
                      </Box>
                    )
                  ) : cam.err && !cam.err.startsWith("No publishers") ? (
                    <Typography
                      variant="caption"
                      sx={{ opacity: 0.85, px: 1, textAlign: "center", color: "#ffcc80" }}
                    >
                      {cam.err}
                    </Typography>
                  ) : (
                    <Box sx={{ px: 1, textAlign: "center" }}>
                      <Box
                        sx={{
                          display: "flex",
                          alignItems: "center",
                          justifyContent: "center",
                          gap: 0.5,
                          mb: 0.35,
                        }}
                      >
                        <WarningAmberIcon sx={{ color: "#f44336", fontSize: 18 }} />
                        <Typography
                          variant="caption"
                          sx={{ color: "#f44336", fontWeight: 800, letterSpacing: 0.5, fontSize: 12 }}
                        >
                          CAMERA OFF
                        </Typography>
                      </Box>
                      <Typography variant="caption" sx={{ color: "rgba(255,255,255,0.7)", fontSize: 11 }}>
                        Turn ON the camera from Sensors Tab
                      </Typography>
                    </Box>
                  )}
                  {cam.url && cam.showStream && cam.hasFrame && cam.err && (
                    <Typography
                      variant="caption"
                      sx={{
                        position: "absolute",
                        bottom: 4,
                        left: 4,
                        right: 4,
                        color: "#ffb74d",
                        textAlign: "center",
                        fontSize: 10,
                      }}
                    >
                      {cam.err}
                    </Typography>
                  )}
                </Box>
              </Box>
            ))}
          </Box>
        </Paper>
        )}
          </>
        )}
        </Box>
      </Box>
      )}

      {/* Stays mounted (hidden) while another tab is open so the vehicle path keeps being traced. */}
      {(topTab === 1 || Boolean(activeDashboardTargetId)) && (
        <Box
          sx={{
            flex: 1,
            display: topTab === 1 ? "flex" : "none",
            flexDirection: "column",
            overflow: "hidden",
            minHeight: 0,
          }}
        >
          {!activeDashboardTargetId && (
            <Alert severity="info" sx={{ borderRadius: 0 }}>
              Open a dashboard from <b>Connected vehicles</b> on the landing page, then use VISUALIZER.
            </Alert>
          )}
          <Box sx={{ flex: 1, minHeight: 0, overflow: "hidden", position: "relative" }}>
            <PathVisualizationPanel
              key={activeDashboardTargetId ?? "none"}
              topics={topics}
              getRos={getTeleRos}
              apiFetch={apiFetch}
              offlinePreview={activeDashboardTargetId === DEMO_TARGET_ID}
              xboxArmed={teleopArmed.joy}
            />
          </Box>
        </Box>
      )}

      <Dialog
        open={rosbagEditRun !== null}
        onClose={() => {
          if (!rosbagNoteSaving) setRosbagEditRun(null);
        }}
        fullWidth
        maxWidth="sm"
      >
        <DialogTitle sx={{ pr: 6 }}>
          Run label{rosbagEditRun ? ` — ${rosbagEditRun}` : ""}
        </DialogTitle>
        <DialogContent>
          <TextField
            autoFocus
            margin="dense"
            label="What this run is"
            placeholder="e.g. Pool checkout, mission A, DVL tuning"
            fullWidth
            multiline
            minRows={3}
            value={rosbagEditDraft}
            onChange={(e) => setRosbagEditDraft(e.target.value)}
            disabled={rosbagNoteSaving}
          />
        </DialogContent>
        <DialogActions sx={{ px: 3, pb: 2 }}>
          <Button onClick={() => setRosbagEditRun(null)} disabled={rosbagNoteSaving}>
            Cancel
          </Button>
          <Button variant="contained" onClick={() => void saveRosbagNote()} disabled={rosbagNoteSaving}>
            {rosbagNoteSaving ? "Saving…" : "Save"}
          </Button>
        </DialogActions>
      </Dialog>

      {/* Terminals are always mounted so WS connections + history survive tab switches */}
      <TerminalSplitPane visible={topTab === 2} mounted={termsMounted} wsBase={wsBase} targetId={currentTargetId} />
    </Box>
  );
}
