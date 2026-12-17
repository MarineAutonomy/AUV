import type { ConnectConfig } from "ssh2";

/** In-vehicle HTTP agent (compose service auv_vehicle_agent). Port unchanged. */
export const VEHICLE_AGENT_PORT = 9123;
/** @deprecated use VEHICLE_AGENT_PORT */
export const SENSOR_AGENT_PORT = VEHICLE_AGENT_PORT;

export type VehicleAgentStatus = Record<string, boolean>;
/** @deprecated use VehicleAgentStatus */
export type SensorAgentStatus = VehicleAgentStatus;

export type UdevMapping = {
  symlink: string;
  realDevice: string | null;
  status: string;
};

type TargetLike = { ssh: ConnectConfig };

/** Fail fast — a hung agent must not delay On/Off by many seconds before SSH fallback. */
const HEALTH_TIMEOUT_MS = 400;
const STATUS_TIMEOUT_MS = 2_500;
const START_STOP_TIMEOUT_MS = 800;
const DEVICES_TIMEOUT_MS = 2_500;
const UDEV_APPLY_TIMEOUT_MS = 10_000;
const STACK_STATUS_TIMEOUT_MS = 1_200;
const STACK_START_TIMEOUT_MS = 12_000;
const STACK_YAML_TIMEOUT_MS = 5_000;
const PERCEPTION_MODELS_TIMEOUT_MS = 12_000;
/** Infrequent DVL/SBG one-shot ROS commands (topic pub / service call). */
const SENSOR_CMD_TIMEOUT_MS = 45_000;
const SENSOR_CMD_LONG_TIMEOUT_MS = 60_000;
const HEALTH_CACHE_MS = 3_000;

const healthCache = new Map<string, { ok: boolean; at: number }>();

function agentBaseUrl(t: TargetLike): string | null {
  const host = t.ssh.host;
  if (!host) return null;
  return `http://${host}:${VEHICLE_AGENT_PORT}`;
}

function cacheKey(t: TargetLike): string {
  return `${t.ssh.host ?? ""}:${VEHICLE_AGENT_PORT}`;
}

async function agentFetch(
  t: TargetLike,
  path: string,
  init?: RequestInit,
  timeoutMs = STATUS_TIMEOUT_MS
): Promise<{ ok: boolean; status: number; json: any }> {
  const base = agentBaseUrl(t);
  if (!base) return { ok: false, status: 0, json: null };
  const ac = new AbortController();
  const timer = setTimeout(() => ac.abort(), timeoutMs);
  try {
    const r = await fetch(`${base}${path}`, {
      ...init,
      signal: ac.signal,
      headers: {
        Accept: "application/json",
        ...(init?.headers ?? {}),
      },
    });
    const json = await r.json().catch(() => null);
    return { ok: r.ok, status: r.status, json };
  } catch {
    return { ok: false, status: 0, json: null };
  } finally {
    clearTimeout(timer);
  }
}

export async function vehicleAgentHealthy(t: TargetLike): Promise<boolean> {
  const key = cacheKey(t);
  const cached = healthCache.get(key);
  const now = Date.now();
  if (cached && now - cached.at < HEALTH_CACHE_MS) return cached.ok;

  const r = await agentFetch(t, "/health", undefined, HEALTH_TIMEOUT_MS);
  const ok = r.ok && !!r.json?.ok;
  healthCache.set(key, { ok, at: now });
  return ok;
}

/** @deprecated use vehicleAgentHealthy */
export const sensorAgentHealthy = vehicleAgentHealthy;

/** Mark agent dead in cache so the next calls skip straight to SSH briefly. */
function markAgentDown(t: TargetLike) {
  healthCache.set(cacheKey(t), { ok: false, at: Date.now() });
}

function markAgentUp(t: TargetLike) {
  healthCache.set(cacheKey(t), { ok: true, at: Date.now() });
}

export async function vehicleAgentAllStatus(
  t: TargetLike
): Promise<VehicleAgentStatus | null> {
  if (!(await vehicleAgentHealthy(t))) return null;
  const r = await agentFetch(t, "/sensors/status", undefined, STATUS_TIMEOUT_MS);
  if (!r.ok || !r.json?.status || typeof r.json.status !== "object") {
    // A slow status poll is not a dead agent. Marking it down made the Symlink tab
    // skip the agent and clear the map for the next few seconds.
    return null;
  }
  markAgentUp(t);
  return r.json.status as VehicleAgentStatus;
}

/** @deprecated use vehicleAgentAllStatus */
export const sensorAgentAllStatus = vehicleAgentAllStatus;

export async function vehicleAgentOneStatus(
  t: TargetLike,
  id: string
): Promise<boolean | null> {
  if (!(await vehicleAgentHealthy(t))) return null;
  const r = await agentFetch(
    t,
    `/sensors/status/${encodeURIComponent(id)}`,
    undefined,
    STATUS_TIMEOUT_MS
  );
  if (!r.ok || typeof r.json?.running !== "boolean") {
    return null;
  }
  markAgentUp(t);
  return r.json.running;
}

/** @deprecated use vehicleAgentOneStatus */
export const sensorAgentOneStatus = vehicleAgentOneStatus;

export async function vehicleAgentStart(
  t: TargetLike,
  id: string,
  body?: Record<string, unknown>
): Promise<{ handled: boolean; result?: { code: number; stdout: string; stderr: string; ok: boolean } }> {
  if (!(await vehicleAgentHealthy(t))) return { handled: false };
  const r = await agentFetch(
    t,
    `/sensors/start/${encodeURIComponent(id)}`,
    {
      method: "POST",
      headers: body ? { "Content-Type": "application/json" } : undefined,
      body: body ? JSON.stringify(body) : undefined,
    },
    START_STOP_TIMEOUT_MS
  );
  // Device-not-ready (409) is a real answer — do not fall back to SSH and start anyway.
  if (r.status === 409) {
    markAgentUp(t);
    const err = String(r.json?.stderr ?? r.json?.error ?? `${id}: device symlink not active`);
    return {
      handled: true,
      result: { code: 1, stdout: "", stderr: err, ok: false },
    };
  }
  if (!r.ok) {
    markAgentDown(t);
    return { handled: false };
  }
  markAgentUp(t);
  return {
    handled: true,
    result: {
      code: 0,
      stdout: `via vehicle-agent start ${id}\n`,
      stderr: "",
      ok: true,
    },
  };
}

/** @deprecated use vehicleAgentStart */
export const sensorAgentStart = vehicleAgentStart;

export async function vehicleAgentStop(
  t: TargetLike,
  id: string
): Promise<{ handled: boolean; result?: { code: number; stdout: string; stderr: string; ok: boolean } }> {
  if (!(await vehicleAgentHealthy(t))) return { handled: false };
  const r = await agentFetch(
    t,
    `/sensors/stop/${encodeURIComponent(id)}`,
    { method: "POST" },
    START_STOP_TIMEOUT_MS
  );
  if (!r.ok) {
    markAgentDown(t);
    return { handled: false };
  }
  markAgentUp(t);
  return {
    handled: true,
    result: {
      code: 0,
      stdout: `via vehicle-agent stop ${id}\n`,
      stderr: "",
      ok: true,
    },
  };
}

/** @deprecated use vehicleAgentStop */
export const sensorAgentStop = vehicleAgentStop;

export async function vehicleAgentActivate(
  t: TargetLike
): Promise<{ handled: boolean; result?: { code: number; stdout: string; stderr: string; ok: boolean } }> {
  if (!(await vehicleAgentHealthy(t))) return { handled: false };
  const r = await agentFetch(t, "/sensors/activate", { method: "POST" }, START_STOP_TIMEOUT_MS);
  if (!r.ok) {
    markAgentDown(t);
    return { handled: false };
  }
  markAgentUp(t);
  return {
    handled: true,
    result: {
      code: 0,
      stdout: "via vehicle-agent activate\n",
      stderr: "",
      ok: true,
    },
  };
}

/** @deprecated use vehicleAgentActivate */
export const sensorAgentActivate = vehicleAgentActivate;

export async function vehicleAgentDeactivate(
  t: TargetLike
): Promise<{ handled: boolean; result?: { code: number; stdout: string; stderr: string; ok: boolean } }> {
  if (!(await vehicleAgentHealthy(t))) return { handled: false };
  const r = await agentFetch(t, "/sensors/deactivate", { method: "POST" }, START_STOP_TIMEOUT_MS);
  if (!r.ok) {
    markAgentDown(t);
    return { handled: false };
  }
  markAgentUp(t);
  return {
    handled: true,
    result: {
      code: 0,
      stdout: "via vehicle-agent deactivate\n",
      stderr: "",
      ok: true,
    },
  };
}

/** @deprecated use vehicleAgentDeactivate */
export const sensorAgentDeactivate = vehicleAgentDeactivate;

export type EthernetEndpoint = {
  name: string;
  host: string;
  status: string;
};

export type EthernetDevice = {
  id: string;
  label: string;
  status: string;
  endpoints: EthernetEndpoint[];
};

export async function vehicleAgentUsbDevices(
  t: TargetLike
): Promise<{ handled: boolean; devices?: string[]; error?: string }> {
  if (!(await vehicleAgentHealthy(t))) return { handled: false };
  const r = await agentFetch(t, "/devices/usb", undefined, DEVICES_TIMEOUT_MS);
  if (!r.ok || !Array.isArray(r.json?.devices)) {
    markAgentDown(t);
    return { handled: false };
  }
  markAgentUp(t);
  return { handled: true, devices: r.json.devices.map(String) };
}

export async function vehicleAgentEthernetDevices(
  t: TargetLike
): Promise<{ handled: boolean; devices?: EthernetDevice[] }> {
  if (!(await vehicleAgentHealthy(t))) return { handled: false };
  // Pings can take ~1s each; allow a bit more than USB list.
  const r = await agentFetch(t, "/devices/ethernet", undefined, 4_000);
  if (!r.ok || !Array.isArray(r.json?.devices)) {
    markAgentDown(t);
    return { handled: false };
  }
  markAgentUp(t);
  const devices: EthernetDevice[] = r.json.devices.map((d: any) => ({
    id: String(d?.id ?? ""),
    label: String(d?.label ?? d?.id ?? ""),
    status: String(d?.status ?? "inactive"),
    endpoints: Array.isArray(d?.endpoints)
      ? d.endpoints.map((e: any) => ({
          name: String(e?.name ?? ""),
          host: String(e?.host ?? ""),
          status: String(e?.status ?? "inactive"),
        }))
      : [],
  }));
  return { handled: true, devices };
}

export async function vehicleAgentUdevMap(
  t: TargetLike
): Promise<{ handled: boolean; mappings?: UdevMapping[] }> {
  if (!(await vehicleAgentHealthy(t))) return { handled: false };
  const r = await agentFetch(t, "/devices/udev-map", undefined, DEVICES_TIMEOUT_MS);
  if (!r.ok || !Array.isArray(r.json?.mappings)) {
    markAgentDown(t);
    return { handled: false };
  }
  markAgentUp(t);
  const mappings: UdevMapping[] = r.json.mappings.map((m: any) => ({
    symlink: String(m?.symlink ?? ""),
    realDevice: m?.realDevice == null || m?.realDevice === "" ? null : String(m.realDevice),
    status: String(m?.status ?? ""),
  }));
  return { handled: true, mappings };
}

function parseAgentUdevMappings(raw: unknown): UdevMapping[] {
  if (!Array.isArray(raw)) return [];
  return raw.map((m: any) => ({
    symlink: String(m?.symlink ?? ""),
    realDevice: m?.realDevice == null || m?.realDevice === "" ? null : String(m.realDevice),
    status: String(m?.status ?? ""),
  }));
}

export async function vehicleAgentApplyUdev(t: TargetLike): Promise<{
  handled: boolean;
  result?: {
    code: number;
    ok: boolean;
    stdout: string;
    stderr: string;
    mappings: UdevMapping[];
  };
}> {
  if (!(await vehicleAgentHealthy(t))) return { handled: false };
  const r = await agentFetch(t, "/devices/udev", { method: "POST" }, UDEV_APPLY_TIMEOUT_MS);
  if (!r.ok || r.json?.ok === false) {
    // Don't mark agent down on apply failure — health may still be fine (sudo/rules error).
    if (r.status === 0) markAgentDown(t);
    return { handled: false };
  }
  markAgentUp(t);
  return {
    handled: true,
    result: {
      code: Number(r.json?.code ?? 0),
      ok: true,
      stdout: String(r.json?.stdout ?? "udev rules applied"),
      stderr: String(r.json?.stderr ?? ""),
      mappings: parseAgentUdevMappings(r.json?.mappings),
    },
  };
}

async function agentJson(
  t: TargetLike,
  path: string,
  init?: RequestInit,
  timeoutMs = STACK_STATUS_TIMEOUT_MS
): Promise<{ handled: boolean; status?: number; json?: any }> {
  if (!(await vehicleAgentHealthy(t))) return { handled: false };
  const r = await agentFetch(t, path, init, timeoutMs);
  if (r.status === 0) {
    markAgentDown(t);
    return { handled: false };
  }
  markAgentUp(t);
  return { handled: true, status: r.status, json: r.json };
}

export async function vehicleAgentNavStatus(t: TargetLike) {
  return agentJson(t, "/nav/status", undefined, STACK_STATUS_TIMEOUT_MS);
}

export async function vehicleAgentNavStart(
  t: TargetLike,
  body: { mode: string; bagName?: string }
) {
  return agentJson(
    t,
    "/nav/start",
    { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) },
    STACK_START_TIMEOUT_MS
  );
}

export async function vehicleAgentNavStop(t: TargetLike) {
  return agentJson(t, "/nav/stop", { method: "POST" }, STACK_START_TIMEOUT_MS);
}

export async function vehicleAgentPerceptionStatus(t: TargetLike) {
  return agentJson(t, "/perception/status", undefined, STACK_STATUS_TIMEOUT_MS);
}

export async function vehicleAgentPerceptionStart(
  t: TargetLike,
  body: { cameraDetector: string; cameraModel?: string }
) {
  return agentJson(
    t,
    "/perception/start",
    { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) },
    STACK_START_TIMEOUT_MS
  );
}

export async function vehicleAgentPerceptionStop(t: TargetLike) {
  return agentJson(t, "/perception/stop", { method: "POST" }, STACK_START_TIMEOUT_MS);
}

export async function vehicleAgentSafetyStatus(t: TargetLike) {
  return agentJson(t, "/safety/status", undefined, STACK_STATUS_TIMEOUT_MS);
}

export async function vehicleAgentSafetyStart(t: TargetLike) {
  return agentJson(t, "/safety/start", { method: "POST" }, STACK_START_TIMEOUT_MS);
}

export async function vehicleAgentSafetyStop(t: TargetLike) {
  return agentJson(t, "/safety/stop", { method: "POST" }, STACK_START_TIMEOUT_MS);
}

export async function vehicleAgentNavIntegrityStatus(t: TargetLike) {
  return agentJson(t, "/nav_integrity/status", undefined, STACK_STATUS_TIMEOUT_MS);
}

export async function vehicleAgentNavIntegrityStart(t: TargetLike) {
  return agentJson(t, "/nav_integrity/start", { method: "POST" }, STACK_START_TIMEOUT_MS);
}

export async function vehicleAgentNavIntegrityStop(t: TargetLike) {
  return agentJson(t, "/nav_integrity/stop", { method: "POST" }, STACK_START_TIMEOUT_MS);
}

/** Registry list + what the running YOLO node loaded (queries ROS params, so allow a few seconds). */
export async function vehicleAgentPerceptionModels(t: TargetLike) {
  return agentJson(t, "/perception/models", undefined, PERCEPTION_MODELS_TIMEOUT_MS);
}

export async function vehicleAgentPerceptionSetModel(t: TargetLike, name: string) {
  return agentJson(
    t,
    "/perception/model",
    { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ name }) },
    PERCEPTION_MODELS_TIMEOUT_MS
  );
}

export async function vehicleAgentPerceptionGeometryGet(t: TargetLike) {
  return agentJson(t, "/perception/geometry", undefined, STACK_YAML_TIMEOUT_MS);
}

export async function vehicleAgentPerceptionGeometrySet(t: TargetLike, body: unknown) {
  return agentJson(
    t,
    "/perception/geometry",
    { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) },
    STACK_YAML_TIMEOUT_MS
  );
}

export type CalibratedCamera = "frontcam" | "bottomcam";

/** Intrinsics are stored per camera and image size: calibration/<camera>/<W>x<H>.yaml on the vehicle. */
export async function vehicleAgentCameraCalibrationGet(t: TargetLike, cam: CalibratedCamera, size: string) {
  return agentJson(t, `/sensors/calibration/${cam}/${size}`, undefined, STACK_YAML_TIMEOUT_MS);
}

export async function vehicleAgentCameraCalibrationSet(
  t: TargetLike,
  cam: CalibratedCamera,
  size: string,
  body: unknown
) {
  return agentJson(
    t,
    `/sensors/calibration/${cam}/${size}`,
    { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) },
    STACK_YAML_TIMEOUT_MS
  );
}

export async function vehicleAgentEkfGet(t: TargetLike) {
  return agentJson(t, "/nav/ekf-params", undefined, STACK_YAML_TIMEOUT_MS);
}

export async function vehicleAgentEkfSet(t: TargetLike, body: unknown) {
  return agentJson(
    t,
    "/nav/ekf-params",
    { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) },
    STACK_YAML_TIMEOUT_MS
  );
}

export async function vehicleAgentControlStatus(t: TargetLike, is3d: boolean) {
  return agentJson(t, is3d ? "/control3d/status" : "/control2d/status", undefined, STACK_STATUS_TIMEOUT_MS);
}

export async function vehicleAgentControlStart(t: TargetLike, is3d: boolean) {
  return agentJson(
    t,
    is3d ? "/control3d/start" : "/control2d/start",
    { method: "POST" },
    STACK_START_TIMEOUT_MS
  );
}

export async function vehicleAgentControlStop(t: TargetLike, is3d: boolean) {
  return agentJson(
    t,
    is3d ? "/control3d/stop" : "/control2d/stop",
    { method: "POST" },
    STACK_START_TIMEOUT_MS
  );
}

export async function vehicleAgentControlPidGet(t: TargetLike, is3d: boolean) {
  return agentJson(t, is3d ? "/control3d/pid" : "/control2d/pid", undefined, STACK_YAML_TIMEOUT_MS);
}

export async function vehicleAgentControlPidSet(t: TargetLike, is3d: boolean, body: unknown) {
  return agentJson(
    t,
    is3d ? "/control3d/pid" : "/control2d/pid",
    { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) },
    STACK_YAML_TIMEOUT_MS
  );
}

export type MissionKind =
  | "2d_ilos"
  | "2d_los"
  | "2d_station"
  | "2d_goto"
  | "3d_ilos"
  | "3d_los"
  | "3d_depth"
  | "3d_station"
  | "3d_dwell"
  | "3d_circle";

function missionAgentBase(kind: MissionKind): string {
  switch (kind) {
    case "2d_ilos":
      return "/missions/point-tracking";
    case "2d_los":
      return "/missions/point-tracking-los";
    case "2d_station":
      return "/missions/station-keeping";
    case "2d_goto":
      return "/missions/goto-hold";
    case "3d_ilos":
      return "/missions3d/point-tracking";
    case "3d_los":
      return "/missions3d/point-tracking-los";
    case "3d_depth":
      return "/missions3d/depth-control";
    case "3d_station":
      return "/missions3d/station-keeping";
    case "3d_dwell":
      return "/missions3d/dwell";
    case "3d_circle":
      return "/missions3d/circle";
  }
}

export async function vehicleAgentMissionStatus(t: TargetLike, kind: MissionKind) {
  return agentJson(t, `${missionAgentBase(kind)}/status`, undefined, STACK_STATUS_TIMEOUT_MS);
}

export async function vehicleAgentMissionParamsGet(t: TargetLike, kind: MissionKind) {
  return agentJson(t, `${missionAgentBase(kind)}/params`, undefined, STACK_YAML_TIMEOUT_MS);
}

export async function vehicleAgentMissionParamsSet(t: TargetLike, kind: MissionKind, body: unknown) {
  return agentJson(
    t,
    `${missionAgentBase(kind)}/params`,
    { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) },
    STACK_YAML_TIMEOUT_MS
  );
}

export async function vehicleAgentMissionStart(t: TargetLike, kind: MissionKind, body: unknown) {
  return agentJson(
    t,
    `${missionAgentBase(kind)}/start`,
    { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) },
    STACK_START_TIMEOUT_MS
  );
}

export async function vehicleAgentMissionStop(t: TargetLike, kind: MissionKind) {
  return agentJson(t, `${missionAgentBase(kind)}/stop`, { method: "POST" }, STACK_START_TIMEOUT_MS);
}

export async function vehicleAgentRosbagStatus(t: TargetLike) {
  return agentJson(t, "/rosbag/status", undefined, STACK_STATUS_TIMEOUT_MS);
}

export async function vehicleAgentRosbagStart(t: TargetLike, body: { topics: string[] }) {
  return agentJson(
    t,
    "/rosbag/start",
    { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) },
    STACK_START_TIMEOUT_MS
  );
}

export async function vehicleAgentRosbagStop(t: TargetLike) {
  return agentJson(t, "/rosbag/stop", { method: "POST" }, STACK_START_TIMEOUT_MS);
}

export async function vehicleAgentRosbagRuns(t: TargetLike) {
  return agentJson(t, "/rosbag/runs", undefined, STACK_YAML_TIMEOUT_MS);
}

export async function vehicleAgentRosbagLabel(t: TargetLike, name: string, note: string, mission = false) {
  return agentJson(
    t,
    `/rosbag/runs/${encodeURIComponent(name)}/label`,
    { method: "PUT", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ note, mission }) },
    STACK_YAML_TIMEOUT_MS
  );
}

export async function vehicleAgentRosbagMetadata(t: TargetLike, name: string) {
  return agentJson(
    t,
    `/rosbag/runs/${encodeURIComponent(name)}/metadata`,
    undefined,
    STACK_YAML_TIMEOUT_MS
  );
}

export async function vehicleAgentRosbagDelete(t: TargetLike, name: string) {
  return agentJson(
    t,
    `/rosbag/runs/${encodeURIComponent(name)}`,
    { method: "DELETE" },
    STACK_YAML_TIMEOUT_MS
  );
}

export async function vehicleAgentRosbagPlay(t: TargetLike, name: string) {
  return agentJson(
    t,
    `/rosbag/runs/${encodeURIComponent(name)}/play`,
    { method: "POST" },
    STACK_START_TIMEOUT_MS
  );
}

export async function vehicleAgentRosbagPlaybackStop(t: TargetLike) {
  return agentJson(t, "/rosbag/playback/stop", { method: "POST" }, STACK_START_TIMEOUT_MS);
}

export async function vehicleAgentDvlCommand(
  t: TargetLike,
  kind: "calibrate" | "reset"
): Promise<{
  handled: boolean;
  result?: { code: number; stdout: string; stderr: string; response?: unknown };
}> {
  const via = await agentJson(t, `/dvl/${kind}`, { method: "POST" }, SENSOR_CMD_TIMEOUT_MS);
  if (!via.handled || via.json == null) return { handled: false };
  const j = via.json;
  return {
    handled: true,
    result: {
      code: Number(j.code ?? (j.ok ? 0 : 1)),
      stdout: String(j.stdout ?? "") + (j.via ? `\nvia ${j.via}\n` : ""),
      stderr: String(j.stderr ?? j.error ?? ""),
      response: j.response,
    },
  };
}

export async function vehicleAgentDvlConfig(
  t: TargetLike,
  body: Record<string, unknown>
): Promise<{
  handled: boolean;
  result?: { code: number; stdout: string; stderr: string; applied?: string[] };
}> {
  const via = await agentJson(
    t,
    "/dvl/config",
    { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) },
    SENSOR_CMD_TIMEOUT_MS
  );
  if (!via.handled || via.json == null) return { handled: false };
  const j = via.json;
  return {
    handled: true,
    result: {
      code: Number(j.code ?? (j.ok ? 0 : 1)),
      stdout: String(j.stdout ?? "") + (j.via ? `\nvia ${j.via}\n` : ""),
      stderr: String(j.stderr ?? j.error ?? ""),
      applied: Array.isArray(j.applied) ? j.applied.map(String) : undefined,
    },
  };
}

export async function vehicleAgentSbgMag(
  t: TargetLike,
  action: "prepare" | "start" | "finish" | "save" | "restore"
): Promise<{
  handled: boolean;
  result?: {
    code: number;
    stdout: string;
    stderr: string;
    success?: boolean;
    message?: string;
    report?: string;
  };
}> {
  const timeout =
    action === "prepare" || action === "restore" ? SENSOR_CMD_LONG_TIMEOUT_MS : SENSOR_CMD_TIMEOUT_MS;
  const via = await agentJson(t, `/sbg/mag/${action}`, { method: "POST" }, timeout);
  if (!via.handled || via.json == null) return { handled: false };
  const j = via.json;
  return {
    handled: true,
    result: {
      code: Number(j.code ?? (j.ok || j.success ? 0 : 1)),
      stdout: String(j.stdout ?? "") + (j.via ? `\nvia ${j.via}\n` : ""),
      stderr: String(j.stderr ?? j.error ?? ""),
      success: j.success === true || j.ok === true,
      message: j.message != null ? String(j.message) : undefined,
      report: j.report != null ? String(j.report) : undefined,
    },
  };
}
