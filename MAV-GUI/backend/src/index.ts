import http from "node:http";
import net from "node:net";
import path from "node:path";
import fs from "node:fs";
import os from "node:os";
import { exec as execCb, spawn } from "node:child_process";
import { promisify } from "node:util";

const execLocal = promisify(execCb);
import express from "express";
import cors from "cors";
import { WebSocketServer } from "ws";
import { loadConfig } from "./config.js";
import { z } from "zod";
import {
  bashLcInDir,
  buildSshConfig,
  closePersistentSsh,
  execOnce,
  execOnceIndependent,
  execOnceSerialized,
  execOnceWithTimeout,
  execStream,
  getPersistentSsh,
  sshPoolKey,
} from "./ssh.js";
import { Client } from "ssh2";
import type { ConnectConfig } from "ssh2";
import type { ClientChannel } from "ssh2";
import {
  vehicleAgentActivate,
  vehicleAgentAllStatus,
  vehicleAgentApplyUdev,
  vehicleAgentControlPidGet,
  vehicleAgentControlPidSet,
  vehicleAgentControlStart,
  vehicleAgentControlStatus,
  vehicleAgentControlStop,
  vehicleAgentDeactivate,
  vehicleAgentEkfGet,
  vehicleAgentEkfSet,
  vehicleAgentMissionParamsGet,
  vehicleAgentMissionParamsSet,
  vehicleAgentMissionStart,
  vehicleAgentMissionStatus,
  vehicleAgentMissionStop,
  vehicleAgentNavStart,
  vehicleAgentNavStatus,
  vehicleAgentNavStop,
  vehicleAgentCameraCalibrationGet,
  vehicleAgentCameraCalibrationSet,
  vehicleAgentPerceptionGeometryGet,
  vehicleAgentPerceptionGeometrySet,
  vehicleAgentPerceptionModels,
  vehicleAgentPerceptionSetModel,
  vehicleAgentPerceptionStart,
  vehicleAgentPerceptionStatus,
  vehicleAgentPerceptionStop,
  vehicleAgentNavIntegrityStart,
  vehicleAgentNavIntegrityStatus,
  vehicleAgentNavIntegrityStop,
  vehicleAgentSafetyStart,
  vehicleAgentSafetyStatus,
  vehicleAgentSafetyStop,
  vehicleAgentOneStatus,
  vehicleAgentRosbagDelete,
  vehicleAgentRosbagLabel,
  vehicleAgentRosbagMetadata,
  vehicleAgentRosbagPlay,
  vehicleAgentRosbagPlaybackStop,
  vehicleAgentRosbagRuns,
  vehicleAgentRosbagStart,
  vehicleAgentRosbagStatus,
  vehicleAgentRosbagStop,
  vehicleAgentStart,
  vehicleAgentStop,
  vehicleAgentUdevMap,
  vehicleAgentUsbDevices,
  vehicleAgentEthernetDevices,
  vehicleAgentDvlCommand,
  vehicleAgentDvlConfig,
  vehicleAgentSbgMag,
} from "./vehicleAgent.js";
import {
  applyGroundStationImageUpdate,
  currentDockerImage,
  dismissGroundStationImageUpdate,
  ensureCurrentGsContainer,
  getGroundStationSetupStatus,
  startGroundStationSetup,
} from "./groundStationSetup.js";
import {
  dismissAppUpdate,
  getAppUpdateInfo,
  installAppUpdate,
} from "./appUpdate.js";


/** Prefer vehicle-agent JSON; return true if response already sent. */
function sendIfAgent(
  res: import("express").Response,
  via: { handled: boolean; status?: number; json?: any },
  onOk?: (json: any) => void
): boolean {
  if (!via.handled || via.json == null) return false;
  const status = via.status ?? 200;
  if (status < 400 && onOk) onOk(via.json);
  res.status(status).json(via.json);
  return true;
}

const cfg = loadConfig();
const packagedStaticRoot = (process.env.MAV_GUI_STATIC ?? process.env.AUV_GUI_STATIC)?.trim();
const defaultSshConfig = buildSshConfig(cfg);
const backendPortFile = path.resolve(process.cwd(), "..", ".mav_gui_backend_port");

function preferredListenPort(defaultPort: number): number {
  if (defaultPort !== 0) return defaultPort;
  try {
    const raw = fs.readFileSync(backendPortFile, "utf8").trim();
    const p = Number(raw);
    if (Number.isFinite(p) && p > 0 && p <= 65535) return p;
  } catch {}
  return 0;
}

type NetworkMode = "wifi" | "lan";

type TargetSession = {
  id: string;
  ssh: ConnectConfig;
  auvDir: string;
  label: string;
  password?: string;
  containerName: string | null;
  networkMode: NetworkMode;
};

const sessions = new Map<string, TargetSession>();
let activeTargetId: string | null = null;


const app = express();
app.use(express.json());
app.use(
  cors({
    // Packaged app serves UI from same origin (port 8000); reflect request origin.
    origin: packagedStaticRoot ? true : cfg.FRONTEND_ORIGIN,
    credentials: false,
  })
);

function asyncHandler(
  fn: (req: express.Request, res: express.Response) => Promise<void>
): express.RequestHandler {
  return (req, res, next) => {
    fn(req, res).catch(next);
  };
}

const ConnectBody = z.object({
  host: z.string().min(1),
  user: z.string().min(1),
  port: z.number().int().positive().optional(),
  password: z.string().min(1).optional(),
  auvDir: z.string().min(1).optional(),
  networkMode: z.enum(["wifi", "lan"]).optional(),
});

function genTargetId(): string {
  return `${Date.now().toString(36)}-${Math.random().toString(16).slice(2)}`;
}

function defaultTarget(): TargetSession {
  return {
    id: "default",
    ssh: defaultSshConfig,
    auvDir: cfg.JETSON_AUV_DIR,
    label: `${cfg.JETSON_USER}@${cfg.JETSON_HOST}`,
    password: cfg.JETSON_PASSWORD,
    containerName: cfg.DOCKER_CONTAINER as string | null,
    networkMode: "lan",
  };
}

function getTargetIdFromReq(req?: any): string | null {
  if (!req) return null;
  const h = (req.headers?.["x-target-id"] ?? req.headers?.["x-targetid"]) as string | string[] | undefined;
  const fromHeader = Array.isArray(h) ? h[0] : h;

  // Express: req.query exists; ws upgrade: only req.url exists.
  const fromExpressQuery = typeof req.query?.targetId === "string" ? req.query.targetId : null;
  let fromUrl: string | null = null;
  try {
    const u = new URL(String(req.url ?? ""), `http://127.0.0.1:${cfg.BACKEND_PORT}`);
    const v = (u.searchParams.get("targetId") ?? "").trim();
    fromUrl = v ? v : null;
  } catch {}

  const id = (fromHeader ?? fromExpressQuery ?? fromUrl ?? "").trim();
  return id ? id : null;
}

function getTarget(req?: express.Request): TargetSession {
  const requested = getTargetIdFromReq(req);
  const id = requested ?? activeTargetId ?? "";
  if (id && sessions.has(id)) return sessions.get(id)!;
  return defaultTarget();
}

function sshQueueKey(t: TargetSession): string {
  return t.id || "default";
}

function execForTarget(t: TargetSession, command: string, timeoutMs?: number) {
  return execOnceSerialized(sshQueueKey(t), t.ssh, command, timeoutMs);
}

/** Fast status-only SSH — does not wait behind the serialized command queue. */
function execForTargetQuick(t: TargetSession, command: string, timeoutMs: number) {
  return execOnceIndependent(t.ssh, command, timeoutMs);
}

const UDEV_MAP_SEP = "---MAV_UDEV_MAP---";

type UdevMapping = { symlink: string; realDevice: string | null; status: string };

function udevMapRemoteScript(rulesFile: string): string {
  // sed (not grep -P) so this works on BusyBox/minimal hosts too.
  return [
    `symlinks=$(sed -n 's/.*SYMLINK+="\\([^"]*\\)".*/\\1/p' ${shSingleQuote(rulesFile)} 2>/dev/null)`,
    `for dev in $symlinks; do`,
    `  if [ -e "/dev/$dev" ]; then`,
    `    real=$(readlink -f "/dev/$dev" 2>/dev/null || true)`,
    `    echo "$dev|$real|active"`,
    `  else`,
    `    echo "$dev||not_found"`,
    `  fi`,
    `done`,
  ].join("\n");
}

function parseUdevMappings(stdout: string): UdevMapping[] {
  return stdout
    .trim()
    .split("\n")
    .filter(Boolean)
    .map((line) => {
      const [symlink, realDevice, status] = line.split("|");
      return { symlink: `/dev/${symlink}`, realDevice: realDevice || null, status };
    });
}

const COMPOSE_PROJECT = "auv";
const MAIN_CONTAINER_NAME = "auv";
const ROSBRIDGE_CONTAINER_NAME = "auv_rosbridge";
const WEB_VIDEO_SERVER_CONTAINER_NAME = "auv_web_video_server";
const FOXGLOVE_BRIDGE_CONTAINER_NAME = "auv_foxglove_bridge";
const VEHICLE_AGENT_CONTAINER_NAME = "auv_vehicle_agent";
const SIM_BRIDGE_CONTAINER_NAME = "auv_sim_bridge";
/** Old compose name — still force-removed on stack stop. */
const LEGACY_SENSOR_AGENT_CONTAINER_NAME = "auv_sensor_agent";
const SONARVIEW_CONTAINER_NAME = "sonarview";
const SONARVIEW_COMPOSE_FILE = "docker-compose.sonarview.yml";
const FOXGLOVE_BRIDGE_PORT = 8765;

/** Always started with the vehicle stack. */
const CORE_COMPOSE_SERVICES = ["sookshma", "rosbridge", "web_video_server", "vehicle_agent"] as const;

function sonarviewComposeFiles(t: TargetSession): string[] {
  return [
    "docker-compose.yml",
    composeOverrideFilename(t),
    SONARVIEW_COMPOSE_FILE,
  ];
}

function composeFileFlags(t: TargetSession, includeSonarview: boolean): string {
  const files = ["docker-compose.yml", composeOverrideFilename(t)];
  if (includeSonarview) files.push(SONARVIEW_COMPOSE_FILE);
  return files.map((f) => `-f ${f}`).join(" ");
}

function composeArgs(t: TargetSession): string {
  return `${composeProjectFlag()} ${composeFileFlags(t, true)}`;
}

/** Build `docker compose … up -d` service list. Foxglove, SonarView (SonarLink) and sim_bridge are optional. */
function composeUpSpec(
  t: TargetSession,
  opts?: { foxglove?: boolean; sonarview?: boolean; simBridge?: boolean }
): {
  args: string;
  services: string[];
  files: string[];
  foxglove: boolean;
  sonarview: boolean;
  simBridge: boolean;
} {
  const foxglove = opts?.foxglove !== false;
  const sonarview = opts?.sonarview !== false;
  const simBridge = opts?.simBridge !== false;
  const files = ["docker-compose.yml", composeOverrideFilename(t)];
  if (sonarview) files.push(SONARVIEW_COMPOSE_FILE);
  const services: string[] = [...CORE_COMPOSE_SERVICES];
  if (foxglove) services.push("foxglove_bridge");
  if (sonarview) services.push("sonarview");
  if (simBridge) services.push("sim_bridge");
  const fileFlags = files.map((f) => `-f ${f}`).join(" ");
  return {
    args: `${composeProjectFlag()} ${fileFlags}`,
    services,
    files,
    foxglove,
    sonarview,
    simBridge,
  };
}

function devcontainerDir(t: TargetSession): string {
  return `${t.auvDir}/.devcontainer`;
}

function composeFile(t: TargetSession): string {
  return `${devcontainerDir(t)}/docker-compose.yml`;
}

function composeOverrideFilename(t: TargetSession): string {
  return `docker-compose.${t.networkMode === "lan" ? "lan" : "wifi"}.yml`;
}

function composeOverrideFile(t: TargetSession): string {
  return `${devcontainerDir(t)}/${composeOverrideFilename(t)}`;
}

function composeProjectFlag(): string {
  return `-p ${COMPOSE_PROJECT}`;
}

/** Tear down the `auv` compose project (cwd = .devcontainer via bashLcInDir), then force-remove known names. */
function dockerComposeDownAllModes(_t: TargetSession): string {
  const p = composeProjectFlag();
  const names = [
    MAIN_CONTAINER_NAME,
    ROSBRIDGE_CONTAINER_NAME,
    SONARVIEW_CONTAINER_NAME,
    WEB_VIDEO_SERVER_CONTAINER_NAME,
    FOXGLOVE_BRIDGE_CONTAINER_NAME,
    VEHICLE_AGENT_CONTAINER_NAME,
    SIM_BRIDGE_CONTAINER_NAME,
    LEGACY_SENSOR_AGENT_CONTAINER_NAME,
  ]
    .map(shSingleQuote)
    .join(" ");
  // Force-remove first (fast), then compose down with zero grace — UI should not sit on Stopping…
  return [
    `docker rm -f ${names} 2>/dev/null || true`,
    `docker compose ${p} down --remove-orphans -t 0 2>/dev/null || true`,
  ].join(" ; ");
}

function applyNetworkMode(t: TargetSession, mode: NetworkMode | undefined): void {
  if (mode) t.networkMode = mode;
}

function ensureContainerName(t: TargetSession): string {
  if (!t.containerName) t.containerName = MAIN_CONTAINER_NAME;
  return t.containerName;
}

async function isContainerRunning(t: TargetSession, name: string): Promise<boolean> {
  const cmd = `docker inspect --format '{{.State.Running}}' ${shSingleQuote(name)} 2>/dev/null || echo false`;
  const r = await execForTarget(t, cmd);
  return r.stdout.trim() === "true";
}

/** One SSH round-trip for all known stack containers (independent of compose queue). */
async function getStackContainerFlags(t: TargetSession): Promise<{
  mainRunning: boolean;
  rosbridgeRunning: boolean;
  webVideoRunning: boolean;
  vehicleAgentRunning: boolean;
  foxgloveRunning: boolean;
  sonarviewRunning: boolean;
  simBridgeRunning: boolean;
}> {
  const main = ensureContainerName(t);
  const r = await execForTargetQuick(t, `docker ps --format '{{.Names}}'`, 8_000).catch(
    () => ({ stdout: "", code: 1 } as any)
  );
  const running = new Set(
    String(r.stdout ?? "")
      .split(/\r?\n/)
      .map((s) => s.trim())
      .filter(Boolean)
  );
  return {
    mainRunning: running.has(main),
    rosbridgeRunning: running.has(ROSBRIDGE_CONTAINER_NAME),
    webVideoRunning: running.has(WEB_VIDEO_SERVER_CONTAINER_NAME),
    vehicleAgentRunning: running.has(VEHICLE_AGENT_CONTAINER_NAME),
    foxgloveRunning: running.has(FOXGLOVE_BRIDGE_CONTAINER_NAME),
    sonarviewRunning: running.has(SONARVIEW_CONTAINER_NAME),
    simBridgeRunning: running.has(SIM_BRIDGE_CONTAINER_NAME),
  };
}

async function detectContainerName(t: TargetSession): Promise<string | null> {
  const cmd = `bash -lc "grep 'container_name:' ${shSingleQuote(composeFile(t))} 2>/dev/null | head -1 | sed 's/.*container_name: *//'"`;
  const r = await execForTarget(t, cmd);
  const name = r.stdout.trim();
  return name || MAIN_CONTAINER_NAME;
}

async function tcpConnectMs(host: string, port: number, timeoutMs: number): Promise<number | null> {
  const start = Date.now();
  return await new Promise((resolve) => {
    const sock = new net.Socket();
    const done = (ms: number | null) => {
      try {
        sock.destroy();
      } catch {}
      resolve(ms);
    };
    sock.setTimeout(timeoutMs);
    sock.once("connect", () => done(Date.now() - start));
    sock.once("timeout", () => done(null));
    sock.once("error", () => done(null));
    sock.connect(port, host);
  });
}

function shSingleQuote(s: string): string {
  // Safe single-quote for bash: ' -> '"'"'
  return `'${s.replaceAll("'", `'\"'\"'`)}'`;
}

function yamlSingleQuotedString(s: string): string {
  // YAML single-quoted escaping: ' -> ''
  return `'${s.replaceAll("'", "''")}'`;
}

app.get(
  "/api/health",
  asyncHandler(async (req, res) => {
    const id = getTargetIdFromReq(req) ?? activeTargetId;
    const connected = !!(id && sessions.has(id));
    const t = getTarget(req);
    res.json({ ok: true, connected, targetId: id ?? null, target: t.label, auvDir: t.auvDir });
  })
);

async function probeVehiclePower(sess: TargetSession): Promise<{
  targetId: string;
  label: string;
  host: string;
  reachable: boolean;
}> {
  const host = String(sess.ssh.host ?? "");
  const port = (sess.ssh.port as number | undefined) ?? 22;
  if (!host) {
    return { targetId: sess.id, label: sess.label, host, reachable: false };
  }
  const sshTcpMs = await tcpConnectMs(host, port, 1200);
  if (sshTcpMs == null) {
    return { targetId: sess.id, label: sess.label, host, reachable: false };
  }
  const r = await execForTargetQuick(sess, "bash -lc 'echo powered'", 4000).catch(() => null);
  const reachable = !!r && r.code === 0 && String(r.stdout ?? "").includes("powered");
  return { targetId: sess.id, label: sess.label, host, reachable };
}

function vehicleShutdownCommand(sess: TargetSession): string {
  // User-facing action is exactly: sudo shutdown now
  const pw = sess.password;
  if (pw) {
    const pwEsc = String(pw).replaceAll("\\", "\\\\").replaceAll('"', '\\"');
    return `printf "%s\\n" "${pwEsc}" | sudo -S -p '' shutdown now`;
  }
  return "sudo -n shutdown now";
}

function shutdownLooksAccepted(r: { code: number | null; stdout?: string; stderr?: string } | null): boolean {
  if (!r) return true; // SSH often drops as the vehicle powers off.
  const text = `${r.stdout ?? ""}\n${r.stderr ?? ""}`.toLowerCase();
  if (
    text.includes("incorrect password") ||
    text.includes("sorry, try again") ||
    text.includes("a password is required") ||
    text.includes("is not in the sudoers")
  ) {
    return false;
  }
  if (r.code === 0) return true;
  // Connection reset / timeout after the command was issued is expected.
  if (r.code === 124 || r.code === 255 || r.code == null) return true;
  return false;
}

app.get(
  "/api/vehicles/close-check",
  asyncHandler(async (_req, res) => {
    const list = [...sessions.values()];
    const probed = await Promise.all(list.map((sess) => probeVehiclePower(sess)));
    const vehicles = probed.filter((v) => v.reachable);
    res.json({
      ok: true,
      connected: list.length > 0,
      poweredOn: vehicles.length > 0,
      vehicles,
    });
  })
);

app.post(
  "/api/vehicles/shutdown",
  asyncHandler(async (req, res) => {
    const body = z
      .object({
        targetIds: z.array(z.string().min(1)).optional(),
      })
      .parse(req.body ?? {});
    const wanted = body.targetIds?.length
      ? body.targetIds.map((id) => sessions.get(id)).filter((s): s is TargetSession => !!s)
      : [...sessions.values()];

    if (wanted.length === 0) {
      res.status(400).json({ ok: false, stderr: "No connected vehicle to shut down." });
      return;
    }

    const results: { targetId: string; label: string; host: string; ok: boolean; stderr?: string }[] = [];
    for (const sess of wanted) {
      const host = String(sess.ssh.host ?? "");
      const probe = await probeVehiclePower(sess);
      if (!probe.reachable) {
        results.push({
          targetId: sess.id,
          label: sess.label,
          host,
          ok: false,
          stderr: "Vehicle is not reachable.",
        });
        continue;
      }

      // Stop the vehicle stack first, then power the machine off.
      const stopCmd = bashLcInDir(devcontainerDir(sess), dockerComposeDownAllModes(sess));
      const stopR = await execForTarget(sess, stopCmd, 90_000).catch((e) => ({
        ok: false,
        code: 255,
        stdout: "",
        stderr: String(e),
      }));

      const cmd = vehicleShutdownCommand(sess);
      const r = await execForTargetQuick(sess, cmd, 8000).catch((e) => ({
        ok: false,
        code: 255,
        stdout: "",
        stderr: String(e),
      }));
      const ok = shutdownLooksAccepted(r);
      const stopNote =
        stopR && typeof stopR.code === "number" && stopR.code !== 0
          ? `container stop: ${String(stopR.stderr || stopR.stdout || "failed")}`
          : undefined;
      results.push({
        targetId: sess.id,
        label: sess.label,
        host,
        ok,
        stderr: ok ? stopNote : String(r?.stderr || "shutdown failed"),
      });
    }

    const failed = results.filter((x) => !x.ok);
    res.status(failed.length ? 500 : 200).json({
      ok: failed.length === 0,
      results,
      stderr: failed.length ? failed.map((f) => `${f.label}: ${f.stderr}`).join("\n") : undefined,
    });
  })
);

app.post(
  "/api/connect",
  asyncHandler(async (req, res) => {
    const body = ConnectBody.parse(req.body ?? {});
    const ssh: ConnectConfig = {
      host: body.host,
      port: body.port ?? 22,
      username: body.user,
      password: body.password,
      tryKeyboard: true,
      readyTimeout: 20000,
      keepaliveInterval: 5000,
      keepaliveCountMax: 3,
    };
    const auvDir = body.auvDir ?? "/home/timi/AUV";

    // Verify SSH works (no side effects).
    const r = await execOnce(ssh, "bash -lc 'echo connected'");
    if (r.code !== 0) {
      res.status(500).json(r);
      return;
    }

    // Warm / register persistent SSH for this host (subsequent cmds reuse it).
    try {
      await getPersistentSsh(sshPoolKey(ssh), ssh).exec("bash -lc 'true'");
    } catch {
      /* non-fatal — first real command will reconnect */
    }

    const networkMode: NetworkMode = body.networkMode ?? "lan";
    const targetId = genTargetId();
    const sess: TargetSession = {
      id: targetId,
      ssh,
      auvDir,
      label: `${body.user}@${body.host}`,
      password: body.password,
      containerName: null,
      networkMode,
    };
    sessions.set(targetId, sess);
    activeTargetId = targetId;

    // Auto-detect container name + stack status in one phase so the GUI can
    // show "active" immediately without a second round-trip.
    const detected = await detectContainerName(sess).catch(() => MAIN_CONTAINER_NAME);
    sess.containerName = detected ?? MAIN_CONTAINER_NAME;

    const [flags, listOut] = await Promise.all([
      getStackContainerFlags(sess).catch(() => null),
      execForTargetQuick(
        sess,
        `docker ps --format '{"name":"{{.Names}}","image":"{{.Image}}","status":"{{.Status}}","id":"{{.ID}}"}'`,
        8_000
      ).catch(() => null),
    ]);

    let docker: Record<string, unknown> | null = null;
    if (flags) {
      const stackComplete =
        flags.mainRunning &&
        flags.rosbridgeRunning &&
        flags.webVideoRunning &&
        flags.vehicleAgentRunning;
      const stackRunning =
        flags.mainRunning ||
        flags.rosbridgeRunning ||
        flags.webVideoRunning ||
        flags.vehicleAgentRunning ||
        flags.foxgloveRunning ||
        flags.sonarviewRunning ||
        flags.simBridgeRunning;
      const containers: { name: string; image: string; status: string; id: string }[] = [];
      if (listOut && listOut.code === 0) {
        for (const line of String(listOut.stdout ?? "").split(/\r?\n/)) {
          const s = line.trim();
          if (!s) continue;
          try {
            containers.push(JSON.parse(s));
          } catch {
            /* skip bad line */
          }
        }
      }
      docker = {
        running: flags.mainRunning,
        rosbridgeRunning: flags.rosbridgeRunning,
        webVideoRunning: flags.webVideoRunning,
        vehicleAgentRunning: flags.vehicleAgentRunning,
        foxgloveRunning: flags.foxgloveRunning,
        sonarviewRunning: flags.sonarviewRunning,
        simBridgeRunning: flags.simBridgeRunning,
        stackRunning,
        stackComplete,
        containerName: sess.containerName,
        containers,
      };
    }

    res.json({
      ok: true,
      code: 0,
      targetId,
      target: sess.label,
      auvDir: sess.auvDir,
      containerName: detected,
      networkMode: sess.networkMode,
      docker,
    });
  })
);

app.post(
  "/api/disconnect",
  asyncHandler(async (req, res) => {
    const id = getTargetIdFromReq(req);
    if (!id) {
      res.status(400).json({ code: 1, stderr: "missing targetId (use X-Target-Id)" });
      return;
    }
    const sess = sessions.get(id);
    if (sess) closePersistentSsh(sshPoolKey(sess.ssh));
    const existed = sessions.delete(id);
    if (activeTargetId === id) activeTargetId = null;
    res.json({ ok: true, code: 0, targetId: id, deleted: existed });
  })
);

app.get(
  "/api/docker/status",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const containerName = ensureContainerName(t);
    const flags = await getStackContainerFlags(t);
    const anyRunning =
      flags.mainRunning ||
      flags.rosbridgeRunning ||
      flags.webVideoRunning ||
      flags.vehicleAgentRunning ||
      flags.foxgloveRunning ||
      flags.sonarviewRunning ||
      flags.simBridgeRunning;
    const stackComplete =
      flags.mainRunning &&
      flags.rosbridgeRunning &&
      flags.webVideoRunning &&
      flags.vehicleAgentRunning;
    res.json({
      running: flags.mainRunning,
      rosbridgeRunning: flags.rosbridgeRunning,
      webVideoRunning: flags.webVideoRunning,
      vehicleAgentRunning: flags.vehicleAgentRunning,
      foxgloveRunning: flags.foxgloveRunning,
      sonarviewRunning: flags.sonarviewRunning,
      simBridgeRunning: flags.simBridgeRunning,
      stackRunning: anyRunning,
      stackComplete,
      containerName,
      networkMode: t.networkMode,
      composeFiles: sonarviewComposeFiles(t),
      foxglovePort: FOXGLOVE_BRIDGE_PORT,
    });
  })
);

const DockerModeBody = z.object({
  networkMode: z.enum(["wifi", "lan"]).optional(),
  /** Include Foxglove bridge (default true). */
  foxglove: z.boolean().optional(),
  /** Include SonarView / SonarLink sidecar (default true). */
  sonarview: z.boolean().optional(),
  /** Include simulator topic bridge (default true). */
  simBridge: z.boolean().optional(),
});

app.post(
  "/api/docker/start",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const body = DockerModeBody.parse(req.body ?? {});
    applyNetworkMode(t, body.networkMode);
    // Explicit false from GUI = skip; omit/undefined still means include (API default).
    const wantFoxglove = body.foxglove !== false;
    const wantSonarview = body.sonarview !== false;
    const wantSimBridge = body.simBridge !== false;
    const up = composeUpSpec(t, {
      foxglove: wantFoxglove,
      sonarview: wantSonarview,
      simBridge: wantSimBridge,
    });

    const dcDir = devcontainerDir(t);
    const overrideFile = composeOverrideFilename(t);
    const needFiles = ["docker-compose.yml", overrideFile];
    if (wantSonarview) needFiles.push(SONARVIEW_COMPOSE_FILE);

    // Fast path: core stack already up and every requested optional is running.
    // Avoids the old `docker rm -f` + full recreate that made Start feel slow
    // even when containers were already healthy.
    {
      const flags0 = await getStackContainerFlags(t);
      const coreOk =
        flags0.mainRunning &&
        flags0.rosbridgeRunning &&
        flags0.webVideoRunning &&
        flags0.vehicleAgentRunning;
      const optionalsOk =
        (!wantFoxglove || flags0.foxgloveRunning) &&
        (!wantSonarview || flags0.sonarviewRunning) &&
        (!wantSimBridge || flags0.simBridgeRunning);
      if (coreOk && optionalsOk) {
        ensureContainerName(t);
        res.json({
          code: 0,
          stdout: "stack already running — skipped compose up",
          stderr: "",
          alreadyRunning: true,
          containerName: t.containerName,
          networkMode: t.networkMode,
          running: flags0.mainRunning,
          rosbridgeRunning: flags0.rosbridgeRunning,
          webVideoRunning: flags0.webVideoRunning,
          vehicleAgentRunning: flags0.vehicleAgentRunning,
          foxgloveRunning: flags0.foxgloveRunning,
          sonarviewRunning: flags0.sonarviewRunning,
          simBridgeRunning: flags0.simBridgeRunning,
          requestedFoxglove: wantFoxglove,
          requestedSonarview: wantSonarview,
          requestedSimBridge: wantSimBridge,
          stackRunning: true,
          stackComplete: true,
          composeFiles: up.files,
          services: up.services,
          foxglovePort: FOXGLOVE_BRIDGE_PORT,
        });
        return;
      }
    }

    // Idempotent start: compose up reconciles desired state. Only remove the
    // legacy sensor-agent name; never blow away a healthy stack first.
    const sonarPrep = wantSonarview
      ? `mkdir -p "$HOME/SonarView"; export SONARVIEW_USERDATA="$HOME/SonarView"; `
      : "";
    const startScript = [
      needFiles.map((f) => `test -f ${f}`).join(" && ") + " || { echo '__MISSING_COMPOSE__'; exit 2; }",
      `docker rm -f ${shSingleQuote(LEGACY_SENSOR_AGENT_CONTAINER_NAME)} 2>/dev/null || true`,
      `${sonarPrep}docker compose ${up.args} up -d --remove-orphans ${up.services.join(" ")}`,
    ].join(" && ");

    const r = await execForTarget(t, bashLcInDir(dcDir, startScript));
    if (String(r.stdout + r.stderr).includes("__MISSING_COMPOSE__") || r.code === 2) {
      res.status(500).json({
        code: 1,
        stderr:
          `Missing compose files in ${dcDir}. Expected ${needFiles.join(", ")}. ` +
          `Pull latest AUV repo on the Jetson.`,
        stdout: r.stdout,
        networkMode: t.networkMode,
        composeDir: dcDir,
      });
      return;
    }
    if (r.code !== 0) {
      res.status(500).json({
        ...r,
        networkMode: t.networkMode,
        composeDir: dcDir,
        composeFiles: up.files,
        services: up.services,
      });
      return;
    }
    ensureContainerName(t);
    const flags = await getStackContainerFlags(t);
    const anyRunning =
      flags.mainRunning ||
      flags.rosbridgeRunning ||
      flags.webVideoRunning ||
      flags.vehicleAgentRunning ||
      flags.foxgloveRunning ||
      flags.sonarviewRunning ||
      flags.simBridgeRunning;
    const stackComplete =
      flags.mainRunning &&
      flags.rosbridgeRunning &&
      flags.webVideoRunning &&
      flags.vehicleAgentRunning &&
      (!wantFoxglove || flags.foxgloveRunning) &&
      (!wantSonarview || flags.sonarviewRunning) &&
      (!wantSimBridge || flags.simBridgeRunning);
    res.json({
      code: 0,
      stdout: r.stdout,
      stderr: r.stderr,
      containerName: t.containerName,
      networkMode: t.networkMode,
      running: flags.mainRunning,
      rosbridgeRunning: flags.rosbridgeRunning,
      webVideoRunning: flags.webVideoRunning,
      vehicleAgentRunning: flags.vehicleAgentRunning,
      foxgloveRunning: flags.foxgloveRunning,
      sonarviewRunning: flags.sonarviewRunning,
      simBridgeRunning: flags.simBridgeRunning,
      requestedFoxglove: wantFoxglove,
      requestedSonarview: wantSonarview,
      requestedSimBridge: wantSimBridge,
      stackRunning: anyRunning,
      stackComplete,
      composeFiles: up.files,
      services: up.services,
      foxglovePort: FOXGLOVE_BRIDGE_PORT,
    });
  })
);

app.post(
  "/api/docker/stop",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const body = DockerModeBody.parse(req.body ?? {});
    applyNetworkMode(t, body.networkMode);

    const cmd = bashLcInDir(devcontainerDir(t), dockerComposeDownAllModes(t));
    const r = await execForTarget(t, cmd);
    const flags = await getStackContainerFlags(t);
    const anyRunning =
      flags.mainRunning ||
      flags.rosbridgeRunning ||
      flags.webVideoRunning ||
      flags.vehicleAgentRunning ||
      flags.foxgloveRunning ||
      flags.sonarviewRunning ||
      flags.simBridgeRunning;
    res.json({
      ...r,
      networkMode: t.networkMode,
      stackRunning: anyRunning,
      stackComplete: false,
      running: flags.mainRunning,
      foxgloveRunning: flags.foxgloveRunning,
      sonarviewRunning: flags.sonarviewRunning,
      simBridgeRunning: flags.simBridgeRunning,
    });
  })
);

app.get(
  "/api/docker/list",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const fmt = '{"name":"{{.Names}}","image":"{{.Image}}","status":"{{.Status}}","id":"{{.ID}}"}';
    const cmd = `docker ps --format '${fmt}'`;
    const r = await execForTarget(t, cmd);
    if (r.code !== 0) {
      res.status(500).json(r);
      return;
    }
    const containers = r.stdout
      .trim()
      .split("\n")
      .filter(Boolean)
      .map((line) => {
        try { return JSON.parse(line); }
        catch { return null; }
      })
      .filter(Boolean);
    res.json({ containers });
  })
);

const KillBody = z.object({ name: z.string().min(1) });

app.post(
  "/api/docker/kill",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const body = KillBody.parse(req.body ?? {});
    const name = body.name;
    const cmd = `docker kill ${shSingleQuote(name)} 2>/dev/null; docker rm -f ${shSingleQuote(name)} 2>/dev/null; echo done`;
    const r = await execForTarget(t, cmd);
    res.json({ code: 0, name, stdout: r.stdout });
  })
);

app.get(
  "/api/status",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const host = t.ssh.host as string | undefined;
    const port = (t.ssh.port as number | undefined) ?? 22;
    if (!host) {
      res.json({ ok: false, reason: "no-host" });
      return;
    }

    const [sshTcpMs, rosbridgeTcpMs, webVideoTcpMs, foxgloveTcpMs, sonarlinkTcpMs] = await Promise.all([
      tcpConnectMs(host, port, 1200),
      tcpConnectMs(host, 9090, 700),
      tcpConnectMs(host, 8080, 700),
      tcpConnectMs(host, FOXGLOVE_BRIDGE_PORT, 700),
      tcpConnectMs(host, 7077, 700),
    ]);

    res.json({
      ok: sshTcpMs !== null,
      target: t.label,
      host,
      sshPort: port,
      sshTcpMs,
      rosbridgeTcpMs,
      webVideoTcpMs,
      foxgloveTcpMs,
      foxglovePort: FOXGLOVE_BRIDGE_PORT,
      sonarlinkTcpMs,
    });
  })
);

/** Proxy MJPEG from vehicle web_video_server so the browser uses same-origin URLs. */
app.get(
  "/api/camera/stream",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const topic = String(req.query.topic ?? "").trim();
    if (!topic.startsWith("/")) {
      res.status(400).type("text/plain").send("topic must start with /");
      return;
    }
    const host = t.ssh.host as string | undefined;
    if (!host) {
      res.status(400).type("text/plain").send("no vehicle host");
      return;
    }
    // Keep slashes unencoded — some web_video_server builds mishandle %2F.
    const upstreamUrl = `http://${host}:8080/stream?topic=${topic}&type=mjpeg&quality=70`;
    // No idle timeout: MJPEG can pause for seconds while a cam node starts (alias has
    // `sleep 2`) or USB briefly stalls. An idle timeout closes the socket and the
    // browser <img> freezes on the last decoded frame with no error.
    const upstream = http.get(upstreamUrl, { timeout: 0 }, (up) => {
      const code = up.statusCode ?? 502;
      if (code >= 400) {
        res.status(code).type("text/plain").send(`web_video_server returned ${code} for ${topic}`);
        up.resume();
        return;
      }
      res.status(code);
      const ct = up.headers["content-type"];
      if (ct) res.setHeader("content-type", ct);
      res.setHeader("cache-control", "no-cache, no-store, must-revalidate");
      res.setHeader("pragma", "no-cache");
      res.setHeader("connection", "close");
      // Avoid intermediary buffering of multipart JPEG chunks.
      res.setHeader("x-accel-buffering", "no");
      up.pipe(res);
      const tearDown = () => {
        try {
          up.destroy();
        } catch {}
        try {
          upstream.destroy();
        } catch {}
      };
      req.on("close", tearDown);
      res.on("close", tearDown);
    });
    upstream.setTimeout(0);
    req.on("close", () => {
      try {
        upstream.destroy();
      } catch {}
    });
    upstream.on("error", (err) => {
      if (!res.headersSent) {
        res.status(502).type("text/plain").send(`camera proxy error: ${String(err)}`);
      } else {
        try {
          res.end();
        } catch {}
      }
    });
  })
);

/** Check whether a camera image topic has publishers inside the vehicle container. */
app.get(
  "/api/camera/topic_status",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const topic = String(req.query.topic ?? "").trim();
    if (!topic.startsWith("/")) {
      res.status(400).json({ ok: false, error: "topic must start with /" });
      return;
    }
    const c = t.containerName ?? "auv";
    const inner =
      `INFO=$(ros2 topic info ${shSingleQuote(topic)} 2>/dev/null || true); ` +
      `echo "$INFO"; ` +
      `echo "$INFO" | grep -Eq 'Publisher count:[[:space:]]*[1-9]' && echo PUBLISHING || echo NOPUB`;
    // bash -ic loads ~/.bashrc (ROS already sourced) — no sros2.
    const cmd = `docker exec -u mavlab ${shSingleQuote(c)} bash -ic ${shSingleQuote(inner)}`;
    const r = await execForTarget(t, cmd, 15_000).catch(() => ({
      ok: false as const,
      stdout: "",
      stderr: "exec failed",
      code: 255,
    }));
    const publishing = /\bPUBLISHING\b/.test(r.stdout);
    res.json({
      ok: r.ok && r.code === 0,
      topic,
      publishing,
      stdout: r.stdout,
      stderr: r.stderr,
    });
  })
);

async function runDvlCommand(req: express.Request, kind: "calibrate" | "reset") {
  const t = getTarget(req);
  const via = await vehicleAgentDvlCommand(t, kind);
  if (via.handled && via.result) return via.result;
  const c = t.containerName ?? "auv";
  const payload =
    kind === "calibrate"
      ? `{command: calibrate_gyro, parameter_name: '', parameter_value: ''}`
      : `{command: reset_dead_reckoning, parameter_name: '', parameter_value: ''}`;
  const cmd = dockerRos2(
    `ros2 topic pub --once /dvl/config/command dvl_msgs/msg/ConfigCommand "${payload.replaceAll('"', '\\"')}"`,
    c
  );
  return execForTarget(t, cmd);
}

const DvlConfigBody = z.object({
  speed_of_sound: z.coerce.number().int().min(1300).max(1700).optional(),
  acoustic_enabled: z.boolean().optional(),
  dark_mode_enabled: z.boolean().optional(),
  mounting_rotation_offset: z.coerce.number().min(-360).max(360).optional(),
  range_mode: z.string().min(1).max(32).optional(),
});

function dvlSetConfigPayload(name: string, value: string): string {
  const n = name.replaceAll("'", "");
  const v = value.replaceAll("'", "");
  return `{command: set_config, parameter_name: '${n}', parameter_value: '${v}'}`;
}

app.post(
  "/api/dvl/calibrate",
  asyncHandler(async (req, res) => {
    const r = await runDvlCommand(req, "calibrate");
    res.json(r);
  })
);

app.post(
  "/api/dvl/reset",
  asyncHandler(async (req, res) => {
    const r = await runDvlCommand(req, "reset");
    res.json(r);
  })
);

/** Apply DVL device config via /dvl/config/command set_config (requires DVL node running). */
app.post(
  "/api/dvl/config",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const body = DvlConfigBody.parse(req.body ?? {});
    const entries: { name: string; value: string }[] = [];
    if (body.speed_of_sound !== undefined) {
      entries.push({ name: "speed_of_sound", value: String(body.speed_of_sound) });
    }
    if (body.acoustic_enabled !== undefined) {
      entries.push({ name: "acoustic_enabled", value: body.acoustic_enabled ? "true" : "false" });
    }
    if (body.dark_mode_enabled !== undefined) {
      entries.push({ name: "dark_mode_enabled", value: body.dark_mode_enabled ? "true" : "false" });
    }
    if (body.mounting_rotation_offset !== undefined) {
      entries.push({
        name: "mounting_rotation_offset",
        value: String(body.mounting_rotation_offset),
      });
    }
    if (body.range_mode !== undefined) {
      entries.push({ name: "range_mode", value: body.range_mode.trim() });
    }
    if (entries.length === 0) {
      res.status(400).json({ code: 1, stdout: "", stderr: "no config fields provided" });
      return;
    }

    const via = await vehicleAgentDvlConfig(t, body as Record<string, unknown>);
    if (via.handled && via.result) {
      res.json(via.result);
      return;
    }

    const c = t.containerName ?? "auv";
    const pubs = entries
      .map((e) => {
        const payload = dvlSetConfigPayload(e.name, e.value).replaceAll('"', '\\"');
        return `ros2 topic pub --once /dvl/config/command dvl_msgs/msg/ConfigCommand "${payload}"`;
      })
      .join(" && sleep 0.15 && ");
    const cmd = dockerRos2(pubs, c);
    const r = await execForTarget(t, cmd, 45_000);
    res.json({
      ...r,
      applied: entries.map((e) => e.name),
    });
  })
);

function parseTriggerServiceResult(stdout: string, stderr: string): {
  success: boolean;
  message: string;
} {
  const text = `${stdout}\n${stderr}`;
  const successMatch = text.match(/success\s*=\s*(True|False|true|false)/i);
  const messageMatch = text.match(/message\s*=\s*'([^']*)'/);
  const success = successMatch ? /true/i.test(successMatch[1]) : /success=True/i.test(text);
  const message = messageMatch?.[1] ?? text.trim().slice(0, 500);
  return { success, message };
}

/** SBG mag calib — SSH dockerRos2 fallback when vehicle agent is down. */
async function runSbgMagService(
  req: express.Request,
  which: "mag_calibration" | "mag_calibration_save"
) {
  const t = getTarget(req);
  const c = t.containerName ?? "auv";
  const cmd = dockerRos2(`ros2 service call /sbg/${which} std_srvs/srv/Trigger`, c);
  return execForTarget(t, cmd, 45_000);
}

app.post(
  "/api/sbg/mag/prepare",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const via = await vehicleAgentSbgMag(t, "prepare");
    if (via.handled && via.result) {
      res.json(via.result);
      return;
    }
    // SSH fallback: same Sensors-tab status check — do not auto-stop.
    if (await sensorProcessRunning(t, "sbg")) {
      const msg =
        "SBG ROS2 driver is On (Sensors tab). Turn SBG Off first, then press PREPARE again.";
      res.json({ code: 1, stdout: "", stderr: msg, success: false, message: msg });
      return;
    }
    const c = t.containerName ?? "auv";
    const launchInner = "ros2 launch sbg_driver sbg_device_mag_calibration_launch.py";
    const startCmd = `docker exec -d -u mavlab ${c} bash -ic ${shSingleQuote(launchInner)}`;
    const startR = await execForTargetQuick(t, startCmd, 45_000);
    if (startR.code !== 0) {
      res.json({
        ...startR,
        success: false,
        message: startR.stderr || "failed to start sbg_device_mag",
      });
      return;
    }
    await new Promise((r) => setTimeout(r, 2500));
    res.json({
      code: 0,
      stdout: startR.stdout ?? "",
      stderr: startR.stderr ?? "",
      success: true,
      message: "Started sbg_device_mag (2D calib, /dev/sbg). Proceed with START CALIBRATION.",
    });
  })
);

app.post(
  "/api/sbg/mag/start",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const via = await vehicleAgentSbgMag(t, "start");
    if (via.handled && via.result) {
      res.json(via.result);
      return;
    }
    const r = await runSbgMagService(req, "mag_calibration");
    const parsed = parseTriggerServiceResult(r.stdout ?? "", r.stderr ?? "");
    res.json({
      ...r,
      code: r.code === 0 && parsed.success ? 0 : r.code === 0 ? 1 : r.code,
      success: parsed.success,
      message: parsed.message,
    });
  })
);

app.post(
  "/api/sbg/mag/finish",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const via = await vehicleAgentSbgMag(t, "finish");
    if (via.handled && via.result) {
      res.json(via.result);
      return;
    }
    const r = await runSbgMagService(req, "mag_calibration");
    const parsed = parseTriggerServiceResult(r.stdout ?? "", r.stderr ?? "");
    let report = "";
    if (parsed.success) {
      const c = t.containerName ?? "auv";
      const findCmd = dockerRos2(
        `ls -1t /workspaces/mavlab/mag_calib_*.txt /tmp/mag_calib_*.txt 2>/dev/null | head -1 | xargs -r cat`,
        c
      );
      const reportR = await execForTargetQuick(t, findCmd, 15_000).catch(() => null);
      report = (reportR?.stdout ?? "").trim();
    }
    res.json({
      ...r,
      code: r.code === 0 && parsed.success ? 0 : r.code === 0 ? 1 : r.code,
      success: parsed.success,
      message: parsed.message,
      report,
    });
  })
);

app.post(
  "/api/sbg/mag/save",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const via = await vehicleAgentSbgMag(t, "save");
    if (via.handled && via.result) {
      res.json(via.result);
      return;
    }
    const r = await runSbgMagService(req, "mag_calibration_save");
    const parsed = parseTriggerServiceResult(r.stdout ?? "", r.stderr ?? "");
    res.json({
      ...r,
      code: r.code === 0 && parsed.success ? 0 : r.code === 0 ? 1 : r.code,
      success: parsed.success,
      message: parsed.message,
    });
  })
);

app.post(
  "/api/sbg/mag/restore",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const via = await vehicleAgentSbgMag(t, "restore");
    if (via.handled && via.result) {
      res.json(via.result);
      return;
    }
    const c = t.containerName ?? "auv";
    const viaStop = await vehicleAgentStop(t, "sbg");
    if (!(viaStop.handled && viaStop.result)) {
      const inner = `pkill -u mavlab -9 -f ${shSingleQuote("sbg")} >/dev/null 2>&1 || true`;
      await execForTargetQuick(
        t,
        `docker exec -u mavlab ${c} bash -lc "${inner.replaceAll('"', '\\"')}"`,
        20_000
      );
    }
    await new Promise((r) => setTimeout(r, 1000));
    const viaStart = await vehicleAgentStart(t, "sbg");
    if (viaStart.handled && viaStart.result) {
      res.json({
        ...viaStart.result,
        success: viaStart.result.code === 0,
        message:
          viaStart.result.code === 0
            ? "Mag node stopped; normal SBG driver started via vehicle agent."
            : viaStart.result.stderr || "failed to start normal SBG",
      });
      return;
    }
    const launchInner = sensorStartCommand("sbg");
    const startCmd = `docker exec -d -u mavlab ${c} bash -ic ${shSingleQuote(launchInner)}`;
    const startR = await execForTargetQuick(t, startCmd, 45_000);
    res.json({
      ...startR,
      success: startR.code === 0,
      message:
        startR.code === 0
          ? "Mag node stopped; normal SBG driver started."
          : startR.stderr || "failed to start normal SBG",
    });
  })
);

function withSudoPasswordIfAny(
  t: TargetSession,
  cmdInAuvDir: string
): string {
  // If a password was provided, run the whole command under sudo (non-interactive).
  // This prevents scripts that contain `sudo ...` from trying to prompt for a TTY mid-run.
  const pw = t.password;
  if (!pw) return cmdInAuvDir;
  const pwEsc = String(pw).replaceAll("\\", "\\\\").replaceAll('"', '\\"');
  const wrapped = cmdInAuvDir.replaceAll('"', '\\"');
  // -p '' suppresses the "[sudo] password for ..." prompt noise on stderr.
  return `printf "%s\\n" "${pwEsc}" | sudo -S -p '' bash -lc "${wrapped}"`;
}

function dockerRos2(cmd: string, container: string | null = "auv"): string {
  const c = container ?? "auv";
  const prefix =
    "source /opt/ros/humble/setup.bash" +
    " && if [ -f /home/mavlab/ros2_ws/install/setup.bash ]; then source /home/mavlab/ros2_ws/install/setup.bash; fi" +
    " && if [ -f /workspaces/mavlab/code_ws/install/setup.bash ]; then source /workspaces/mavlab/code_ws/install/setup.bash; fi";
  const inner = `${prefix} && ${cmd}`;
  return `docker exec -u mavlab ${c} bash -lc "${inner.replaceAll('"', '\\"')}"`;
}

function dockerRos2Interactive(cmd: string, container: string | null = "auv"): string {
  const c = container ?? "auv";
  const prefix =
    "source /opt/ros/humble/setup.bash" +
    " && if [ -f /home/mavlab/ros2_ws/install/setup.bash ]; then source /home/mavlab/ros2_ws/install/setup.bash; fi" +
    " && if [ -f /workspaces/mavlab/code_ws/install/setup.bash ]; then source /workspaces/mavlab/code_ws/install/setup.bash; fi";
  const inner = `${prefix} && ${cmd}`;
  return `docker exec -it -u mavlab ${c} bash -lc "${inner.replaceAll('"', '\\"')}"`;
}

const ROS_GRAPH_SEP = "---MAV_GRAPH_SEP---";

function dockerRos2GraphList(container: string | null = "auv"): string {
  const c = container ?? "auv";
  const prefix =
    "source /opt/ros/humble/setup.bash" +
    " && if [ -f /home/mavlab/ros2_ws/install/setup.bash ]; then source /home/mavlab/ros2_ws/install/setup.bash; fi" +
    " && if [ -f /workspaces/mavlab/code_ws/install/setup.bash ]; then source /workspaces/mavlab/code_ws/install/setup.bash; fi";
  const inner = `${prefix} && ros2 topic list && printf '\\n${ROS_GRAPH_SEP}\\n' && ros2 node list`;
  return `docker exec -u mavlab ${c} bash -lc "${inner.replaceAll('"', '\\"')}"`;
}

function parseRosGraphOutput(stdout: string): { topics: string[]; nodes: string[] } {
  const parts = stdout.split(/\r?\n---MAV_GRAPH_SEP---\r?\n/);
  const splitLines = (s: string) =>
    s
      .split(/\r?\n/g)
      .map((line) => line.trim())
      .filter(Boolean);
  return {
    topics: splitLines(parts[0] ?? ""),
    nodes: splitLines(parts[1] ?? ""),
  };
}

app.post(
  "/api/sensors/activate",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const viaAgent = await vehicleAgentActivate(t);
    if (viaAgent.handled && viaAgent.result) {
      res.json(viaAgent.result);
      return;
    }
    const cmd = bashLcInDir(t.auvDir, withSudoPasswordIfAny(t, "./activate_sensors.sh"));
    const r = await execForTarget(t, cmd);
    res.json(r);
  })
);

app.post(
  "/api/sensors/deactivate",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const viaAgent = await vehicleAgentDeactivate(t);
    if (viaAgent.handled && viaAgent.result) {
      res.json(viaAgent.result);
      return;
    }
    const cmd = bashLcInDir(t.auvDir, withSudoPasswordIfAny(t, "./deactivate_sensors.sh"));
    const r = await execForTarget(t, cmd);
    res.json(r);
  })
);

type SensorId =
  | "dvl"
  | "sbg"
  | "ping2"
  | "ping360"
  | "frontcam"
  | "bottomcam"
  | "modem"
  | "bar30_ps"
  | "uno_light"
  | "sidescan"
  | "frontscan";

const SENSOR_IDS: SensorId[] = [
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

/** Udev symlink basenames required before On. null = no USB symlink gate (sidescan/frontscan/dvl use ethernet). */
const SENSOR_DEV_SYMLINKS: Record<SensorId, string[] | null> = {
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

async function ethernetPeerActive(
  t: TargetSession,
  peerId: "ss450" | "dvl" | "fs450"
): Promise<boolean> {
  const viaAgent = await vehicleAgentEthernetDevices(t);
  if (viaAgent.handled && viaAgent.devices) {
    const peer = viaAgent.devices.find((d) => d.id === peerId);
    return peer?.status === "active";
  }
  const script =
    peerId === "ss450"
      ? "ping -c 1 -W 1 192.168.194.92 >/dev/null 2>&1 && ping -c 1 -W 1 192.168.194.93 >/dev/null 2>&1"
      : peerId === "fs450"
        ? "ping -c 1 -W 1 192.168.194.90 >/dev/null 2>&1"
        : "ping -c 1 -W 1 192.168.194.95 >/dev/null 2>&1";
  const r = await execForTargetQuick(t, `bash -lc ${shSingleQuote(script)}`, 5_000);
  return r.ok && r.code === 0;
}

async function sensorDeviceReady(t: TargetSession, id: SensorId): Promise<boolean> {
  if (id === "sidescan") return ethernetPeerActive(t, "ss450");
  if (id === "frontscan") return ethernetPeerActive(t, "fs450");
  if (id === "dvl") return ethernetPeerActive(t, "dvl");
  const names = SENSOR_DEV_SYMLINKS[id];
  if (!names || names.length === 0) return true;
  const c = t.containerName ?? "auv";
  const tests = names.map((n) => `test -e /dev/${n}`).join(" || ");
  const cmd = `docker exec ${c} bash -lc ${shSingleQuote(tests)}`;
  const r = await execForTargetQuick(t, cmd, 5_000);
  return r.ok && r.code === 0;
}

function clampSensorInt(v: unknown, def: number, min: number, max: number): number {
  const n = typeof v === "number" ? v : typeof v === "string" ? Number(v) : NaN;
  if (!Number.isFinite(n)) return def;
  return Math.max(min, Math.min(max, Math.round(n)));
}

function clampSensorFloat(v: unknown, def: number, min: number, max: number): number {
  const n = typeof v === "number" ? v : typeof v === "string" ? Number(v) : NaN;
  if (!Number.isFinite(n)) return def;
  return Math.max(min, Math.min(max, n));
}

export type Ping360StartParams = {
  angle_sector?: number;
  /** Head angle (deg, 0 = cable side) a partial angle_sector is centred on. 180 = vehicle front (cable aft). */
  angle_center?: number;
  angle_step?: number;
  range_max?: number;
  /** 0=low, 1=medium, 2=high (ping360_sonar) */
  gain?: number;
};

export type Ping2StartParams = {
  speed?: number;
  gain_num?: number;
  scan_start?: number;
  scan_length?: number;
};

export type CamStartParams = {
  image_width?: number;
  image_height?: number;
  framerate?: number;
};

export type SidescanStartParams = {
  speed_of_sound_mm?: number;
  start_mm?: number;
  length_mm?: number;
  msec_per_ping?: number;
  pulse_len_percent?: number;
  filter_duration_percent?: number;
  gain_index?: number;
  num_results?: number;
};

export type SensorStartParams = Ping360StartParams &
  Ping2StartParams &
  CamStartParams &
  SidescanStartParams;

function parsePing360Params(body: unknown): Ping360StartParams {
  const b = body && typeof body === "object" ? (body as Record<string, unknown>) : {};
  return {
    angle_sector: clampSensorInt(b.angle_sector, 360, 60, 360),
    angle_center: clampSensorInt(b.angle_center, 180, 0, 359),
    angle_step: clampSensorInt(b.angle_step, 1, 1, 20),
    range_max: clampSensorInt(b.range_max, 2, 1, 50),
    gain: clampSensorInt(b.gain, 1, 0, 2),
  };
}

function parsePing2Params(body: unknown): Ping2StartParams {
  const b = body && typeof body === "object" ? (body as Record<string, unknown>) : {};
  return {
    speed: clampSensorInt(b.speed, 1450000, 1400000, 1600000),
    gain_num: clampSensorInt(b.gain_num, 1, 0, 6),
    scan_start: clampSensorInt(b.scan_start, 100, 30, 200),
    scan_length: clampSensorInt(b.scan_length ?? b.scan_lenght, 3000, 2000, 10000),
  };
}

function parseCamParams(body: unknown): CamStartParams {
  const b = body && typeof body === "object" ? (body as Record<string, unknown>) : {};
  let width = clampSensorInt(b.image_width, 640, 160, 1920);
  let height = clampSensorInt(b.image_height, 480, 120, 1080);
  if (Array.isArray(b.image_size) && b.image_size.length >= 2) {
    width = clampSensorInt(b.image_size[0], 640, 160, 1920);
    height = clampSensorInt(b.image_size[1], 480, 120, 1080);
  } else if (typeof b.image_size === "string" && b.image_size.toLowerCase().includes("x")) {
    const [w, h] = b.image_size.toLowerCase().split("x", 2);
    width = clampSensorInt(w.trim(), 640, 160, 1920);
    height = clampSensorInt(h.trim(), 480, 120, 1080);
  }
  return {
    image_width: width,
    image_height: height,
    framerate: clampSensorFloat(b.framerate, 20, 1, 60),
  };
}

function parseSidescanParams(body: unknown): SidescanStartParams {
  const b = body && typeof body === "object" ? (body as Record<string, unknown>) : {};
  return {
    speed_of_sound_mm: clampSensorInt(b.speed_of_sound_mm, 1482000, 1482000, 1500000),
    start_mm: clampSensorInt(b.start_mm, 0, 0, 5000),
    length_mm: clampSensorInt(b.length_mm, 5000, 0, 300000),
    msec_per_ping: clampSensorInt(b.msec_per_ping, 0, 0, 10),
    pulse_len_percent: clampSensorFloat(b.pulse_len_percent, 0.002, 0.002, 0.004),
    filter_duration_percent: clampSensorFloat(b.filter_duration_percent, 0.0015, 0.0015, 0.0016),
    gain_index: clampSensorInt(b.gain_index, -1, -1, 7),
    num_results: clampSensorInt(b.num_results, 600, 200, 1200),
  };
}

function sensorStartParamsFor(id: SensorId, body: unknown): SensorStartParams | undefined {
  if (id === "ping360") return parsePing360Params(body);
  if (id === "ping2") return parsePing2Params(body);
  if (id === "frontcam" || id === "bottomcam") return parseCamParams(body);
  if (id === "sidescan") return parseSidescanParams(body);
  if (id === "frontscan") return parseSidescanParams(body);
  return undefined;
}

function sensorStartCommand(id: SensorId, opts?: SensorStartParams): string {
  // bash -ic already loads ~/.bashrc (humble + workspaces). Do not call sros2/scode again.
  switch (id) {
    case "dvl":
      return "ros2 launch dvl_a50 dvl_a50.launch.py ip_address:='192.168.194.95'";
    case "sbg":
      return "ros2 launch sbg_driver sbg_device_launch.py";
    case "ping2": {
      const p = parsePing2Params(opts ?? {});
      return (
        "ros2 run ping_sonar_ros ping1d_node --ros-args " +
        `-p port:=/dev/ping2 -p speed:=${p.speed} -p gain_num:=${p.gain_num} ` +
        `-p scan_start:=${p.scan_start} -p scan_lenght:=${p.scan_length}`
      );
    }
    case "ping360": {
      const p = parsePing360Params(opts ?? {});
      return (
        "ros2 run ping360_sonar ping360.py --ros-args " +
        `-p device:=/dev/ping360 -p angle_sector:=${p.angle_sector} -p angle_center:=${p.angle_center} ` +
        `-p angle_step:=${p.angle_step} -p range_max:=${p.range_max} -p gain:=${p.gain}`
      );
    }
    case "frontcam": {
      const p = parseCamParams(opts ?? {});
      return (
        "ros2 run v4l2_camera v4l2_camera_node --ros-args " +
        `-r __ns:=/front -p video_device:=/dev/frontcam -p image_size:=[${p.image_width},${p.image_height}] ` +
        `-p framerate:=${p.framerate} -p pixel_format:=YUYV -p output_encoding:=rgb8`
      );
    }
    case "bottomcam": {
      const p = parseCamParams(opts ?? {});
      return (
        "ros2 run v4l2_camera v4l2_camera_node --ros-args " +
        `-r __ns:=/bottom -p video_device:=/dev/bottomcam -p image_size:=[${p.image_width},${p.image_height}] ` +
        `-p framerate:=${p.framerate} -p pixel_format:=YUYV -p output_encoding:=rgb8`
      );
    }
    case "modem":
      return "ros2 run modem_m64 modem_node --ros-args -r __ns:=/auv -p role:=b -p port:=/dev/modem";
    case "bar30_ps":
      return "ros2 run arduino_ps arduino_ps --ros-args -p port:=/dev/arduino_mega";
    case "uno_light":
      return "ros2 run arduino_ps uno_light --ros-args -p port:=/dev/arduino_uno";
    case "sidescan": {
      const p = parseSidescanParams(opts ?? {});
      return (
        "ros2 run sidescan_ros2 sidescan_node --ros-args " +
        "-p sensor_number:=450 " +
        "-p port_ip_address:=192.168.194.92 -p port_port:=51200 " +
        "-p starboard_ip_address:=192.168.194.93 -p starboard_port:=51200 " +
        `-p speed_of_sound_mm:=${p.speed_of_sound_mm} -p start_mm:=${p.start_mm} ` +
        `-p length_mm:=${p.length_mm} -p msec_per_ping:=${p.msec_per_ping} ` +
        `-p pulse_len_percent:=${p.pulse_len_percent} -p filter_duration_percent:=${p.filter_duration_percent} ` +
        `-p gain_index:=${p.gain_index} -p num_results:=${p.num_results}`
      );
    }
    case "frontscan": {
      const p = parseSidescanParams(opts ?? {});
      return (
        "ros2 run frontscan_ros2 frontscan_node --ros-args " +
        "-p sensor_number:=450 " +
        "-p ip_address:=192.168.194.90 -p sonar_port:=51200 " +
        `-p speed_of_sound_mm:=${p.speed_of_sound_mm} -p start_mm:=${p.start_mm} ` +
        `-p length_mm:=${p.length_mm} -p msec_per_ping:=${p.msec_per_ping} ` +
        `-p pulse_len_percent:=${p.pulse_len_percent} -p filter_duration_percent:=${p.filter_duration_percent} ` +
        `-p gain_index:=${p.gain_index} -p num_results:=${p.num_results}`
      );
    }
  }
}

/** Substrings for `pkill -u mavlab -9 -f` — aligned with deactivate_sensors.sh style; ping2/ping360 use distinct patterns (not bare `ping`). */
function sensorStopPattern(id: SensorId): string {
  switch (id) {
    case "dvl":
      return "dvl_a50";
    case "sbg":
      // Driver processes only — bare "sbg" matches HTTP paths like /api/sbg/...
      return "sbg_device|sbg_driver|sbg_device_launch|sbg_device_mag|mag_calibration";
    case "ping2":
      return "ping1d_node";
    case "ping360":
      return "ping360.py";
    case "frontcam":
      // Kill anything still bound to the device path (incl. stuck wrappers).
      return "video_device:=/dev/frontcam";
    case "bottomcam":
      return "video_device:=/dev/bottomcam";
    case "modem":
      return "modem_node";
    case "bar30_ps":
      // Installed child is .../arduino_ps/arduino_ps. Do not match uno_light or the status URL.
      return "arduino_ps/arduino_ps|arduino_ps arduino_ps";
    case "uno_light":
      return "arduino_ps/uno_light|arduino_ps uno_light|uno_light.py";
    case "sidescan":
      return "sidescan_ros2|sidescan_node|sidescan.launch";
    case "frontscan":
      return "frontscan_node|frontscan_ros2";
  }
}

/** Match for status / already-running. Prefer device/ns markers; never trust probe shells. */
function sensorDetectPattern(id: SensorId): string {
  switch (id) {
    case "frontcam":
      // Fixed substring (no `.*`) — some pgrep builds mishandle complex EREs.
      // Real node always has this device path (see Dockerfile_timi alias).
      return "video_device:=/dev/frontcam";
    case "bottomcam":
      return "video_device:=/dev/bottomcam";
    default:
      return sensorStopPattern(id);
  }
}

/** One-sensor pgrep check (for start skip / single-id status). */
function sensorStatusProbeOne(id: SensorId): string {
  const pattern = sensorDetectPattern(id);
  if (id === "frontcam" || id === "bottomcam") {
    const ns = id === "frontcam" ? "__ns:=/front" : "__ns:=/bottom";
    // Require a live v4l2 node — exclude sleep/bash wrappers that embed the same argv text.
    return (
      `if pgrep -u mavlab -af ${shSingleQuote("v4l2_camera")} 2>/dev/null ` +
      `| grep -E ${shSingleQuote("v4l2_camera_node|v4l2_camera ")} ` +
      `| grep -F ${shSingleQuote(ns)} ` +
      `| grep -vE ${shSingleQuote("pgrep|curl|wget|bash -lc|bash -ic|bash -c|docker exec|sleep ")} | grep -q .; ` +
      `then echo running; else echo stopped; fi`
    );
  }
  // Sensors SBG = normal driver only (exclude sbg_device_mag / mag_calibration).
  if (id === "sbg") {
    return (
      `if pgrep -u mavlab -af ${shSingleQuote("sbg")} 2>/dev/null ` +
      `| grep -vE ${shSingleQuote("pgrep|curl|wget|bash -lc|bash -ic|docker exec|sbg_device_mag|mag_calibration")} ` +
      `| grep -E ${shSingleQuote("sbg_device_launch|sbg_driver|sbg_device")} | grep -q .; ` +
      `then echo running; else echo stopped; fi`
    );
  }
  return (
    `if pgrep -u mavlab -af ${shSingleQuote(pattern)} 2>/dev/null ` +
    `| grep -vE ${shSingleQuote("pgrep|curl|wget|bash -lc|bash -ic|docker exec")} | grep -q .; ` +
    `then echo running; else echo stopped; fi`
  );
}

async function sensorProcessRunning(
  t: TargetSession,
  id: SensorId
): Promise<boolean> {
  const viaAgent = await vehicleAgentOneStatus(t, id);
  if (viaAgent !== null) return viaAgent;

  const c = t.containerName ?? "auv";
  const inner = sensorStatusProbeOne(id);
  const cmd = `docker exec -u mavlab ${c} bash -lc "${inner.replaceAll('"', '\\"')}"`;
  // Independent SSH so lights can update while activate/start is still on the queue.
  const r = await execForTargetQuick(t, cmd, 8_000).catch(() => ({
    ok: false as const,
    stdout: "",
    stderr: "error",
    code: 255,
  }));
  if (!r.ok || r.code !== 0) return false;
  return /\brunning\b/.test(String(r.stdout ?? ""));
}

function sensorStatusProbeInner(): string {
  const checks = SENSOR_IDS.map((id) => {
    const pattern = sensorDetectPattern(id);
    if (id === "frontcam" || id === "bottomcam") {
      const ns = id === "frontcam" ? "__ns:=/front" : "__ns:=/bottom";
      return (
        `if pgrep -u mavlab -af ${shSingleQuote("v4l2_camera")} 2>/dev/null ` +
        `| grep -E ${shSingleQuote("v4l2_camera_node|v4l2_camera ")} ` +
        `| grep -F ${shSingleQuote(ns)} ` +
        `| grep -vE ${shSingleQuote("pgrep|curl|wget|bash -lc|bash -ic|bash -c|docker exec|sleep ")} | grep -q .; ` +
        `then echo ${id}:running; else echo ${id}:stopped; fi`
      );
    }
    if (id === "sbg") {
      return (
        `if pgrep -u mavlab -af ${shSingleQuote("sbg")} 2>/dev/null ` +
        `| grep -vE ${shSingleQuote("pgrep|curl|wget|bash -lc|bash -ic|docker exec|sbg_device_mag|mag_calibration")} ` +
        `| grep -E ${shSingleQuote("sbg_device_launch|sbg_driver|sbg_device")} | grep -q .; ` +
        `then echo ${id}:running; else echo ${id}:stopped; fi`
      );
    }
    return (
      `if pgrep -u mavlab -af ${shSingleQuote(pattern)} 2>/dev/null ` +
      `| grep -vE ${shSingleQuote("pgrep|curl|wget|bash -lc|bash -ic|docker exec")} | grep -q .; ` +
      `then echo ${id}:running; else echo ${id}:stopped; fi`
    );
  });
  return checks.join("; ");
}

async function fetchAllSensorStatus(
  t: TargetSession
): Promise<Record<SensorId, boolean> | null> {
  const viaAgent = await vehicleAgentAllStatus(t);
  if (viaAgent) {
    const status: Record<SensorId, boolean> = {
      dvl: false,
      sbg: false,
      ping2: false,
      ping360: false,
      frontcam: false,
      bottomcam: false,
      modem: false,
      bar30_ps: false,
      uno_light: false,
      sidescan: false,
      frontscan: false,
    };
    for (const id of SENSOR_IDS) {
      if (typeof viaAgent[id] === "boolean") status[id] = viaAgent[id]!;
    }
    return status;
  }

  const status: Record<SensorId, boolean> = {
    dvl: false,
    sbg: false,
    ping2: false,
    ping360: false,
    frontcam: false,
    bottomcam: false,
    modem: false,
    bar30_ps: false,
    uno_light: false,
    sidescan: false,
    frontscan: false,
  };

  const c = t.containerName ?? "auv";
  const inner = sensorStatusProbeInner();
  const cmd = `docker exec -u mavlab ${c} bash -lc "${inner.replaceAll('"', '\\"')}"`;
  // Independent SSH — must not wait behind activate_sensors.sh / long docker execs,
  // or the Sensors tab lights stay red until the queue drains.
  const r = await execForTargetQuick(t, cmd, 20_000).catch(() => ({
    ok: false as const,
    stdout: "",
    stderr: "error",
    code: 255,
  }));

  // Don't treat probe failure as "all stopped" — callers keep last known UI state.
  if (!r.ok || r.code !== 0) return null;

  for (const line of r.stdout.split(/\r?\n/g)) {
    const trimmed = line.trim();
    const m = /^([a-z0-9_]+):(running|stopped)$/.exec(trimmed);
    if (!m) continue;
    const id = m[1] as SensorId;
    if (SENSOR_IDS.includes(id)) status[id] = m[2] === "running";
  }
  return status;
}

app.post(
  "/api/sensors/start/:id",
  asyncHandler(async (req, res) => {
    const rawId = (req.params.id ?? "").toLowerCase() as SensorId | string;
    if (!SENSOR_IDS.includes(rawId as SensorId)) {
      res.status(400).json({ code: 1, stdout: "", stderr: "unknown sensor id" });
      return;
    }
    const id = rawId as SensorId;
    const t = getTarget(req);
    const startParams = sensorStartParamsFor(id, req.body);
    // Prefer in-vehicle HTTP agent (no SSH/docker-exec). Fall back to SSH path.
    const viaAgent = await vehicleAgentStart(t, id, startParams);
    if (viaAgent.handled && viaAgent.result) {
      res.json(viaAgent.result);
      return;
    }
    if (await sensorProcessRunning(t, id)) {
      if (id === "dvl") {
        await runDvlCommand(req, "reset").catch(() => null);
      }
      res.json({
        code: 0,
        stdout: `${id}: already running (skipped start)\n`,
        stderr: "",
        skipped: true,
        ok: true,
      });
      return;
    }
    if (!(await sensorDeviceReady(t, id))) {
      const stderr =
        id === "sidescan"
          ? "sidescan: SS450 inactive — both 192.168.194.92 and 192.168.194.93 must be up"
          : id === "frontscan"
            ? "frontscan: FS450 inactive — 192.168.194.90 must be up"
            : id === "dvl"
              ? "dvl: DVL inactive — 192.168.194.95 must be up"
              : `${id}: device symlink not active (${(SENSOR_DEV_SYMLINKS[id] ?? []).map((n) => `/dev/${n}`).join(", ") || "required device"})`;
      res.json({
        code: 1,
        stdout: "",
        stderr,
        ok: false,
      });
      return;
    }
    // bash -ic loads ~/.bashrc (ROS env). Run ros2 directly — skip aliases' redundant sros2/scode.
    const c = t.containerName ?? "auv";
    const inner = sensorStartCommand(id, startParams);
    const cmd = `docker exec -d -u mavlab ${c} bash -ic ${shSingleQuote(inner)}`;
    // Independent of heavy queue (ros graph / compose) so On isn't stuck behind topic list.
    const r = await execForTargetQuick(t, cmd, 45_000);
    if (id === "dvl" && (r as { code?: number }).code === 0) {
      // Let the DVL node subscribe, then reset DR (same as vehicle agent path).
      await new Promise((resolve) => setTimeout(resolve, 2000));
      await runDvlCommand(req, "reset").catch(() => null);
    }
    res.json(r);
  })
);

app.post(
  "/api/sensors/stop/:id",
  asyncHandler(async (req, res) => {
    const rawId = (req.params.id ?? "").toLowerCase() as SensorId | string;
    if (!SENSOR_IDS.includes(rawId as SensorId)) {
      res.status(400).json({ code: 1, stdout: "", stderr: "unknown sensor id" });
      return;
    }
    const id = rawId as SensorId;
    const t = getTarget(req);
    const c = t.containerName ?? "auv";
    const viaAgent = await vehicleAgentStop(t, id);
    if (viaAgent.handled && viaAgent.result) {
      res.json(viaAgent.result);
      return;
    }
    const pattern = sensorStopPattern(id);
    const inner = `pkill -u mavlab -9 -f ${shSingleQuote(pattern)} >/dev/null 2>&1 || true`;
    const cmd = `docker exec -u mavlab ${c} bash -lc "${inner.replaceAll('"', '\\"')}"`;
    const r = await execForTargetQuick(t, cmd, 20_000);
    res.json(r);
  })
);

app.get(
  "/api/sensors/status",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const status = await fetchAllSensorStatus(t);
    if (!status) {
      res.status(503).json({ error: "sensor status probe failed" });
      return;
    }
    res.json({ status });
  })
);

app.get(
  "/api/sensors/status/:id",
  asyncHandler(async (req, res) => {
    const rawId = (req.params.id ?? "").toLowerCase() as SensorId | string;
    if (!SENSOR_IDS.includes(rawId as SensorId)) {
      res.status(400).json({ code: 1, stdout: "", stderr: "unknown sensor id" });
      return;
    }
    const id = rawId as SensorId;
    const t = getTarget(req);
    const running = await sensorProcessRunning(t, id);
    res.json({ id, running });
  })
);

async function probeSonarlinkReachable(t: TargetSession): Promise<boolean> {
  const cmd =
    `curl -sf --max-time 2 http://127.0.0.1:7077/status >/dev/null 2>&1 && echo ok || echo fail`;
  const r = await execForTarget(t, cmd).catch(() => ({ stdout: "fail" as string }));
  return String(r.stdout ?? "").trim() === "ok";
}

async function stopSidescanRosDriver(t: TargetSession): Promise<void> {
  const c = t.containerName ?? "auv";
  const pattern = sensorStopPattern("sidescan");
  const inner = `pkill -u mavlab -9 -f ${shSingleQuote(pattern)} >/dev/null 2>&1 || true`;
  const cmd = `docker exec -u mavlab ${c} bash -lc "${inner.replaceAll('"', '\\"')}"`;
  await execForTarget(t, cmd).catch(() => null);
}

app.get(
  "/api/sonarview/status",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const containerRunning = await isContainerRunning(t, SONARVIEW_CONTAINER_NAME);
    const sonarlinkReachable = containerRunning ? await probeSonarlinkReachable(t) : false;
    res.json({
      containerRunning,
      sonarlinkReachable,
      sonarlinkPort: 7077,
      containerName: SONARVIEW_CONTAINER_NAME,
      composeDir: devcontainerDir(t),
      composeFile: SONARVIEW_COMPOSE_FILE,
    });
  })
);

app.post(
  "/api/sonarview/start",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const dcDir = devcontainerDir(t);
    const checkCmd = bashLcInDir(dcDir, `test -f ${SONARVIEW_COMPOSE_FILE} && echo ok`);
    const check = await execForTarget(t, checkCmd);
    if (check.stdout.trim() !== "ok") {
      res.status(500).json({
        code: 1,
        stderr:
          `Missing ${dcDir}/${SONARVIEW_COMPOSE_FILE}. Pull latest AUV repo on the Jetson.`,
        stdout: check.stdout,
      });
      return;
    }

    const sidescanWasRunning = await sensorProcessRunning(t, "sidescan");
    if (sidescanWasRunning) {
      await stopSidescanRosDriver(t);
    }

    const upInner =
      `mkdir -p "$HOME/SonarView" && SONARVIEW_USERDATA="$HOME/SonarView" ` +
      `docker compose ${composeArgs(t)} up -d --remove-orphans sonarview`;
    const startCmd = bashLcInDir(dcDir, upInner);
    const r = await execForTarget(t, startCmd);
    if (r.code !== 0) {
      res.status(500).json({ ...r, sidescanStopped: sidescanWasRunning });
      return;
    }

    const containerRunning = await isContainerRunning(t, SONARVIEW_CONTAINER_NAME);
    const sonarlinkReachable = containerRunning ? await probeSonarlinkReachable(t) : false;
    res.json({
      ...r,
      containerRunning,
      sonarlinkReachable,
      sidescanStopped: sidescanWasRunning,
    });
  })
);

app.post(
  "/api/sonarview/stop",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const stopCmd = bashLcInDir(
      devcontainerDir(t),
      `docker compose ${composeArgs(t)} stop sonarview && docker compose ${composeArgs(t)} rm -f sonarview`
    );
    const r = await execForTarget(t, stopCmd);
    if (r.code !== 0) {
      res.status(500).json(r);
      return;
    }
    res.json({
      ...r,
      containerRunning: await isContainerRunning(t, SONARVIEW_CONTAINER_NAME),
      sonarlinkReachable: false,
    });
  })
);

app.get(
  "/api/devices/usb",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const viaAgent = await vehicleAgentUsbDevices(t);
    if (viaAgent.handled && viaAgent.devices) {
      res.json({ code: 0, devices: viaAgent.devices, via: "vehicle-agent" });
      return;
    }
    const cmd = bashLcInDir(t.auvDir, "./usb_devices.sh");
    // Independent SSH — same as udev-map, so listing is not stuck behind ros/sensor polls.
    const r = await execForTargetQuick(t, cmd, 15_000);
    if (!r.ok || r.code !== 0) {
      res.status(r.ok ? 500 : 504).json(r);
      return;
    }
    const devices = r.stdout
      .split(/\r?\n/g)
      .map((s) => s.trim())
      .filter(Boolean);
    res.json({ code: r.code, devices, stderr: r.stderr, via: "ssh" });
  })
);

/** SS450 + DVL + FS450 + UGPS static LAN peers — ACTIVE when ICMP ping succeeds from the vehicle. */
app.get(
  "/api/devices/ethernet",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const viaAgent = await vehicleAgentEthernetDevices(t);
    if (viaAgent.handled && viaAgent.devices) {
      res.json({ code: 0, devices: viaAgent.devices, via: "vehicle-agent" });
      return;
    }
    // SSH fallback: ping from Jetson (same LAN as the sensors).
    const script = [
      "ping_one() { ping -c 1 -W 1 \"$1\" >/dev/null 2>&1 && echo up || echo down; }",
      'a=$(ping_one 192.168.194.92); b=$(ping_one 192.168.194.93); d=$(ping_one 192.168.194.95); f=$(ping_one 192.168.194.90); u=$(ping_one 192.168.194.94)',
      'echo "ss450|$a|$b"',
      'echo "dvl|$d"',
      'echo "fs450|$f"',
      'echo "ugps|$u"',
    ].join("; ");
    const r = await execForTargetQuick(t, `bash -lc ${shSingleQuote(script)}`, 8_000);
    if (!r.ok || r.code !== 0) {
      res.status(r.ok ? 500 : 504).json({ code: r.code ?? 1, devices: [], stderr: r.stderr });
      return;
    }
    const devices: {
      id: string;
      label: string;
      status: string;
      endpoints: { name: string; host: string; status: string }[];
    }[] = [];
    for (const line of r.stdout.split(/\r?\n/g)) {
      const parts = line.trim().split("|");
      if (parts[0] === "ss450" && parts.length >= 3) {
        const ea = parts[1] === "up" ? "active" : "inactive";
        const eb = parts[2] === "up" ? "active" : "inactive";
        const ups = (ea === "active" ? 1 : 0) + (eb === "active" ? 1 : 0);
        devices.push({
          id: "ss450",
          label: "SS450",
          status: ups === 2 ? "active" : ups === 0 ? "inactive" : "partial",
          endpoints: [
            { name: "sonar_a", host: "192.168.194.92", status: ea },
            { name: "sonar_b", host: "192.168.194.93", status: eb },
          ],
        });
      } else if (parts[0] === "dvl" && parts.length >= 2) {
        const st = parts[1] === "up" ? "active" : "inactive";
        devices.push({
          id: "dvl",
          label: "DVL",
          status: st,
          endpoints: [{ name: "dvl", host: "192.168.194.95", status: st }],
        });
      } else if (parts[0] === "fs450" && parts.length >= 2) {
        const st = parts[1] === "up" ? "active" : "inactive";
        devices.push({
          id: "fs450",
          label: "FS450",
          status: st,
          endpoints: [{ name: "fs450", host: "192.168.194.90", status: st }],
        });
      } else if (parts[0] === "ugps" && parts.length >= 2) {
        const st = parts[1] === "up" ? "active" : "inactive";
        devices.push({
          id: "ugps",
          label: "UGPS",
          status: st,
          endpoints: [{ name: "ugps", host: "192.168.194.94", status: st }],
        });
      }
    }
    res.json({ code: 0, devices, via: "ssh" });
  })
);

app.post(
  "/api/devices/udev",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const viaAgent = await vehicleAgentApplyUdev(t);
    if (viaAgent.handled && viaAgent.result) {
      res.json({
        code: viaAgent.result.code,
        ok: viaAgent.result.ok,
        stdout: viaAgent.result.stdout,
        stderr: viaAgent.result.stderr,
        mappings: viaAgent.result.mappings,
        via: "vehicle-agent",
      });
      return;
    }
    const rulesFile = `${t.auvDir}/99-usb-serial.rules`;
    // Apply + symlink map in ONE SSH trip so the UI does not wait on a second
    // queued round-trip behind nav/sensor/ros polls.
    const applyPart = withSudoPasswordIfAny(t, "bash ./udev.sh");
    const mapPart = udevMapRemoteScript(rulesFile);
    const combined = `${applyPart}; printf '\\n${UDEV_MAP_SEP}\\n'; ${mapPart}`;
    const cmd = bashLcInDir(t.auvDir, combined);
    const r = await execForTarget(t, cmd, 30_000);
    if (!r.ok) {
      res.status(504).json({ ...r, mappings: [], via: "ssh" });
      return;
    }
    const parts = String(r.stdout ?? "").split(UDEV_MAP_SEP);
    const applyOut = (parts[0] ?? "").trim();
    const mappings = parseUdevMappings(parts[1] ?? "");
    res.json({
      code: r.code,
      ok: r.ok,
      stdout: applyOut,
      stderr: r.stderr,
      mappings,
      via: "ssh",
    });
  })
);

app.get(
  "/api/devices/udev-map",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const viaAgent = await vehicleAgentUdevMap(t);
    if (viaAgent.handled && viaAgent.mappings) {
      res.json({ mappings: viaAgent.mappings, via: "vehicle-agent" });
      return;
    }
    const rulesFile = `${t.auvDir}/99-usb-serial.rules`;
    const script = udevMapRemoteScript(rulesFile);
    const cmd = `bash -lc ${shSingleQuote(script)}`;
    // Independent SSH — do not sit behind docker/ros queue for a /dev readlink.
    const r = await execForTargetQuick(t, cmd, 8_000);
    if (!r.ok) {
      res.status(504).json({ mappings: [], ...r });
      return;
    }
    res.json({ mappings: parseUdevMappings(r.stdout), via: "ssh" });
  })
);

app.get(
  "/api/ros/graph",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const cmd = bashLcInDir(t.auvDir, dockerRos2GraphList(t.containerName));
    const r = await execForTarget(t, cmd, 30_000);
    if (!r.ok || r.code !== 0) {
      res.status(500).json({ code: r.code, stdout: r.stdout, stderr: r.stderr || "timeout" });
      return;
    }
    const { topics, nodes } = parseRosGraphOutput(r.stdout);
    res.json({ code: r.code, topics, nodes, stderr: r.stderr });
  })
);

app.get(
  "/api/ros/topics",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const cmd = bashLcInDir(
      t.auvDir,
      dockerRos2("ros2 topic list", t.containerName)
    );
    const r = await execForTarget(t, cmd, 30_000);
    if (!r.ok || r.code !== 0) {
      res.status(500).json({ code: r.code, stdout: r.stdout, stderr: r.stderr || "timeout" });
      return;
    }
    const topics = r.stdout
      .split(/\r?\n/g)
      .map((s) => s.trim())
      .filter(Boolean);
    res.json({ code: r.code, topics, stderr: r.stderr });
  })
);

app.get(
  "/api/ros/nodes",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const cmd = bashLcInDir(t.auvDir, dockerRos2("ros2 node list", t.containerName));
    const r = await execForTarget(t, cmd, 30_000);
    if (!r.ok || r.code !== 0) {
      res.status(500).json({ code: r.code, stdout: r.stdout, stderr: r.stderr || "timeout" });
      return;
    }
    const nodes = r.stdout
      .split(/\r?\n/g)
      .map((s) => s.trim())
      .filter(Boolean);
    res.json({ code: r.code, nodes, stderr: r.stderr });
  })
);

const ModemSendBody = z.object({
  data: z.string().min(1).max(8),
  topic: z.string().min(1).optional()
});

app.post(
  "/api/modem/send",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const body = ModemSendBody.parse(req.body ?? {});
    const topic = body.topic ?? "/auv/modem/send_command";

    const dataYaml = yamlSingleQuotedString(body.data);
    const msg = `{data: ${dataYaml}}`;

    const cmd = bashLcInDir(
      t.auvDir,
      dockerRos2(
        `ros2 topic pub --once ${shSingleQuote(topic)} std_msgs/msg/String ${shSingleQuote(msg)}`,
        t.containerName
      )
    );
    const r = await execForTarget(t, cmd);
    res.json(r);
  })
);

/** Ground-station acoustic modem (role a) — auv_gs Docker on a fresh AppImage PC. */
const GS_MODEM_NS = "/gs";
const GS_MODEM_SEND_TOPIC = `${GS_MODEM_NS}/modem/send_command`;
const GS_MODEM_PATTERN = "__ns:=/gs";
const GS_CONTAINER = process.env.AUV_GS_NAME?.trim() || "auv_gs";

function repoRoot(): string {
  const env = process.env.MAV_AUV_DIR?.trim();
  if (env) return env;
  const fromGui = path.resolve(process.cwd(), "..");
  if (fs.existsSync(path.join(fromGui, "code_ws"))) return fromGui;
  return path.resolve(process.cwd(), "../..");
}

function gsModemPort(): string {
  if (fs.existsSync("/dev/modem")) return "/dev/modem";
  if (fs.existsSync("/dev/ttyUSB0")) return "/dev/ttyUSB0";
  return "";
}

function gsHostRosPrefix(): string {
  const repo = repoRoot();
  const ws = path.join(repo, "code_ws", "install", "setup.bash");
  return (
    "source /opt/ros/humble/setup.bash && " +
    `if [ -f ${shSingleQuote(ws)} ]; then source ${shSingleQuote(ws)}; fi && ` +
    "export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
  );
}

const GS_DOCKER_ROS =
  "set +u && source /opt/ros/humble/setup.bash && " +
  "if [ -f /ws/install/setup.bash ]; then source /ws/install/setup.bash; fi && " +
  "export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp";

async function dockerCli(): Promise<string | null> {
  try {
    await execLocal("docker info >/dev/null 2>&1", { timeout: 4_000 });
    return "docker";
  } catch {
    try {
      await execLocal("sudo -n docker info >/dev/null 2>&1", { timeout: 4_000 });
      return "sudo -n docker";
    } catch {
      return null;
    }
  }
}

async function gsContainerRunning(): Promise<boolean> {
  const d = await dockerCli();
  if (!d) return false;
  try {
    const { stdout } = await execLocal(`${d} ps --format '{{.Names}}'`, { timeout: 5_000 });
    return stdout.split(/\r?\n/).some((n) => n.trim() === GS_CONTAINER);
  } catch {
    return false;
  }
}

async function tryEnsureGsContainer(): Promise<void> {
  if (await gsContainerRunning()) return;
  const d = await dockerCli();
  if (d) {
    try {
      await execLocal(`${d} start ${shSingleQuote(GS_CONTAINER)}`, { timeout: 8_000 });
      if (await gsContainerRunning()) return;
    } catch {
      /* no existing container */
    }
  }
  const script = path.join(repoRoot(), "ground_station", "scripts", "ensure_gs_container.sh");
  if (fs.existsSync(script)) {
    await execLocal(`bash ${shSingleQuote(script)}`, { timeout: 120_000 }).catch(() => undefined);
  }
}

type GsModemBackend = "docker" | "host" | null;

async function gsModemBackend(): Promise<GsModemBackend> {
  if (await gsContainerRunning()) return "docker";
  if (fs.existsSync("/opt/ros/humble/setup.bash")) return "host";
  return null;
}

async function gsModemRunning(): Promise<boolean> {
  const via = await gsModemBackend();
  try {
    if (via === "docker") {
      const d = await dockerCli();
      if (!d) return false;
      const { stdout } = await execLocal(
        `${d} exec ${GS_CONTAINER} bash -lc ${shSingleQuote(
          `pgrep -af ${shSingleQuote(GS_MODEM_PATTERN)} 2>/dev/null | grep -vE 'pgrep|grep' || true`
        )}`,
        { timeout: 5_000 }
      );
      return /modem_node|modem_m64/.test(stdout);
    }
    const { stdout } = await execLocal(
      `pgrep -af ${shSingleQuote(GS_MODEM_PATTERN)} 2>/dev/null | grep -vE 'pgrep|grep' || true`,
      { timeout: 3_000 }
    );
    return /modem_node|modem_m64/.test(stdout);
  } catch {
    return false;
  }
}

app.get(
  "/api/gs/modem/status",
  asyncHandler(async (_req, res) => {
    const port = gsModemPort();
    if (!(await gsContainerRunning())) {
      await tryEnsureGsContainer();
    }
    const via = await gsModemBackend();
    res.json({
      running: await gsModemRunning(),
      role: "a",
      namespace: GS_MODEM_NS,
      port: port || null,
      deviceReady: Boolean(port),
      via: via ?? "none",
      container: GS_CONTAINER,
    });
  })
);

app.post(
  "/api/gs/modem/start",
  asyncHandler(async (_req, res) => {
    await tryEnsureGsContainer();
    if (await gsModemRunning()) {
      res.json({ code: 0, skipped: true, stdout: "gs modem: already running\n", ok: true });
      return;
    }
    const port = gsModemPort();
    if (!port) {
      res.json({
        code: 1,
        ok: false,
        stderr: "PC modem device not found — plug in USB and check /dev/modem (udev) or /dev/ttyUSB0",
      });
      return;
    }
    const via = await gsModemBackend();
    if (!via) {
      res.json({
        code: 1,
        ok: false,
        stderr:
          "No ROS on this PC. Install Docker and start the ground-station container (auv_gs), then try On again.",
      });
      return;
    }
    const runCmd =
      `ros2 run modem_m64 modem_node --ros-args -r __ns:=/gs -p role:=a -p port:=${port}`;
    if (via === "docker") {
      const d = await dockerCli();
      if (!d) {
        res.json({ code: 1, ok: false, stderr: "docker not available" });
        return;
      }
      const inner = `${GS_DOCKER_ROS} && ${runCmd} >>/tmp/mav_gs_modem.log 2>&1`;
      await execLocal(
        `${d} exec -d ${GS_CONTAINER} bash -lc ${shSingleQuote(inner)}`,
        { timeout: 15_000 }
      );
      res.json({
        code: 0,
        ok: true,
        port,
        via,
        stdout: `started role a on ${port} inside ${GS_CONTAINER}\n`,
      });
      return;
    }
    const log = fs.openSync("/tmp/mav_gs_modem.log", "a");
    const child = spawn("bash", ["-lc", `${gsHostRosPrefix()} && ${runCmd}`], {
      detached: true,
      stdio: ["ignore", log, log],
      env: process.env,
    });
    child.unref();
    res.json({ code: 0, ok: true, port, via, stdout: `started role a on ${port} (host ROS)\n` });
  })
);

app.post(
  "/api/gs/modem/stop",
  asyncHandler(async (_req, res) => {
    const via = await gsModemBackend();
    if (via === "docker") {
      const d = await dockerCli();
      if (d) {
        await execLocal(
          `${d} exec ${GS_CONTAINER} bash -lc ${shSingleQuote(
            `pkill -9 -f ${shSingleQuote(GS_MODEM_PATTERN)} >/dev/null 2>&1 || true`
          )}`,
          { timeout: 8_000 }
        ).catch(() => undefined);
      }
    } else {
      await execLocal(
        `pkill -9 -f ${shSingleQuote(GS_MODEM_PATTERN)} >/dev/null 2>&1 || true`,
        { timeout: 5_000 }
      ).catch(() => undefined);
    }
    res.json({ code: 0, ok: true, stdout: "gs modem stopped\n" });
  })
);

app.post(
  "/api/gs/modem/send",
  asyncHandler(async (req, res) => {
    const body = ModemSendBody.parse(req.body ?? {});
    if (!(await gsModemRunning())) {
      res.json({ code: 1, ok: false, stderr: "PC modem (role a) is not running — press On first" });
      return;
    }
    const dataYaml = yamlSingleQuotedString(body.data);
    const msg = `{data: ${dataYaml}}`;
    const topic = body.topic ?? GS_MODEM_SEND_TOPIC;
    const pub = `ros2 topic pub --once ${topic} std_msgs/msg/String ${shSingleQuote(msg)}`;
    try {
      const via = await gsModemBackend();
      if (via === "docker") {
        const d = await dockerCli();
        if (!d) throw new Error("docker not available");
        const { stdout, stderr } = await execLocal(
          `${d} exec ${GS_CONTAINER} bash -lc ${shSingleQuote(`${GS_DOCKER_ROS} && ${pub}`)}`,
          { timeout: 12_000 }
        );
        res.json({ code: 0, ok: true, via, stdout, stderr });
        return;
      }
      const { stdout, stderr } = await execLocal(
        `bash -lc ${shSingleQuote(`${gsHostRosPrefix()} && ${pub}`)}`,
        { timeout: 12_000 }
      );
      res.json({ code: 0, ok: true, via: "host", stdout, stderr });
    } catch (e) {
      const err = e as { stdout?: string; stderr?: string; message?: string };
      res.json({
        code: 1,
        ok: false,
        stdout: err.stdout ?? "",
        stderr: err.stderr || err.message || String(e),
      });
    }
  })
);

/** First-launch ground station Docker setup (blocking overlay in GUI). */
function registerGsSetupRoutes(pathPrefix: string) {
  app.get(
    `${pathPrefix}/status`,
    asyncHandler(async (req, res) => {
      try {
        const checkHub =
          req.query.hub === "1" || req.query.hub === "true" || req.query.checkHub === "1";
        const status = await getGroundStationSetupStatus({ checkHub });
        res.json({ code: 0, ...status });
      } catch (e) {
        res.status(500).json({
          code: 1,
          skipped: false,
          needsSetup: true,
          ready: false,
          running: false,
          checks: [],
          phase: "error",
          lastError: e instanceof Error ? e.message : String(e),
          logTail: [],
          dockerImage: currentDockerImage(),
          currentVersion: null,
          updateAvailable: false,
          availableVersion: null,
          availableImage: null,
          checkingImageVersion: false,
        });
      }
    })
  );

  app.post(
    `${pathPrefix}/start`,
    asyncHandler(async (req, res) => {
      const raw = String((req.body as { phase?: string })?.phase ?? "all").trim().toLowerCase();
      const allowed = new Set(["files", "docker", "image", "mode", "all"]);
      const phase = (allowed.has(raw) ? raw : "all") as
        | "files"
        | "docker"
        | "image"
        | "mode"
        | "all";
      const status = await startGroundStationSetup(phase);
      res.json({ code: 0, ...status });
    })
  );

  app.post(
    `${pathPrefix}/update`,
    asyncHandler(async (req, res) => {
      const version = typeof (req.body as { version?: string })?.version === "string"
        ? String((req.body as { version?: string }).version).trim()
        : undefined;
      const status = await applyGroundStationImageUpdate(version);
      res.json({ code: 0, ...status });
    })
  );

  app.post(
    `${pathPrefix}/update/dismiss`,
    asyncHandler(async (_req, res) => {
      const status = await dismissGroundStationImageUpdate();
      res.json({ code: 0, ...status });
    })
  );

  app.post(
    `${pathPrefix}/ensure-container`,
    asyncHandler(async (_req, res) => {
      const status = await ensureCurrentGsContainer();
      res.json({ code: 0, ...status });
    })
  );
}

registerGsSetupRoutes("/api/gs/setup");
// Deprecated alias — old AppImages / bookmarks used /api/joy/setup for GS Docker setup.

registerGsSetupRoutes("/api/joy/setup");

/** Packaged desktop self-update (AUV GitHub Releases). No-op when not packaged. */
app.get(
  "/api/app/update",
  asyncHandler(async (_req, res) => {
    const info = await getAppUpdateInfo();
    res.json({ code: 0, ...info });
  })
);

app.post(
  "/api/app/update/dismiss",
  asyncHandler(async (req, res) => {
    const version =
      typeof (req.body as { version?: string })?.version === "string"
        ? String((req.body as { version: string }).version).trim()
        : undefined;
    const info = dismissAppUpdate(version);
    res.json({ code: 0, ...info });
  })
);

app.post(
  "/api/app/update/install",
  asyncHandler(async (_req, res) => {
    try {
      const info = await installAppUpdate();
      res.json({ code: 0, ...info });
    } catch (e) {
      res.status(500).json({
        code: 1,
        error: e instanceof Error ? e.message : String(e),
      });
    }
  })
);



// ── Rosbag recording ────────────────────────────────────────────────
let rosbagRecording = false;
let rosbagActiveName: string | null = null;

async function nextRosbagRunName(t: TargetSession): Promise<string> {
  const c = t.containerName ?? "auv";
  // Simple command: list rosbags dir, extract run numbers, find max
  const cmd = `docker exec -u mavlab ${c} ls -1 /workspaces/mavlab/rosbags 2>/dev/null || true`;
  const r = await execForTarget(t, cmd).catch(() => ({ stdout: "" as string }));
  const stdout = String((r as any).stdout ?? "");
  let max = 0;
  for (const line of stdout.split(/\r?\n/)) {
    const m = line.trim().match(/^run(\d+)$/);
    if (m) {
      const n = Number(m[1]);
      if (n > max) max = n;
    }
  }
  return `run${max + 1}`;
}

function dockerRos2Detached(cmd: string, container: string | null = "auv"): string {
  const c = container ?? "auv";
  const prefix =
    "source /opt/ros/humble/setup.bash" +
    " && if [ -f /home/mavlab/ros2_ws/install/setup.bash ]; then source /home/mavlab/ros2_ws/install/setup.bash; fi" +
    " && if [ -f /workspaces/mavlab/code_ws/install/setup.bash ]; then source /workspaces/mavlab/code_ws/install/setup.bash; fi";
  const inner = `${prefix} && ${cmd}`;
  return `docker exec -d -u mavlab ${c} bash -lc "${inner.replaceAll('"', '\\"')}"`;
}

const RosbagStartBody = z.object({
  topics: z.array(z.string().min(1)).min(1),
});

app.post(
  "/api/rosbag/start",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const body = RosbagStartBody.parse(req.body ?? {});

    if (
      sendIfAgent(res, await vehicleAgentRosbagStart(t, { topics: body.topics }), (j) => {
        if (j?.bagName) {
          rosbagRecording = true;
          rosbagActiveName = String(j.bagName);
        }
      })
    ) {
      return;
    }

    if (rosbagRecording) {
      res.status(409).json({ code: 1, stderr: "rosbag recording already running — stop it first" });
      return;
    }

    const mkdirCmd = bashLcInDir(
      t.auvDir,
      dockerRos2("mkdir -p /workspaces/mavlab/rosbags", t.containerName)
    );
    await execForTarget(t, mkdirCmd).catch(() => null);

    const topicList = body.topics.map((tp) => shSingleQuote(tp)).join(" ");
    const bagName = await nextRosbagRunName(t);
    const recordCmd = dockerRos2Detached(
      `ros2 bag record ${topicList} -o /workspaces/mavlab/rosbags/${bagName}`,
      t.containerName
    );
    const remoteCmd = bashLcInDir(t.auvDir, recordCmd);

    const r = await execForTarget(t, remoteCmd);
    if (r.code !== 0) {
      res.status(500).json(r);
      return;
    }

    // ros2 bag aborts if its output folder already exists, so let it create the folder before
    // the caller can write a label into it.
    const bagDirCmd = `docker exec -u mavlab ${t.containerName ?? "auv"} test -d /workspaces/mavlab/rosbags/${bagName}`;
    for (let i = 0; i < 20; i++) {
      const chk = await execForTarget(t, bagDirCmd).catch(() => ({ code: 1 as number }));
      if ((chk as any).code === 0) break;
      await new Promise((resolve) => setTimeout(resolve, 300));
    }

    rosbagRecording = true;
    rosbagActiveName = bagName;
    res.json({ code: 0, stdout: `recording started → rosbags/${bagName}`, bagName });
  })
);

app.post(
  "/api/rosbag/stop",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);

    if (
      sendIfAgent(res, await vehicleAgentRosbagStop(t), (j) => {
        if (j?.recording) {
          rosbagRecording = true;
          rosbagActiveName = j.bagName ? String(j.bagName) : rosbagActiveName;
        } else {
          rosbagRecording = false;
          rosbagActiveName = null;
        }
      })
    ) {
      return;
    }

    const bag = rosbagActiveName;
    // Kill by PID only — never `pkill -f` from a shell whose cmdline embeds the
    // same pattern (that suicides the kill shell and can miss the recorder).
    const killInner = bag
      ? `PIDS=$(ps -eo pid=,args= | awk '/bag record.*rosbags\\/${bag}/ && !/awk/ {print \\$1}'); ` +
        `if [ -n "$PIDS" ]; then kill -INT $PIDS 2>/dev/null || true; sleep 0.5; ` +
        `PIDS=$(ps -eo pid=,args= | awk '/bag record.*rosbags\\/${bag}/ && !/awk/ {print \\$1}'); ` +
        `if [ -n "$PIDS" ]; then kill -TERM $PIDS 2>/dev/null || true; sleep 0.3; fi; ` +
        `PIDS=$(ps -eo pid=,args= | awk '/bag record.*rosbags\\/${bag}/ && !/awk/ {print \\$1}'); ` +
        `if [ -n "$PIDS" ]; then kill -KILL $PIDS 2>/dev/null || true; fi; fi`
      : `true`;
    const killCmd = dockerRos2(killInner, t.containerName);
    await execForTarget(t, bashLcInDir(t.auvDir, killCmd)).catch(() => null);

    // Verify before clearing local flags.
    let still = false;
    if (bag) {
      const probe = `ps -eo args= | awk '/bag record.*rosbags\\/${bag}/ && !/awk/ {found=1} END{print found?"running":"stopped"}'`;
      const cmd = dockerRos2(`(${probe})`, t.containerName);
      const r = await execForTarget(t, bashLcInDir(t.auvDir, cmd)).catch(() => ({ stdout: "stopped" }));
      still = (r.stdout ?? "").trim() === "running";
    }

    const stopped = rosbagActiveName;
    if (!still) {
      rosbagRecording = false;
      rosbagActiveName = null;
    }

    res.json({
      code: still ? 1 : 0,
      stdout: still ? "recording stop incomplete" : "recording stopped",
      bagName: stopped,
      recording: still,
    });
  })
);

app.get(
  "/api/rosbag/status",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const via = await vehicleAgentRosbagStatus(t);
    if (via.handled && via.json && typeof via.json.recording === "boolean") {
      rosbagRecording = !!via.json.recording;
      rosbagActiveName = via.json.recording
        ? via.json.bagName
          ? String(via.json.bagName)
          : rosbagActiveName
        : null;
      res.json({ recording: rosbagRecording, bagName: rosbagActiveName });
      return;
    }
    // SSH fallback: only the active GUI run — never "any ros2 bag record on the vehicle".
    const bag = rosbagActiveName;
    if (!bag) {
      rosbagRecording = false;
      res.json({ recording: false, bagName: null });
      return;
    }
    const probe = `pgrep -af "ros2 bag record.*rosbags/${bag}" 2>/dev/null | grep -v pgrep | grep -q . && echo running || echo stopped`;
    const cmd = dockerRos2(`(${probe})`, t.containerName);
    const r = await execForTarget(t, bashLcInDir(t.auvDir, cmd)).catch(() => ({ stdout: "stopped" }));
    const running = (r.stdout ?? "").trim() === "running";
    rosbagRecording = running;
    if (!running) rosbagActiveName = null;
    res.json({ recording: running, bagName: running ? bag : null });
  })
);

// ── Mission-recorded bags ────────────────────────────────────────────
// Bags recorded by a running mission are flagged here (bag name → label) so the
// visualizer can list only those. Keyed per vehicle so run numbers can't clash.
/** Writable per-user data file. A packaged install runs from a read-only folder, so never use cwd/.. */
function guiDataFile(name: string): string {
  const dir = process.env.MAV_GUI_DATA_DIR?.trim() || path.join(os.homedir(), ".mav-gui");
  try {
    fs.mkdirSync(dir, { recursive: true });
  } catch {}
  return path.join(dir, name);
}
const missionBagsFile = guiDataFile("mission_bags.json");
const legacyMissionBagsFile = path.resolve(process.cwd(), "..", ".mav_gui_mission_bags.json");

function missionBagTargetKey(t: TargetSession): string {
  const host = String((t.ssh as any)?.host ?? "");
  const user = String((t.ssh as any)?.username ?? "");
  return host ? `${user}@${host}:${t.auvDir}` : t.id || "default";
}

function loadMissionBags(): Record<string, Record<string, string>> {
  for (const f of [missionBagsFile, legacyMissionBagsFile]) {
    try {
      const j = JSON.parse(fs.readFileSync(f, "utf8"));
      if (j && typeof j === "object") return j;
    } catch {}
  }
  return {};
}

function markMissionBag(t: TargetSession, runName: string, label: string) {
  const all = loadMissionBags();
  const key = missionBagTargetKey(t);
  all[key] = { ...(all[key] ?? {}), [runName]: label.trim() };
  try {
    fs.writeFileSync(missionBagsFile, JSON.stringify(all, null, 2), "utf8");
  } catch (e) {
    console.error(`[missions] could not save mission-bag flag to ${missionBagsFile}:`, e);
  }
}

/** Names of runs flagged as mission recordings whose note still matches the saved label. */
function missionRunsFor(
  t: TargetSession,
  runs: string[],
  notes: Record<string, string>,
  onVehicle: string[] = []
): string[] {
  const idx = loadMissionBags()[missionBagTargetKey(t)] ?? {};
  const veh = new Set(onVehicle);
  return runs.filter(
    (r) => veh.has(r) || (idx[r] !== undefined && String(notes[r] ?? "").trim() === idx[r])
  );
}

// ── Previous rosbag runs ─────────────────────────────────────────────
app.get(
  "/api/rosbag/runs",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const via = await vehicleAgentRosbagRuns(t);
    if (via.handled && via.json != null && (via.status ?? 200) < 400) {
      const aRuns: string[] = Array.isArray(via.json.runs) ? via.json.runs : [];
      const aNotes: Record<string, string> = via.json.notes ?? {};
      const aMission: string[] = Array.isArray(via.json.missionRuns) ? via.json.missionRuns : [];
      res.json({ ...via.json, missionRuns: missionRunsFor(t, aRuns, aNotes, aMission) });
      return;
    }
    if (sendIfAgent(res, via)) return;
    const c = t.containerName ?? "auv";
    const cmd = `docker exec -u mavlab ${c} ls -1 /workspaces/mavlab/rosbags 2>/dev/null || true`;
    const r = await execForTarget(t, cmd).catch(() => ({ stdout: "" as string }));
    const stdout = String((r as any).stdout ?? "");
    const runs: string[] = [];
    for (const line of stdout.split(/\r?\n/)) {
      const name = line.trim();
      if (name && /^run\d+$/.test(name)) runs.push(name);
    }
    runs.sort((a, b) => {
      const na = Number(a.replace("run", ""));
      const nb = Number(b.replace("run", ""));
      return nb - na;
    });
    const notes: Record<string, string> = {};
    const vehMission: string[] = [];
    await Promise.all(
      runs.map(async (runName) => {
        const noteCmd = `docker exec -u mavlab ${c} cat /workspaces/mavlab/rosbags/${runName}/mav_gui_note.txt 2>/dev/null || true`;
        const nr = await execForTarget(t, noteCmd).catch(() => ({ stdout: "" as string }));
        notes[runName] = String((nr as any).stdout ?? "")
          .replace(/\r\n/g, "\n")
          .trimEnd();
        const mkCmd = `docker exec -u mavlab ${c} cat /workspaces/mavlab/rosbags/${runName}/mav_gui_mission.txt 2>/dev/null || true`;
        const mr = await execForTarget(t, mkCmd).catch(() => ({ stdout: "" as string }));
        const mark = String((mr as any).stdout ?? "").trim();
        if (mark && mark === notes[runName].trim()) vehMission.push(runName);
      })
    );
    res.json({ runs, notes, missionRuns: missionRunsFor(t, runs, notes, vehMission) });
  })
);

const RosbagNoteBody = z.object({ note: z.string().max(4000), mission: z.boolean().optional() });

app.put(
  "/api/rosbag/runs/:name/label",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const c = t.containerName ?? "auv";
    const runName = req.params.name.replace(/[^a-zA-Z0-9_-]/g, "");
    if (!runName || !/^run\d+$/.test(runName)) {
      res.status(400).json({ code: 1, stderr: "invalid run name" });
      return;
    }
    const body = RosbagNoteBody.parse(req.body ?? {});
    if (
      sendIfAgent(res, await vehicleAgentRosbagLabel(t, runName, body.note, !!body.mission), () => {
        if (body.mission) markMissionBag(t, runName, body.note);
      })
    )
      return;
    const note = body.note;
    const b64 = Buffer.from(note, "utf8").toString("base64");
    const outPath = `/workspaces/mavlab/rosbags/${runName}/mav_gui_note.txt`;
    const inner = `printf '%s' ${shSingleQuote(b64)} | base64 -d > ${shSingleQuote(outPath)}`;
    const cmd = `docker exec -u mavlab ${c} bash -lc ${shSingleQuote(inner)}`;
    const r = await execForTarget(t, cmd);
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    if (body.mission) {
      const mk = `/workspaces/mavlab/rosbags/${runName}/mav_gui_mission.txt`;
      const mb64 = Buffer.from(body.note.trim(), "utf8").toString("base64");
      const mkInner = `printf '%s' ${shSingleQuote(mb64)} | base64 -d > ${shSingleQuote(mk)}`;
      await execForTarget(t, `docker exec -u mavlab ${c} bash -lc ${shSingleQuote(mkInner)}`).catch(() => null);
      markMissionBag(t, runName, body.note);
    }
    res.json({ code: 0, note });
  })
);

app.get(
  "/api/rosbag/runs/:name/metadata",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const c = t.containerName ?? "auv";
    const runName = req.params.name.replace(/[^a-zA-Z0-9_-]/g, "");
    if (sendIfAgent(res, await vehicleAgentRosbagMetadata(t, runName))) return;
    const cmd = `docker exec -u mavlab ${c} cat /workspaces/mavlab/rosbags/${runName}/metadata.yaml 2>&1`;
    const r = await execForTarget(t, cmd);
    if (r.code !== 0) {
      res.status(404).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    res.json({ metadata: r.stdout });
  })
);

app.delete(
  "/api/rosbag/runs/:name",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const c = t.containerName ?? "auv";
    const runName = req.params.name.replace(/[^a-zA-Z0-9_-]/g, "");
    if (!runName) {
      res.status(400).json({ code: 1, stderr: "invalid run name" });
      return;
    }
    if (sendIfAgent(res, await vehicleAgentRosbagDelete(t, runName))) return;
    const cmd = `docker exec -u mavlab ${c} rm -rf /workspaces/mavlab/rosbags/${runName}`;
    const r = await execForTarget(t, cmd);
    if (r.code !== 0) {
      res.status(500).json(r);
      return;
    }
    res.json({ code: 0, stdout: `deleted ${runName}` });
  })
);

/** Which bag run is currently being played back (server-side tracking). */
let bagPlaybackActiveRun: string | null = null;
let navLastKnownRunning = false;

/** Play a recorded bag with sim time (stops any existing `ros2 bag play` in the container first). */
app.post(
  "/api/rosbag/runs/:name/play",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const c = t.containerName ?? "auv";
    const runName = req.params.name.replace(/[^a-zA-Z0-9_-]/g, "");
    if (!runName || !/^run\d+$/.test(runName)) {
      res.status(400).json({ code: 1, stderr: "invalid run name" });
      return;
    }
    if (
      sendIfAgent(res, await vehicleAgentRosbagPlay(t, runName), (j) => {
        bagPlaybackActiveRun = j?.run ? String(j.run) : runName;
      })
    ) {
      return;
    }
    const bagPath = `/workspaces/mavlab/rosbags/${runName}`;
    // Replay goes out on /replay/odometry (odometry only, no --clock) so it can't
    // collide with the live /navigation/odometry.
    const killBag = dockerRos2(`pkill -INT -f "ros2 bag play .*replay/odometry" >/dev/null 2>&1 || true`, t.containerName);
    await execForTarget(t, bashLcInDir(t.auvDir, killBag)).catch(() => null);
    const playCmd = dockerRos2Detached(
      `ros2 bag play ${shSingleQuote(bagPath)} --topics /navigation/odometry --remap /navigation/odometry:=/replay/odometry`,
      c
    );
    const r = await execForTarget(t, bashLcInDir(t.auvDir, playCmd));
    if (r.code !== 0) {
      bagPlaybackActiveRun = null;
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    bagPlaybackActiveRun = runName;
    res.json({ code: 0, run: runName });
  })
);

/** Stop bag playback only (does not kill navigation_node). */
app.post(
  "/api/rosbag/playback/stop",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (
      sendIfAgent(res, await vehicleAgentRosbagPlaybackStop(t), () => {
        bagPlaybackActiveRun = null;
      })
    ) {
      return;
    }
    const killBag = dockerRos2(`pkill -INT -f "ros2 bag play .*replay/odometry" >/dev/null 2>&1 || true`, t.containerName);
    await execForTarget(t, bashLcInDir(t.auvDir, killBag)).catch(() => null);
    // Soft fallback if INT did not land
    const killBag9 = dockerRos2(`pkill -u mavlab -9 -f "ros2 bag play .*replay/odometry" >/dev/null 2>&1 || true`, t.containerName);
    await execForTarget(t, bashLcInDir(t.auvDir, killBag9)).catch(() => null);
    const stoppedRun = bagPlaybackActiveRun;
    bagPlaybackActiveRun = null;
    res.json({ code: 0, stopped: true, run: stoppedRun });
  })
);

// ── Navigation EKF (live or ros2 bag play + filter) ───────────────────
const NavStartBody = z.object({
  mode: z.enum(["live", "bag"]),
  bagName: z.string().optional(),
});

const NavEkfParamsBody = z.object({
  time_step: z.number(),
  pool_depth: z.number(),
  dvl_depth_from_surface: z.number(),
  mahalanobis_gate: z.number().optional().default(25.0),
  dvl_dr_xy_snap_m: z.number().optional().default(0.35),
  attitude_snap_deg: z.number().optional().default(20.0),
  altitude_depth_snap_m: z.number().optional().default(0.5),
  altitude_max_step_m: z.number().optional().default(0.35),
  altitude_max_rate_mps: z.number().optional().default(0.8),
  dvl_velocity_r_floor: z.number().optional().default(0.0001),
  dvl_dr_r_floor: z.number().optional().default(0.001),
  gyro_bias_samples: z.number().optional().default(25),
  altitude_tilt_gate_deg: z.number().optional().default(12.0),
  ungate_dvl_velocity: z.boolean().optional().default(true),
  ungate_dvl_dr: z.boolean().optional().default(true),
  force_dvl_dr_xy: z.boolean().optional().default(true),
  ungate_imu: z.boolean().optional().default(true),
  force_imu_attitude: z.boolean().optional().default(true),
  ungate_altitude_depth: z.boolean().optional().default(true),
  force_altitude_depth: z.boolean().optional().default(true),
  dvl_dr_xy_only: z.boolean().optional().default(true),
  dvl_dr_position_only_h: z.boolean().optional().default(true),
  depth_from_altitude: z.boolean().optional().default(true),
  use_dvl_altitude: z.boolean().optional().default(true),
  altitude_cos_correction: z.boolean().optional().default(true),
  imu_default_gyro_variance: z.number(),
  imu_default_accel_variance: z.number(),
  arduino_depth_default_variance: z.number().optional().default(0.005),
  dvl_default_velocity_variance: z.number(),
  dvl_default_altitude_variance: z.number().optional().default(0.002),
  dvl_dr_min_position_variance: z.number(),
  dvl_dr_position_variance_scale: z.number(),
  dvl_dr_drift_rate: z.number(),
  ping_range_default_variance: z.number(),
  imu_sbg_sensor_location: z.array(z.number()).length(3),
  imu_sbg_sensor_orientation: z.array(z.number()).length(3),
  arduino_depth_sensor_location: z.array(z.number()).length(3).optional().default([0, 0, 0]),
  arduino_depth_sensor_orientation: z.array(z.number()).length(3).optional().default([0, 0, 0]),
  dvl_sensor_location: z.array(z.number()).length(3),
  dvl_sensor_orientation: z.array(z.number()).length(3),
  dvl_dr_sensor_location: z.array(z.number()).length(3),
  dvl_dr_sensor_orientation: z.array(z.number()).length(3),
  ping_range_sensor_location: z.array(z.number()).length(3),
  ping_range_sensor_orientation: z.array(z.number()).length(3),
});

function buildNavigationNodeCmd(_t: TargetSession, useSimTime: boolean): string {
  // Try common source-tree vessel files first; otherwise let navigation_node load its installed default.
  const vesselCandidates = [
    "/workspaces/mavlab/code_ws/src/auv_navigation/config/vessel_data.yml",
    "/workspaces/mavlab/code_ws/src/auv_navigation/config/vessel_data.example.yml",
    "/home/mavlab/AUV/code_ws/src/auv_navigation/config/vessel_data.yml",
    "/home/mavlab/AUV/code_ws/src/auv_navigation/config/vessel_data.example.yml",
  ];
  const simArg = useSimTime ? " -p use_sim_time:=true" : "";
  const checks = vesselCandidates
    .map((p) => `[ -f ${shSingleQuote(p)} ] && VFILE=${shSingleQuote(p)} && break`)
    .join("; ");
  return `VFILE=""; for _ in 1; do ${checks}; done; if [ -n "$VFILE" ]; then ros2 run auv_navigation navigation_node --ros-args -p vessel_data_file:=$VFILE${simArg}; else ros2 run auv_navigation navigation_node --ros-args${simArg}; fi`;
}

function navProcessProbeCmd(containerName: string | null): string {
  const c = containerName ?? "auv";
  const inner =
    `(pgrep -u mavlab -af "navigation_node" 2>/dev/null ` +
    `| grep -vE "pgrep|bash -lc|docker exec" ` +
    `| grep -q . && echo running || echo stopped)`;
  return `docker exec -u mavlab ${c} bash -lc "${inner.replaceAll('"', '\\"')}"`;
}

function navRosGraphProbeCmd(containerName: string | null): string {
  return dockerRos2(
    `(ros2 node list 2>/dev/null | grep -qE '^/(.*/)?navigation$' && echo running || echo stopped)`,
    containerName
  );
}

async function probeNavigationRunning(
  t: TargetSession,
  timeoutMs = 1800
): Promise<{ running: boolean; timedOut: boolean }> {
  const via = await vehicleAgentNavStatus(t);
  if (via.handled && via.json && typeof via.json.navigationRunning === "boolean") {
    if (via.json.bagRun) bagPlaybackActiveRun = String(via.json.bagRun);
    else if (via.json.bagPlayback === false) bagPlaybackActiveRun = null;
    return { running: !!via.json.navigationRunning, timedOut: false };
  }

  // Fast and robust: same pattern as sensor status checks.
  const proc = await execForTarget(t, navProcessProbeCmd(t.containerName), timeoutMs);
  if (proc.ok) {
    const running = String(proc.stdout ?? "").trim() === "running";
    if (running) return { running: true, timedOut: false };
  }

  // Secondary confirmation via ROS graph (can be slower/intermittent on some setups).
  const ros = await execForTarget(t, navRosGraphProbeCmd(t.containerName), timeoutMs);
  if (ros.ok) {
    const running = String(ros.stdout ?? "").trim() === "running";
    return { running, timedOut: false };
  }

  return { running: false, timedOut: true };
}

async function waitForNavigationRunning(t: TargetSession, attempts = 8, intervalMs = 400): Promise<boolean> {
  for (let i = 0; i < attempts; i += 1) {
    const r = await probeNavigationRunning(t, 1800);
    if (r.running) return true;
    await new Promise((resolve) => setTimeout(resolve, intervalMs));
  }
  return false;
}

async function waitForNavigationStopped(t: TargetSession, attempts = 4, intervalMs = 150): Promise<boolean> {
  for (let i = 0; i < attempts; i += 1) {
    const probe = await execForTarget(t, bashLcInDir(t.auvDir, navProcessProbeCmd(t.containerName)), 400);
    if (probe.ok) {
      const running = String(probe.stdout ?? "").trim() === "running";
      if (!running) return true;
    }
    await new Promise((resolve) => setTimeout(resolve, intervalMs));
  }
  return false;
}

function processProbeCmd(containerName: string | null, pattern: string): string {
  const c = containerName ?? "auv";
  const inner =
    `(pgrep -u mavlab -af ${shSingleQuote(pattern)} 2>/dev/null ` +
    `| grep -vE "pgrep|grep|bash -lc|docker exec" ` +
    `| grep -q . && echo running || echo stopped)`;
  return `docker exec -u mavlab ${c} bash -lc "${inner.replaceAll('"', '\\"')}"`;
}

async function probeProcessRunning(
  t: TargetSession,
  pattern: string,
  timeoutMs = 1200
): Promise<{ running: boolean; timedOut: boolean }> {
  const probe = await execForTarget(t, bashLcInDir(t.auvDir, processProbeCmd(t.containerName, pattern)), timeoutMs);
  if (!probe.ok) return { running: false, timedOut: true };
  return { running: String(probe.stdout ?? "").trim() === "running", timedOut: false };
}

async function waitForProcessState(
  t: TargetSession,
  pattern: string,
  wantRunning: boolean,
  attempts: number,
  intervalMs: number,
  timeoutMsPerProbe: number
): Promise<boolean> {
  for (let i = 0; i < attempts; i += 1) {
    const r = await probeProcessRunning(t, pattern, timeoutMsPerProbe);
    if (!r.timedOut && r.running === wantRunning) return true;
    await new Promise((resolve) => setTimeout(resolve, intervalMs));
  }
  return false;
}

function controlStopPattern(is3d: boolean): string {
  return is3d
    ? "controller_pid|pid_control.launch.py"
    : "controller_2d|thruster_allocator_2d|control_2d.launch.py";
}

async function controlProcessRunning(t: TargetSession, is3d: boolean): Promise<boolean> {
  const via = await vehicleAgentControlStatus(t, is3d);
  if (via.handled && typeof via.json?.running === "boolean") return !!via.json.running;

  const c = t.containerName ?? "auv";
  const pattern = controlStopPattern(is3d);
  const inner =
    `pgrep -u mavlab -af ${shSingleQuote(pattern)} 2>/dev/null ` +
    `| grep -vE "pgrep|grep|bash -lc|docker exec" | grep -q . && echo running || echo stopped`;
  const cmd = `docker exec -u mavlab ${c} bash -lc "${inner.replaceAll('"', '\\"')}"`;
  const r = await execForTarget(t, cmd).catch(() => ({ stdout: "stopped" as string }));
  return String((r as { stdout?: string }).stdout ?? "").trim() === "running";
}

function missionStopPattern(
  kind:
    | "2d_ilos"
    | "2d_los"
    | "2d_station"
    | "3d_ilos"
    | "3d_los"
    | "3d_depth"
    | "3d_station"
    | "3d_dwell"
    | "3d_circle"
): string {
  switch (kind) {
    case "2d_ilos":
      return "point_tracking_mission_2d_ilos";
    case "2d_los":
      return "point_tracking_mission_2d_los";
    case "2d_station":
      return "station_keeping_mission_2d";
    case "3d_ilos":
      return "point_tracking_mission_3d_ilos";
    case "3d_los":
      return "point_tracking_mission_3d_los";
    case "3d_depth":
      return "depth_control_mission_3d";
    case "3d_station":
      return "station_keeping_mission_3d";
    case "3d_dwell":
      return "dwell_mission_3d";
    case "3d_circle":
      // Started with `python3 -m` (no installed entry point needed), see the vehicle agent.
      return "auv_3d_missions.circle.circle";
  }
}

async function missionProcessRunning(
  t: TargetSession,
  kind:
    | "2d_ilos"
    | "2d_los"
    | "2d_station"
    | "3d_ilos"
    | "3d_los"
    | "3d_depth"
    | "3d_station"
    | "3d_dwell"
    | "3d_circle"
): Promise<boolean> {
  const via = await vehicleAgentMissionStatus(t, kind);
  if (via.handled && typeof via.json?.running === "boolean") return !!via.json.running;

  const c = t.containerName ?? "auv";
  const pattern = missionStopPattern(kind);
  const inner =
    `pgrep -u mavlab -af ${shSingleQuote(pattern)} 2>/dev/null ` +
    `| grep -vE "pgrep|grep|bash -lc|docker exec" | grep -q . && echo running || echo stopped`;
  const cmd = `docker exec -u mavlab ${c} bash -lc "${inner.replaceAll('"', '\\"')}"`;
  const r = await execForTarget(t, cmd).catch(() => ({ stdout: "stopped" as string }));
  return String((r as { stdout?: string }).stdout ?? "").trim() === "running";
}

/** Operator-chosen record name (e.g. "Mission 1"), separate from mission type id. */
type MissionPointNed = { n: number; e: number; d: number };
/** points = what the operator entered when starting (NED), not the YAML defaults. */
/** Circle maneuver shape (NED centre, depth, radius, +1 clockwise / -1 counter-clockwise). */
type MissionCircle = { n: number; e: number; d: number; radius: number; direction: number };
type MissionRunMeta = {
  kind: string;
  label: string | null;
  points: MissionPointNed[];
  circle?: MissionCircle | null;
};

// Persisted so a backend restart mid-mission keeps the label and the entered points.
const missionRunFile = guiDataFile("mission_run.json");
const legacyMissionRunFile = path.resolve(process.cwd(), "..", ".mav_gui_mission_run.json");

function loadMissionRunMeta(): Map<string, MissionRunMeta> {
  for (const f of [missionRunFile, legacyMissionRunFile]) {
    try {
      const j = JSON.parse(fs.readFileSync(f, "utf8")) as Record<string, MissionRunMeta>;
      return new Map(Object.entries(j ?? {}));
    } catch {}
  }
  return new Map();
}

function saveMissionRunMeta() {
  try {
    fs.writeFileSync(
      missionRunFile,
      JSON.stringify(Object.fromEntries(missionRunMetaByTarget), null, 2),
      "utf8"
    );
  } catch (e) {
    console.error(`[missions] could not save mission run info to ${missionRunFile}:`, e);
  }
}

const missionRunMetaByTarget = loadMissionRunMeta();

function circleDirection(v: unknown): number {
  if (typeof v === "string") {
    const s = v.trim().toLowerCase();
    return s === "ccw" || s === "counterclockwise" || s === "counter-clockwise" ? -1 : 1;
  }
  return typeof v === "number" && Number.isFinite(v) && v < 0 ? -1 : 1;
}

/** Circle the operator started (or the YAML defaults); null for any other mission kind. */
function missionCircleFrom(kind: string, raw: unknown): MissionCircle | null {
  if (kind !== "3d_circle" || !raw || typeof raw !== "object" || Array.isArray(raw)) return null;
  const b = raw as Record<string, unknown>;
  const num = (v: unknown) => (typeof v === "number" && Number.isFinite(v) ? v : null);
  const n = num(b.center_x) ?? num(b.x);
  const e = num(b.center_y) ?? num(b.y);
  const radius = num(b.radius);
  if (n == null || e == null || radius == null || radius <= 0) return null;
  return {
    n,
    e,
    d: num(b.depth) ?? num(b.z) ?? 0,
    radius,
    direction: circleDirection(b.direction),
  };
}

/** NED points (n=x, e=y, d=z) the mission was started with, from the start request body. */
function missionPointsFromBody(kind: string, raw: unknown): MissionPointNed[] {
  if (!raw || typeof raw !== "object" || Array.isArray(raw)) return [];
  const b = raw as Record<string, unknown>;
  const num = (v: unknown) => (typeof v === "number" && Number.isFinite(v) ? v : null);
  if (Array.isArray(b.points)) {
    const out: MissionPointNed[] = [];
    for (const p of b.points) {
      const q = (p ?? {}) as Record<string, unknown>;
      const x = num(q.x);
      const y = num(q.y);
      if (x == null || y == null) return [];
      out.push({ n: x, e: y, d: num(q.z) ?? 0 });
    }
    return out;
  }
  if (kind === "3d_depth") {
    const d = num(b.depth) ?? num(b.target_depth);
    return d == null ? [] : [{ n: 0, e: 0, d }];
  }
  const x = num(b.x) ?? num(b.target_x);
  const y = num(b.y) ?? num(b.target_y);
  if (x == null || y == null) return [];
  return [{ n: x, e: y, d: kind === "2d_station" ? 0 : num(b.z) ?? num(b.target_z) ?? 0 }];
}

function extractMissionLabel(raw: unknown): string | null {
  if (!raw || typeof raw !== "object" || Array.isArray(raw)) return null;
  const v = (raw as Record<string, unknown>).label;
  if (typeof v !== "string") return null;
  const trimmed = v.trim().replace(/\s+/g, " ");
  if (!trimmed) return null;
  return trimmed.slice(0, 80);
}

function rememberMissionRun(t: TargetSession, kind: string, rawBody: unknown) {
  missionRunMetaByTarget.set(t.id, {
    kind,
    label: extractMissionLabel(rawBody),
    points: missionPointsFromBody(kind, rawBody),
    circle: missionCircleFrom(kind, rawBody),
  });
  saveMissionRunMeta();
}

/** Start request hit an already-running mission: keep what we know about the running one. */
function rememberMissionRunIfNew(t: TargetSession, kind: string, rawBody: unknown) {
  const meta = missionRunMetaByTarget.get(t.id);
  if (meta && meta.kind === kind) return;
  rememberMissionRun(t, kind, rawBody);
}

function clearMissionRun(t: TargetSession) {
  if (missionRunMetaByTarget.delete(t.id)) saveMissionRunMeta();
}

function missionRunPointsFor(t: TargetSession, kind: string): MissionPointNed[] {
  const meta = missionRunMetaByTarget.get(t.id);
  return meta && meta.kind === kind ? meta.points ?? [] : [];
}

function missionRunCircleFor(t: TargetSession, kind: string): MissionCircle | null {
  const meta = missionRunMetaByTarget.get(t.id);
  return meta && meta.kind === kind ? meta.circle ?? null : null;
}

function missionRunLabelFor(t: TargetSession, kind: string): string | null {
  const meta = missionRunMetaByTarget.get(t.id);
  if (!meta || meta.kind !== kind) return null;
  return meta.label;
}

app.post(
  "/api/nav/start",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const body = NavStartBody.parse(req.body ?? {});

    // Prefer in-vehicle HTTP agent (same path as Sensors On). Do not require an
    // in-memory SSH session — that is cleared if the backend restarts while the
    // GUI still shows "connected".
    const via = await vehicleAgentNavStart(t, {
      mode: body.mode,
      ...(body.bagName ? { bagName: body.bagName } : {}),
    });
    if (
      sendIfAgent(res, via, (j) => {
        if (body.mode === "bag" && body.bagName) bagPlaybackActiveRun = body.bagName;
        if (j?.skipped) return;
        navLastKnownRunning = true;
      })
    ) {
      return;
    }

    const c = t.containerName ?? "auv";

    if (await probeNavigationRunning(t).then((r) => r.running).catch(() => false)) {
      res.json({ code: 0, stdout: "navigation: already running (skipped start)\n", skipped: true, mode: body.mode });
      return;
    }

    // ENU→NED is handled in-process by navigation_node (publishes /imu/data/ned).
    if (body.mode === "bag") {
      const bn = body.bagName?.trim() ?? "";
      if (!bn || !/^run\d+$/.test(bn)) {
        res.status(400).json({ code: 1, stderr: "bagName (e.g. run3) required for bag mode" });
        return;
      }
      const bagPath = `/workspaces/mavlab/rosbags/${bn}`;
      const playCmd = dockerRos2Detached(`ros2 bag play ${shSingleQuote(bagPath)} --clock`, c);
      const r1 = await execForTarget(t, bashLcInDir(t.auvDir, playCmd));
      if (r1.code !== 0) {
        const err = String(r1.stderr || r1.stdout || "");
        if (/All configured authentication methods failed/i.test(err)) {
          res.status(503).json({ code: 1, stderr: "Not connected to target. Connect to vehicle first, then start navigation." });
          return;
        }
        bagPlaybackActiveRun = null;
        res.status(500).json({ code: r1.code, stderr: r1.stderr || r1.stdout });
        return;
      }
      bagPlaybackActiveRun = bn;
      const navInner = buildNavigationNodeCmd(t, true);
      const navCmd = dockerRos2Detached(navInner, c);
      const r2 = await execForTarget(t, bashLcInDir(t.auvDir, navCmd));
      if (r2.code !== 0) {
        const err = String(r2.stderr || r2.stdout || "");
        if (/All configured authentication methods failed/i.test(err)) {
          res.status(503).json({ code: 1, stderr: "Not connected to target. Connect to vehicle first, then start navigation." });
          return;
        }
        res.status(500).json({ code: r2.code, stderr: r2.stderr || r2.stdout });
        return;
      }
    } else {
      const navInner = buildNavigationNodeCmd(t, false);
      const navCmd = dockerRos2Detached(navInner, c);
      const r = await execForTarget(t, bashLcInDir(t.auvDir, navCmd));
      if (r.code !== 0) {
        const err = String(r.stderr || r.stdout || "");
        if (/All configured authentication methods failed/i.test(err)) {
          res.status(503).json({ code: 1, stderr: "Not connected to target. Connect to vehicle first, then start navigation." });
          return;
        }
        res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
        return;
      }
    }
    const up = await waitForNavigationRunning(t);
    if (!up) {
      res.status(500).json({
        code: 1,
        stderr:
          "navigation_node did not stay running after start (check container logs/terminal and vessel config path).",
      });
      return;
    }
    res.json({ code: 0, mode: body.mode });
  })
);

app.post(
  "/api/nav/stop",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (
      sendIfAgent(res, await vehicleAgentNavStop(t), () => {
        navLastKnownRunning = false;
        bagPlaybackActiveRun = null;
      })
    ) {
      return;
    }
    const c = t.containerName ?? "auv";
    const killNavInner = `pkill -u mavlab -9 -f "navigation_node" >/dev/null 2>&1 || true`;
    const killImuInner = `pkill -u mavlab -9 -f "imu_enu_to_ned" >/dev/null 2>&1 || true`;
    const killBagInner = `pkill -u mavlab -9 -f "ros2 bag play" >/dev/null 2>&1 || true`;
    const killNav = `docker exec -u mavlab ${c} bash -lc "${killNavInner.replaceAll('"', '\\"')}"`;
    const killImu = `docker exec -u mavlab ${c} bash -lc "${killImuInner.replaceAll('"', '\\"')}"`;
    const killBag = `docker exec -u mavlab ${c} bash -lc "${killBagInner.replaceAll('"', '\\"')}"`;
    await execForTarget(t, killBag).catch(() => null);
    await execForTarget(t, killNav).catch(() => null);
    await execForTarget(t, killImu).catch(() => null);
    navLastKnownRunning = false;
    bagPlaybackActiveRun = null;
    res.json({ code: 0, stopped: true });
  })
);

// ── Perception (always-on YOLO + fusion; Start requires a registry model) ──
// Agent-only: it owns the container-side process and ROS parameter access.
const PERCEPTION_NEEDS_AGENT = {
  code: 1,
  stderr: "Vehicle agent not reachable. Perception is started through the vehicle agent; connect to the vehicle first.",
};
const PerceptionStartBody = z
  .object({
    cameraDetector: z.enum(["yolo", "agnostic"]).default("yolo"),
    cameraModel: z.string().optional().default(""),
  })
  .superRefine((body, ctx) => {
    if (body.cameraDetector === "yolo") {
      if (!/^[a-z][a-z0-9_]{0,31}$/.test(body.cameraModel || "")) {
        ctx.addIssue({
          code: z.ZodIssueCode.custom,
          path: ["cameraModel"],
          message: "cameraModel registry name required for yolo",
        });
      }
    }
  });

app.get(
  "/api/perception/status",
  asyncHandler(async (req, res) => {
    const via = await vehicleAgentPerceptionStatus(getTarget(req));
    if (!sendIfAgent(res, via)) res.status(503).json({ ...PERCEPTION_NEEDS_AGENT, perceptionRunning: false, nodes: {} });
  })
);

app.get(
  "/api/perception/models",
  asyncHandler(async (req, res) => {
    const via = await vehicleAgentPerceptionModels(getTarget(req));
    if (!sendIfAgent(res, via)) res.status(503).json(PERCEPTION_NEEDS_AGENT);
  })
);

app.post(
  "/api/perception/start",
  asyncHandler(async (req, res) => {
    const body = PerceptionStartBody.parse(req.body ?? {});
    const via = await vehicleAgentPerceptionStart(getTarget(req), body);
    if (!sendIfAgent(res, via)) res.status(503).json(PERCEPTION_NEEDS_AGENT);
  })
);

app.post(
  "/api/perception/stop",
  asyncHandler(async (req, res) => {
    const via = await vehicleAgentPerceptionStop(getTarget(req));
    if (!sendIfAgent(res, via)) res.status(503).json(PERCEPTION_NEEDS_AGENT);
  })
);

app.post(
  "/api/perception/model",
  asyncHandler(async (req, res) => {
    const { name } = z
      .object({ name: z.string().regex(/^([a-z][a-z0-9_]{0,31})?$/, "name must be a registry name") })
      .parse(req.body ?? {});
    const via = await vehicleAgentPerceptionSetModel(getTarget(req), name);
    if (!sendIfAgent(res, via)) res.status(503).json(PERCEPTION_NEEDS_AGENT);
  })
);

// ── Safety (always-on keep-out; no YOLO model) ──
const SAFETY_NEEDS_AGENT = {
  code: 1,
  stderr: "Vehicle agent not reachable. Safety is started through the vehicle agent; connect to the vehicle first.",
};

app.get(
  "/api/safety/status",
  asyncHandler(async (req, res) => {
    const via = await vehicleAgentSafetyStatus(getTarget(req));
    if (!sendIfAgent(res, via)) res.status(503).json({ ...SAFETY_NEEDS_AGENT, safetyRunning: false });
  })
);

app.post(
  "/api/safety/start",
  asyncHandler(async (req, res) => {
    const via = await vehicleAgentSafetyStart(getTarget(req));
    if (!sendIfAgent(res, via)) res.status(503).json(SAFETY_NEEDS_AGENT);
  })
);

app.post(
  "/api/safety/stop",
  asyncHandler(async (req, res) => {
    const via = await vehicleAgentSafetyStop(getTarget(req));
    if (!sendIfAgent(res, via)) res.status(503).json(SAFETY_NEEDS_AGENT);
  })
);

// ── Nav integrity (odometry watchdog → /guidance/nav_ok; co-started with Nav) ──
const NAV_INTEGRITY_NEEDS_AGENT = {
  code: 1,
  stderr:
    "Vehicle agent not reachable. Nav integrity is started through the vehicle agent; connect to the vehicle first.",
};

app.get(
  "/api/nav_integrity/status",
  asyncHandler(async (req, res) => {
    const via = await vehicleAgentNavIntegrityStatus(getTarget(req));
    if (!sendIfAgent(res, via)) {
      res.status(503).json({
        ...NAV_INTEGRITY_NEEDS_AGENT,
        navIntegrityRunning: false,
        navOk: null,
        reason: "",
        latched: false,
      });
    }
  })
);

app.post(
  "/api/nav_integrity/start",
  asyncHandler(async (req, res) => {
    const via = await vehicleAgentNavIntegrityStart(getTarget(req));
    if (!sendIfAgent(res, via)) res.status(503).json(NAV_INTEGRITY_NEEDS_AGENT);
  })
);

app.post(
  "/api/nav_integrity/stop",
  asyncHandler(async (req, res) => {
    const via = await vehicleAgentNavIntegrityStop(getTarget(req));
    if (!sendIfAgent(res, via)) res.status(503).json(NAV_INTEGRITY_NEEDS_AGENT);
  })
);

const calibratedCameraParam = z.enum(["frontcam", "bottomcam"]);
const calibrationSizeParam = z.string().regex(/^\d{2,4}x\d{2,4}$/);

app.get(
  "/api/sensors/:cam/calibration/:size",
  asyncHandler(async (req, res) => {
    const cam = calibratedCameraParam.parse(req.params.cam);
    const size = calibrationSizeParam.parse(req.params.size);
    const via = await vehicleAgentCameraCalibrationGet(getTarget(req), cam, size);
    if (!sendIfAgent(res, via)) res.status(503).json(PERCEPTION_NEEDS_AGENT);
  })
);

app.post(
  "/api/sensors/:cam/calibration/:size",
  asyncHandler(async (req, res) => {
    const cam = calibratedCameraParam.parse(req.params.cam);
    const size = calibrationSizeParam.parse(req.params.size);
    // The agent validates ranges and writes calibration/<cam>/<W>x<H>.yaml.
    const body = z
      .object({ fx: z.number(), fy: z.number(), cx: z.number(), cy: z.number() })
      .strict()
      .parse(req.body ?? {});
    const via = await vehicleAgentCameraCalibrationSet(getTarget(req), cam, size, body);
    if (!sendIfAgent(res, via)) res.status(503).json(PERCEPTION_NEEDS_AGENT);
  })
);

app.get(
  "/api/perception/geometry",
  asyncHandler(async (req, res) => {
    const via = await vehicleAgentPerceptionGeometryGet(getTarget(req));
    if (!sendIfAgent(res, via)) res.status(503).json(PERCEPTION_NEEDS_AGENT);
  })
);

app.post(
  "/api/perception/geometry",
  asyncHandler(async (req, res) => {
    // The agent validates every key and range; here only require a flat object of numbers.
    const body = z.record(z.string(), z.number()).parse(req.body ?? {});
    const via = await vehicleAgentPerceptionGeometrySet(getTarget(req), body);
    if (!sendIfAgent(res, via)) res.status(503).json(PERCEPTION_NEEDS_AGENT);
  })
);

app.get(
  "/api/nav/status",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const via = await vehicleAgentNavStatus(t);
    if (via.handled && via.json && typeof via.json.navigationRunning === "boolean") {
      navLastKnownRunning = !!via.json.navigationRunning;
      if (via.json.bagRun) bagPlaybackActiveRun = String(via.json.bagRun);
      else if (via.json.bagPlayback === false) bagPlaybackActiveRun = null;
      res.json({
        navigationRunning: !!via.json.navigationRunning,
        bagPlayback: !!via.json.bagPlayback,
        bagRun: via.json.bagRun ?? bagPlaybackActiveRun,
        statusTimeout: !!via.json.statusTimeout,
      });
      return;
    }
    const navProbe = await probeNavigationRunning(t, 1800);
    const navigationRunning = navProbe.timedOut ? navLastKnownRunning : navProbe.running;
    if (!navProbe.timedOut) navLastKnownRunning = navProbe.running;

    let bagPlayback = !!bagPlaybackActiveRun;
    if (bagPlaybackActiveRun) {
      const cmdPlay = dockerRos2(
        `(pgrep -af "ros2 bag play" 2>/dev/null | grep -v pgrep | grep -q . && echo running || echo stopped)`,
        t.containerName
      );
      const r2 = await execForTarget(t, bashLcInDir(t.auvDir, cmdPlay), 2000);
      const stillRunning = (r2.stdout ?? "").trim() === "running";
      if (!stillRunning) {
        bagPlaybackActiveRun = null;
        bagPlayback = false;
      }
    }
    res.json({
      navigationRunning,
      bagPlayback,
      bagRun: bagPlaybackActiveRun,
      statusTimeout: navProbe.timedOut,
    });
  })
);

function navigationVesselYamlCandidates(t: TargetSession): string[] {
  // Prefer vehicle-specific vessel_data.yml when present (same order as nav start / agent).
  return [
    `${t.auvDir}/code_ws/src/auv_navigation/config/vessel_data.yml`,
    `${t.auvDir}/code_ws/src/auv_navigation/config/vessel_data.example.yml`,
  ];
}

function navigationVesselYamlResolveScript(candidates: string[]): string[] {
  return [
    "import os",
    `cands = ${JSON.stringify(candidates)}`,
    "path = next((p for p in cands if os.path.isfile(p)), None)",
    "if not path: raise SystemExit('vessel_data.yml / vessel_data.example.yml not found')",
  ];
}

app.get(
  "/api/nav/ekf-params",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (sendIfAgent(res, await vehicleAgentEkfGet(t))) return;
    const candidates = navigationVesselYamlCandidates(t);
    const script = [
      "python3 - <<'PY'",
      "import json, re",
      ...navigationVesselYamlResolveScript(candidates),
      "num_re = re.compile(r'^\\s*([a-z_]+):\\s*([-+]?\\d*\\.?\\d+(?:[eE][-+]?\\d+)?)\\s*(?:#.*)?$')",
      "bool_re = re.compile(r'^\\s*([a-z_]+):\\s*(true|false)\\s*(?:#.*)?$', re.I)",
      "arr_re = re.compile(r'^\\s*([a-z_]+):\\s*\\[(.*)\\]\\s*$')",
      "sensor_re = re.compile(r'^\\s*-\\s*sensor_type:\\s*([A-Z0-9_]+)\\s*$')",
      "with open(path, 'r', encoding='utf-8') as f:",
      "    lines = f.readlines()",
      "top = {}",
      "for line in lines:",
      "    ln = line.rstrip('\\n')",
      "    m = num_re.match(ln)",
      "    top_nums = ('time_step','pool_depth','dvl_depth_from_surface','mahalanobis_gate','dvl_dr_xy_snap_m','attitude_snap_deg','altitude_depth_snap_m','altitude_max_step_m','altitude_max_rate_mps','dvl_velocity_r_floor','dvl_dr_r_floor','gyro_bias_samples','altitude_tilt_gate_deg')",
      "    top_bools = ('ungate_dvl_velocity','ungate_dvl_dr','force_dvl_dr_xy','ungate_imu','force_imu_attitude','ungate_altitude_depth','force_altitude_depth','dvl_dr_xy_only','dvl_dr_position_only_h','depth_from_altitude','use_dvl_altitude','altitude_cos_correction')",
      "    if m and m.group(1) in top_nums:",
      "        top[m.group(1)] = float(m.group(2))",
      "        continue",
      "    b = bool_re.match(ln)",
      "    if b and b.group(1) in top_bools:",
      "        top[b.group(1)] = b.group(2).lower() == 'true'",
      "sensor_ranges = {}",
      "order = []",
      "for i, line in enumerate(lines):",
      "    m = sensor_re.match(line.rstrip('\\n'))",
      "    if m:",
      "        st = m.group(1)",
      "        sensor_ranges[st] = [i, len(lines)]",
      "        order.append(st)",
      "for i in range(len(order)-1):",
      "    sensor_ranges[order[i]][1] = sensor_ranges[order[i+1]][0]",
      "def read_sensor(st):",
      "    if st not in sensor_ranges:",
      "        return {}",
      "    s, e = sensor_ranges[st]",
      "    out = {}",
      "    for i in range(s+1, e):",
      "        ln = lines[i].rstrip('\\n')",
      "        m = num_re.match(ln)",
      "        if m:",
      "            out[m.group(1)] = float(m.group(2))",
      "            continue",
      "        a = arr_re.match(ln)",
      "        if a and a.group(1) in ('sensor_location','sensor_orientation'):",
      "            raw = a.group(2).strip()",
      "            out[a.group(1)] = [] if raw == '' else [float(x.strip()) for x in raw.split(',') if x.strip()]",
      "    return out",
      "imu = read_sensor('IMU') or read_sensor('IMU_SBG')",
      "depth = read_sensor('ARDUINO_DEPTH')",
      "dvl = read_sensor('DVL')",
      "dvl_dr = read_sensor('DVL_DR')",
      "ping = read_sensor('PING_RANGE')",
      "out = {",
      "  'time_step': float(top.get('time_step', 0.1)),",
      "  'pool_depth': float(top.get('pool_depth', 3.0)),",
      "  'dvl_depth_from_surface': float(top.get('dvl_depth_from_surface', 0.45)),",
      "  'mahalanobis_gate': float(top.get('mahalanobis_gate', 25.0)),",
      "  'dvl_dr_xy_snap_m': float(top.get('dvl_dr_xy_snap_m', 0.35)),",
      "  'attitude_snap_deg': float(top.get('attitude_snap_deg', 20.0)),",
      "  'altitude_depth_snap_m': float(top.get('altitude_depth_snap_m', 0.5)),",
      "  'altitude_max_step_m': float(top.get('altitude_max_step_m', 0.35)),",
      "  'altitude_max_rate_mps': float(top.get('altitude_max_rate_mps', 0.8)),",
      "  'dvl_velocity_r_floor': float(top.get('dvl_velocity_r_floor', 0.0001)),",
      "  'dvl_dr_r_floor': float(top.get('dvl_dr_r_floor', 0.001)),",
      "  'gyro_bias_samples': float(top.get('gyro_bias_samples', 25)),",
      "  'altitude_tilt_gate_deg': float(top.get('altitude_tilt_gate_deg', 12.0)),",
      "  'ungate_dvl_velocity': bool(top.get('ungate_dvl_velocity', True)),",
      "  'ungate_dvl_dr': bool(top.get('ungate_dvl_dr', True)),",
      "  'force_dvl_dr_xy': bool(top.get('force_dvl_dr_xy', True)),",
      "  'ungate_imu': bool(top.get('ungate_imu', True)),",
      "  'force_imu_attitude': bool(top.get('force_imu_attitude', True)),",
      "  'ungate_altitude_depth': bool(top.get('ungate_altitude_depth', True)),",
      "  'force_altitude_depth': bool(top.get('force_altitude_depth', True)),",
      "  'dvl_dr_xy_only': bool(top.get('dvl_dr_xy_only', True)),",
      "  'dvl_dr_position_only_h': bool(top.get('dvl_dr_position_only_h', True)),",
      "  'depth_from_altitude': bool(top.get('depth_from_altitude', True)),",
      "  'use_dvl_altitude': bool(top.get('use_dvl_altitude', True)),",
      "  'altitude_cos_correction': bool(top.get('altitude_cos_correction', True)),",
      "  'imu_default_gyro_variance': float(imu.get('default_gyro_variance', 0.001)),",
      "  'imu_default_accel_variance': float(imu.get('default_accel_variance', 0.005)),",
      "  'arduino_depth_default_variance': float(depth.get('default_variance', 0.005)),",
      "  'arduino_depth_present': bool(depth),",
      "  'dvl_default_velocity_variance': float(dvl.get('default_velocity_variance', 0.0005)),",
      "  'dvl_default_altitude_variance': float(dvl.get('default_altitude_variance', 0.002)),",
      "  'dvl_dr_min_position_variance': float(dvl_dr.get('min_position_variance', 0.0005)),",
      "  'dvl_dr_position_variance_scale': float(dvl_dr.get('position_variance_scale', 1.0)),",
      "  'dvl_dr_drift_rate': float(dvl_dr.get('dr_drift_rate', 0.0)),",
      "  'ping_range_default_variance': float(ping.get('default_variance', 0.001)),",
      "  'imu_sbg_sensor_location': [float(x) for x in (imu.get('sensor_location') or [0.0, 0.0, -0.3591])],",
      "  'imu_sbg_sensor_orientation': [float(x) for x in (imu.get('sensor_orientation') or [0.0, 0.0, 0.0])],",
      "  'arduino_depth_sensor_location': [float(x) for x in (depth.get('sensor_location') or [0.0, 0.0, 0.0])],",
      "  'arduino_depth_sensor_orientation': [float(x) for x in (depth.get('sensor_orientation') or [0.0, 0.0, 0.0])],",
      "  'dvl_sensor_location': [float(x) for x in (dvl.get('sensor_location') or [0.0, 0.0, 0.0])],",
      "  'dvl_sensor_orientation': [float(x) for x in (dvl.get('sensor_orientation') or [0.0, 0.0, 0.0])],",
      "  'dvl_dr_sensor_location': [float(x) for x in (dvl_dr.get('sensor_location') or [0.0, 0.0, 0.0])],",
      "  'dvl_dr_sensor_orientation': [float(x) for x in (dvl_dr.get('sensor_orientation') or [0.0, 0.0, 0.0])],",
      "  'ping_range_sensor_location': [float(x) for x in (ping.get('sensor_location') or [-0.307062, 0.0, -0.11])],",
      "  'ping_range_sensor_orientation': [float(x) for x in (ping.get('sensor_orientation') or [0.0, 0.0, 0.0])],",
      "}",
      "print(json.dumps(out))",
      "PY",
    ].join("\n");
    const r = await execForTarget(t, bashLcInDir(t.auvDir, script));
    if (r.code !== 0) {
      const err = String(r.stderr || r.stdout || "");
      if (/All configured authentication methods failed/i.test(err)) {
        res.status(503).json({ code: 1, stderr: "Not connected to target. Connect to vehicle first, then reload EKF params." });
        return;
      }
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    const parsed = JSON.parse(String(r.stdout ?? "{}"));
    res.json(parsed);
  })
);

app.post(
  "/api/nav/ekf-params",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const candidates = navigationVesselYamlCandidates(t);
    const body = NavEkfParamsBody.parse(req.body ?? {});
    if (sendIfAgent(res, await vehicleAgentEkfSet(t, body))) return;
    const payload = JSON.stringify(body);
    const script = [
      "python3 - <<'PY'",
      "import json, re",
      ...navigationVesselYamlResolveScript(candidates),
      `updates = json.loads(${shSingleQuote(payload)})`,
      "num_re = re.compile(r'^\\s*([a-z_]+):\\s*([-+]?\\d*\\.?\\d+(?:[eE][-+]?\\d+)?)\\s*(?:#.*)?$')",
      "bool_re = re.compile(r'^\\s*([a-z_]+):\\s*(true|false)\\s*(?:#.*)?$', re.I)",
      "sensor_re = re.compile(r'^\\s*-\\s*sensor_type:\\s*([A-Z0-9_]+)\\s*$')",
      "with open(path, 'r', encoding='utf-8') as f:",
      "    lines = f.readlines()",
      "def fmt(v):",
      "    return f'{float(v):.6f}'",
      "def update_top(key, value):",
      "    for i, line in enumerate(lines):",
      "      m = num_re.match(line.rstrip('\\n'))",
      "      if m and m.group(1) == key:",
      "        indent = line[:len(line)-len(line.lstrip())]",
      "        lines[i] = f'{indent}{key}: {fmt(value)}\\n'",
      "        return True",
      "    return False",
      "def update_top_bool(key, value):",
      "    want = 'true' if value else 'false'",
      "    for i, line in enumerate(lines):",
      "      m = bool_re.match(line.rstrip('\\n'))",
      "      if m and m.group(1) == key:",
      "        indent = line[:len(line)-len(line.lstrip())]",
      "        lines[i] = f'{indent}{key}: {want}\\n'",
      "        return True",
      "    return False",
      "def sensor_block(sensor_type):",
      "    start = None",
      "    for i, line in enumerate(lines):",
      "      m = sensor_re.match(line.rstrip('\\n'))",
      "      if m and m.group(1) == sensor_type:",
      "        start = i",
      "        break",
      "    if start is None:",
      "      return None, None",
      "    end = len(lines)",
      "    for j in range(start+1, len(lines)):",
      "      if sensor_re.match(lines[j].rstrip('\\n')):",
      "        end = j",
      "        break",
      "    return start, end",
      "def update_sensor(sensor_type, key, value):",
      "    s, e = sensor_block(sensor_type)",
      "    if s is None:",
      "      return False",
      "    for i in range(s+1, e):",
      "      m = num_re.match(lines[i].rstrip('\\n'))",
      "      if m and m.group(1) == key:",
      "        indent = lines[i][:len(lines[i])-len(lines[i].lstrip())]",
      "        lines[i] = f'{indent}{key}: {fmt(value)}\\n'",
      "        return True",
      "    return False",
      "def update_sensor_array(sensor_type, key, arr):",
      "    s, e = sensor_block(sensor_type)",
      "    if s is None:",
      "      return False",
      "    arr_txt = ', '.join(fmt(v) for v in arr)",
      "    for i in range(s+1, e):",
      "      ls = lines[i].rstrip('\\n')",
      "      if re.match(r'^\\s*' + re.escape(key) + r':\\s*\\[.*\\]\\s*$', ls):",
      "        indent = lines[i][:len(lines[i])-len(lines[i].lstrip())]",
      "        lines[i] = f'{indent}{key}: [{arr_txt}]\\n'",
      "        return True",
      "    return False",
      "def update_imu(key, value):",
      "    return update_sensor('IMU', key, value) or update_sensor('IMU_SBG', key, value)",
      "def update_imu_array(key, values):",
      "    return update_sensor_array('IMU', key, values) or update_sensor_array('IMU_SBG', key, values)",
      "ok = True",
      "top_nums = ['time_step','pool_depth','dvl_depth_from_surface','mahalanobis_gate','dvl_dr_xy_snap_m','attitude_snap_deg','altitude_depth_snap_m','altitude_max_step_m','altitude_max_rate_mps','dvl_velocity_r_floor','dvl_dr_r_floor','gyro_bias_samples','altitude_tilt_gate_deg']",
      "top_bools = ['ungate_dvl_velocity','ungate_dvl_dr','force_dvl_dr_xy','ungate_imu','force_imu_attitude','ungate_altitude_depth','force_altitude_depth','dvl_dr_xy_only','dvl_dr_position_only_h','depth_from_altitude','use_dvl_altitude','altitude_cos_correction']",
      "for k in top_nums:",
      "    if k in updates: ok = update_top(k, updates[k]) and ok",
      "for k in top_bools:",
      "    if k in updates: ok = update_top_bool(k, updates[k]) and ok",
      "ok = update_imu('default_gyro_variance', updates['imu_default_gyro_variance']) and ok",
      "ok = update_imu('default_accel_variance', updates['imu_default_accel_variance']) and ok",
      "if sensor_block('ARDUINO_DEPTH')[0] is not None:",
      "    if 'arduino_depth_default_variance' in updates: ok = update_sensor('ARDUINO_DEPTH', 'default_variance', updates['arduino_depth_default_variance']) and ok",
      "    if 'arduino_depth_sensor_location' in updates: ok = update_sensor_array('ARDUINO_DEPTH', 'sensor_location', updates['arduino_depth_sensor_location']) and ok",
      "    if 'arduino_depth_sensor_orientation' in updates: ok = update_sensor_array('ARDUINO_DEPTH', 'sensor_orientation', updates['arduino_depth_sensor_orientation']) and ok",
      "ok = update_sensor('DVL', 'default_velocity_variance', updates['dvl_default_velocity_variance']) and ok",
      "if 'dvl_default_altitude_variance' in updates: ok = update_sensor('DVL', 'default_altitude_variance', updates['dvl_default_altitude_variance']) and ok",
      "ok = update_sensor('DVL_DR', 'min_position_variance', updates['dvl_dr_min_position_variance']) and ok",
      "ok = update_sensor('DVL_DR', 'position_variance_scale', updates['dvl_dr_position_variance_scale']) and ok",
      "ok = update_sensor('DVL_DR', 'dr_drift_rate', updates['dvl_dr_drift_rate']) and ok",
      "ok = update_sensor('PING_RANGE', 'default_variance', updates['ping_range_default_variance']) and ok",
      "ok = update_imu_array('sensor_location', updates['imu_sbg_sensor_location']) and ok",
      "ok = update_imu_array('sensor_orientation', updates['imu_sbg_sensor_orientation']) and ok",
      "ok = update_sensor_array('DVL', 'sensor_location', updates['dvl_sensor_location']) and ok",
      "ok = update_sensor_array('DVL', 'sensor_orientation', updates['dvl_sensor_orientation']) and ok",
      "ok = update_sensor_array('DVL_DR', 'sensor_location', updates['dvl_dr_sensor_location']) and ok",
      "ok = update_sensor_array('DVL_DR', 'sensor_orientation', updates['dvl_dr_sensor_orientation']) and ok",
      "ok = update_sensor_array('PING_RANGE', 'sensor_location', updates['ping_range_sensor_location']) and ok",
      "ok = update_sensor_array('PING_RANGE', 'sensor_orientation', updates['ping_range_sensor_orientation']) and ok",
      "if not ok:",
      "    raise RuntimeError('Failed to update one or more EKF keys in vessel YAML')",
      "with open(path, 'w', encoding='utf-8') as f:",
      "    f.writelines(lines)",
      "print(json.dumps({'ok': True}))",
      "PY",
    ].join("\n");
    const r = await execForTarget(t, bashLcInDir(t.auvDir, script));
    if (r.code !== 0) {
      const err = String(r.stderr || r.stdout || "");
      if (/All configured authentication methods failed/i.test(err)) {
        res.status(503).json({ code: 1, stderr: "Not connected to target. Connect to vehicle first, then save EKF params." });
        return;
      }
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    res.json({ code: 0, saved: true });
  })
);

// ── 2D Control stack + Missions ─────────────────────────────────────────
app.get(
  "/api/control2d/status",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const running = await controlProcessRunning(t, false);
    res.json({ running });
  })
);

app.post(
  "/api/control2d/start",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (sendIfAgent(res, await vehicleAgentControlStart(t, false))) return;
    if (await controlProcessRunning(t, false)) {
      res.json({ code: 0, stdout: "control2d: already running (skipped start)\n", skipped: true });
      return;
    }
    const c = t.containerName ?? "auv";
    const paramsFile = `${t.auvDir}/code_ws/src/auv_2d_control/config/control_2d_default.yaml`;
    const launchCmd = dockerRos2Detached(
      `ros2 launch auv_2d_control control_2d.launch.py params_file:=${shSingleQuote(paramsFile)}`,
      c
    );
    const r = await execForTarget(t, bashLcInDir(t.auvDir, launchCmd));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    res.json({ code: 0 });
  })
);

app.post(
  "/api/control2d/stop",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (sendIfAgent(res, await vehicleAgentControlStop(t, false))) return;
    const c = t.containerName ?? "auv";
    const pattern = controlStopPattern(false);
    const inner = `pkill -u mavlab -9 -f ${shSingleQuote(pattern)} >/dev/null 2>&1 || true`;
    const cmd = `docker exec -u mavlab ${c} bash -lc "${inner.replaceAll('"', '\\"')}"`;
    const r = await execForTarget(t, cmd);
    res.json(r);
  })
);

const Control2dPidBody = z.object({
  kp_u: z.number(),
  ki_u: z.number(),
  kd_u: z.number(),
  kp_v: z.number(),
  ki_v: z.number(),
  kd_v: z.number(),
  kp_yaw: z.number(),
  ki_yaw: z.number(),
  kd_yaw: z.number(),
  kp_xy: z.number(),
  kd_xy: z.number(),
  max_xy_speed: z.number(),
  max_surge_speed: z.number().optional(),
  max_sway_speed: z.number().optional(),
});

const CONTROL_3D_PID_KEYS = [
  "kp_xy",
  "kd_xy",
  "kp_z",
  "kd_z",
  "ki_z",
  "heave_bias",
  "z_integral_limit",
  "kp_yaw",
  "kd_yaw",
  "kp_roll",
  "kd_roll",
  "ki_roll",
  "kp_pitch",
  "kd_pitch",
  "ki_pitch",
  "lim_surge",
  "lim_sway",
  "lim_heave",
  "lim_roll",
  "lim_pitch",
  "lim_yaw",
  "max_xy_speed",
  "heave_priority_depth",
  "hydro_max",
  "kp_u",
  "ki_u",
  "kd_u",
  "kp_v",
  "ki_v",
  "kd_v",
  "max_surge_speed",
  "max_sway_speed",
] as const;

const Control3dPidBody = z.object(
  Object.fromEntries(CONTROL_3D_PID_KEYS.map((k) => [k, z.number()])) as Record<
    (typeof CONTROL_3D_PID_KEYS)[number],
    z.ZodNumber
  >
);

function control2dYamlPath(t: TargetSession): string {
  return `${t.auvDir}/code_ws/src/auv_2d_control/config/control_2d_default.yaml`;
}

function control3dYamlPath(t: TargetSession): string {
  return `${t.auvDir}/code_ws/src/auv_3d_pid_control/config/pid_control_default.yaml`;
}

app.get(
  "/api/control2d/pid",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (sendIfAgent(res, await vehicleAgentControlPidGet(t, false))) return;
    const yamlPath = control2dYamlPath(t);
    const script = [
      "python3 - <<'PY'",
      "import json, re",
      `path = ${shSingleQuote(yamlPath)}`,
      "keys = ['kp_u','ki_u','kd_u','kp_v','ki_v','kd_v','kp_yaw','ki_yaw','kd_yaw','kp_xy','kd_xy','max_xy_speed','max_surge_speed','max_sway_speed']",
      "vals = {}",
      "num_re = re.compile(r'^\\s*([a-z_]+):\\s*([-+]?\\d*\\.?\\d+(?:[eE][-+]?\\d+)?)\\s*(?:#.*)?$')",
      "with open(path, 'r', encoding='utf-8') as f:",
      "    for line in f:",
      "        m = num_re.match(line.rstrip('\\n'))",
      "        if m and m.group(1) in keys:",
      "            vals[m.group(1)] = float(m.group(2))",
      "print(json.dumps(vals))",
      "PY",
    ].join("\n");
    const r = await execForTarget(t, bashLcInDir(t.auvDir, script));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    const parsed = JSON.parse(String(r.stdout ?? "{}"));
    res.json(parsed);
  })
);

app.post(
  "/api/control2d/pid",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const yamlPath = control2dYamlPath(t);
    const body = Control2dPidBody.parse(req.body ?? {});
    if (sendIfAgent(res, await vehicleAgentControlPidSet(t, false, body))) return;
    const payload = JSON.stringify(body);
    const script = [
      "python3 - <<'PY'",
      "import json, re",
      `path = ${shSingleQuote(yamlPath)}`,
      `updates = json.loads(${shSingleQuote(payload)})`,
      "num_re = re.compile(r'^\\s*([a-z_]+):\\s*([-+]?\\d*\\.?\\d+(?:[eE][-+]?\\d+)?)\\s*(?:#.*)?$')",
      "with open(path, 'r', encoding='utf-8') as f:",
      "    lines = f.readlines()",
      "out = []",
      "seen = set()",
      "for line in lines:",
      "    m = num_re.match(line.rstrip('\\n'))",
      "    if m and m.group(1) in updates:",
      "        k = m.group(1)",
      "        indent = line[: len(line) - len(line.lstrip())]",
      "        out.append(f\"{indent}{k}: {updates[k]:.6f}\\n\")",
      "        seen.add(k)",
      "    else:",
      "        out.append(line)",
      "missing = [k for k in updates.keys() if k not in seen]",
      "if missing:",
      "    raise RuntimeError('Missing keys in YAML: ' + ','.join(missing))",
      "with open(path, 'w', encoding='utf-8') as f:",
      "    f.writelines(out)",
      "print(json.dumps({'ok': True}))",
      "PY",
    ].join("\n");
    const r = await execForTarget(t, bashLcInDir(t.auvDir, script));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    res.json({ code: 0, saved: true });
  })
);

app.get(
  "/api/control3d/status",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const running = await controlProcessRunning(t, true);
    res.json({ running });
  })
);

app.post(
  "/api/control3d/start",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (sendIfAgent(res, await vehicleAgentControlStart(t, true))) return;
    if (await controlProcessRunning(t, true)) {
      res.json({ code: 0, stdout: "control3d: already running (skipped start)\n", skipped: true });
      return;
    }
    const c = t.containerName ?? "auv";
    const paramsFile = `${t.auvDir}/code_ws/src/auv_3d_pid_control/config/pid_control_default.yaml`;
    const launchCmd = dockerRos2Detached(
      `ros2 launch auv_3d_pid_control pid_control.launch.py params_file:=${shSingleQuote(paramsFile)}`,
      c
    );
    const r = await execForTarget(t, bashLcInDir(t.auvDir, launchCmd));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    res.json({ code: 0 });
  })
);

app.post(
  "/api/control3d/stop",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (sendIfAgent(res, await vehicleAgentControlStop(t, true))) return;
    const c = t.containerName ?? "auv";
    const pattern = controlStopPattern(true);
    const inner = `pkill -u mavlab -9 -f ${shSingleQuote(pattern)} >/dev/null 2>&1 || true`;
    const cmd = `docker exec -u mavlab ${c} bash -lc "${inner.replaceAll('"', '\\"')}"`;
    const r = await execForTarget(t, cmd);
    res.json(r);
  })
);

app.get(
  "/api/control3d/pid",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (sendIfAgent(res, await vehicleAgentControlPidGet(t, true))) return;
    const yamlPath = control3dYamlPath(t);
    const script = [
      "python3 - <<'PY'",
      "import json, re",
      `path = ${shSingleQuote(yamlPath)}`,
      `keys = ${JSON.stringify([...CONTROL_3D_PID_KEYS])}`,
      "vals = {}",
      "num_re = re.compile(r'^\\s*([a-z_]+):\\s*([-+]?\\d*\\.?\\d+(?:[eE][-+]?\\d+)?)\\s*(?:#.*)?$')",
      "with open(path, 'r', encoding='utf-8') as f:",
      "    for line in f:",
      "        m = num_re.match(line.rstrip('\\n'))",
      "        if m and m.group(1) in keys:",
      "            vals[m.group(1)] = float(m.group(2))",
      "print(json.dumps(vals))",
      "PY",
    ].join("\n");
    const r = await execForTarget(t, bashLcInDir(t.auvDir, script));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    const parsed = JSON.parse(String(r.stdout ?? "{}"));
    res.json(parsed);
  })
);

app.post(
  "/api/control3d/pid",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const yamlPath = control3dYamlPath(t);
    const body = Control3dPidBody.parse(req.body ?? {});
    if (sendIfAgent(res, await vehicleAgentControlPidSet(t, true, body))) return;
    const payload = JSON.stringify(body);
    const script = [
      "python3 - <<'PY'",
      "import json, re",
      `path = ${shSingleQuote(yamlPath)}`,
      `updates = json.loads(${shSingleQuote(payload)})`,
      "num_re = re.compile(r'^\\s*([a-z_]+):\\s*([-+]?\\d*\\.?\\d+(?:[eE][-+]?\\d+)?)\\s*(?:#.*)?$')",
      "with open(path, 'r', encoding='utf-8') as f:",
      "    lines = f.readlines()",
      "out = []",
      "seen = set()",
      "for line in lines:",
      "    m = num_re.match(line.rstrip('\\n'))",
      "    if m and m.group(1) in updates:",
      "        k = m.group(1)",
      "        indent = line[: len(line) - len(line.lstrip())]",
      "        out.append(f\"{indent}{k}: {updates[k]:.6f}\\n\")",
      "        seen.add(k)",
      "    else:",
      "        out.append(line)",
      "missing = [k for k in updates.keys() if k not in seen]",
      "if missing:",
      "    raise RuntimeError('Missing keys in YAML: ' + ','.join(missing))",
      "with open(path, 'w', encoding='utf-8') as f:",
      "    f.writelines(out)",
      "print(json.dumps({'ok': True}))",
      "PY",
    ].join("\n");
    const r = await execForTarget(t, bashLcInDir(t.auvDir, script));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    res.json({ code: 0, saved: true });
  })
);

const PointTrackingBody = z.object({
  points: z.array(z.object({ x: z.number(), y: z.number() })).min(2),
  u_cruise: z.number().finite().min(0.02).max(0.6).optional(),
});

// Pure guidance tuning keys (speeds are set per-mission on Start, separate from guidance tuning).
const LOS_PARAM_KEYS = [
  "lookahead",
  "acceptance_radius",
  "switch_alongtrack_margin",
  "turn_slow_deg",
  "turn_stop_deg",
  "corner_slow_dist",
] as const;
const ILOS_PARAM_KEYS = [...LOS_PARAM_KEYS, "ilos_ki", "ilos_int_limit"] as const;
const DEPTH_GATE_PARAM_KEYS = ["depth_gate", "depth_lost_gate"] as const;
const LOS_3D_PARAM_KEYS = [...LOS_PARAM_KEYS, ...DEPTH_GATE_PARAM_KEYS] as const;
const ILOS_3D_PARAM_KEYS = [...ILOS_PARAM_KEYS, ...DEPTH_GATE_PARAM_KEYS] as const;

function numberSchema<K extends string>(keys: readonly K[]) {
  return z.object(Object.fromEntries(keys.map((k) => [k, z.number()])) as Record<K, z.ZodNumber>);
}

const PointTrackingParamsBody = numberSchema(ILOS_PARAM_KEYS);
const PointTrackingLosParamsBody = numberSchema(LOS_PARAM_KEYS);

const PointTracking3dBody = z.object({
  points: z
    .array(
      z.object({
        x: z.number(),
        y: z.number(),
        z: z.number(),
        // Optional per-waypoint attitude (deg): roll/pitch held on the leg toward the waypoint,
        // last waypoint's yaw held at the end.
        roll: z.number().finite().optional(),
        pitch: z.number().finite().optional(),
        yaw: z.number().finite().optional(),
      })
    )
    .min(2),
  u_cruise: z.number().finite().min(0.02).max(0.6).optional(),
  glide_heave_speed: z.number().finite().min(0.02).max(0.6).optional(),
});

function waypointAttitudeArgs(points: Array<{ roll?: number; pitch?: number; yaw?: number }>): string {
  let out = "";
  for (const [key, param] of [
    ["roll", "waypoints_roll"],
    ["pitch", "waypoints_pitch"],
    ["yaw", "waypoints_yaw"],
  ] as const) {
    if (points.every((p) => p[key] != null)) {
      out += ` -p ${param}:="[${points.map((p) => Number(p[key]).toFixed(3)).join(", ")}]"`;
    }
  }
  return out;
}

const PointTracking3dParamsBody = numberSchema(ILOS_3D_PARAM_KEYS);
const PointTracking3dLosParamsBody = numberSchema(LOS_3D_PARAM_KEYS);

function pointTrackingIlosYamlPath(t: TargetSession): string {
  return `${t.auvDir}/code_ws/src/auv_2d_missions/config/point_tracking/point_tracking_ilos.yaml`;
}

function pointTrackingLosYamlPath(t: TargetSession): string {
  return `${t.auvDir}/code_ws/src/auv_2d_missions/config/point_tracking/point_tracking_los.yaml`;
}

function pointTracking3dYamlPath(t: TargetSession): string {
  return `${t.auvDir}/code_ws/src/auv_3d_missions/config/point_tracking/point_tracking_ilos_3d.yaml`;
}

function pointTracking3dLosYamlPath(t: TargetSession): string {
  return `${t.auvDir}/code_ws/src/auv_3d_missions/config/point_tracking/point_tracking_los_3d.yaml`;
}

function depthControl3dYamlPath(t: TargetSession): string {
  return `${t.auvDir}/code_ws/src/auv_3d_missions/config/depth_control/depth_control_3d.yaml`;
}

const DepthControl3dBody = z.object({
  depth: z.number().finite(),
  dive_speed: z.number().finite().min(0.02).max(0.6).optional(),
});

const DepthControl3dParamsBody = z.object({
  target_depth: z.number().optional(),
  dive_speed: z.number().optional(),
  depth_tolerance: z.number(),
});

function stationKeeping2dYamlPath(t: TargetSession): string {
  return `${t.auvDir}/code_ws/src/auv_2d_missions/config/station_keeping/station_keeping_2d.yaml`;
}

function stationKeeping3dYamlPath(t: TargetSession): string {
  return `${t.auvDir}/code_ws/src/auv_3d_missions/config/station_keeping/station_keeping_3d.yaml`;
}

const StationKeeping2dBody = z.object({
  x: z.number().finite(),
  y: z.number().finite(),
  /** Yaw in degrees (NED). Default 0 = North. */
  yaw: z.number().finite().default(0),
  approach_speed: z.number().finite().min(0.02).max(0.6).optional(),
});

const StationKeeping2dParamsBody = z.object({
  target_x: z.number().optional(),
  target_y: z.number().optional(),
  target_yaw_deg: z.number().optional(),
  approach_speed: z.number().optional(),
  pos_tolerance: z.number(),
  yaw_tolerance_deg: z.number(),
});

const StationKeeping3dBody = z.object({
  x: z.number().finite(),
  y: z.number().finite(),
  z: z.number().finite(),
  /** Orientation in degrees (NED): roll, pitch, yaw. Defaults 0,0,0. */
  roll: z.number().finite().default(0),
  pitch: z.number().finite().default(0),
  yaw: z.number().finite().default(0),
  approach_speed: z.number().finite().min(0.02).max(0.6).optional(),
});

const StationKeeping3dParamsBody = z.object({
  target_x: z.number().optional(),
  target_y: z.number().optional(),
  target_z: z.number().optional(),
  target_roll_deg: z.number().optional(),
  target_pitch_deg: z.number().optional(),
  target_yaw_deg: z.number().optional(),
  approach_speed: z.number().optional(),
  depth_gate: z.number(),
  depth_lost_gate: z.number(),
  pos_tolerance: z.number(),
  yaw_tolerance_deg: z.number(),
});

function buildPointTrackingYamlReadScript(
  yamlPath: string,
  scalarKeys: string[],
  waypointKeys: string[]
): string {
  return [
    "python3 - <<'PY'",
    "import json, re",
    `path = ${shSingleQuote(yamlPath)}`,
    `scalar_keys = set(${JSON.stringify(scalarKeys)})`,
    `waypoint_keys = set(${JSON.stringify(waypointKeys)})`,
    "num_re = re.compile(r'^\\s*([a-z_]+):\\s*([-+]?\\d*\\.?\\d+(?:[eE][-+]?\\d+)?)\\s*(?:#.*)?$')",
    "arr_re = re.compile(r'^\\s*([a-z_]+):\\s*\\[(.*)\\]\\s*$')",
    "vals = {}",
    "with open(path, 'r', encoding='utf-8') as f:",
    "    for line in f:",
    "        s = line.rstrip('\\n')",
    "        m = num_re.match(s)",
    "        if m and m.group(1) in scalar_keys:",
    "            vals[m.group(1)] = float(m.group(2))",
    "            continue",
    "        a = arr_re.match(s)",
    "        if a and a.group(1) in waypoint_keys:",
    "            raw = a.group(2).strip()",
    "            vals[a.group(1)] = [] if raw == '' else [float(x.strip()) for x in raw.split(',') if x.strip()]",
    "print(json.dumps(vals))",
    "PY",
  ].join("\n");
}

app.get(
  "/api/missions/point-tracking/params",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (sendIfAgent(res, await vehicleAgentMissionParamsGet(t, "2d_ilos"))) return;
    const yamlPath = pointTrackingIlosYamlPath(t);
    const script = buildPointTrackingYamlReadScript(
      yamlPath,
      [...ILOS_PARAM_KEYS, "u_cruise"],
      ["waypoints_x", "waypoints_y"]
    );
    const r = await execForTarget(t, bashLcInDir(t.auvDir, script));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    const parsed = JSON.parse(String(r.stdout ?? "{}"));
    res.json(parsed);
  })
);

app.post(
  "/api/missions/point-tracking/params",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const yamlPath = pointTrackingIlosYamlPath(t);
    const body = PointTrackingParamsBody.parse(req.body ?? {});
    if (sendIfAgent(res, await vehicleAgentMissionParamsSet(t, "2d_ilos", body))) return;
    const payload = JSON.stringify(body);
    const script = [
      "python3 - <<'PY'",
      "import json, re",
      `path = ${shSingleQuote(yamlPath)}`,
      `updates = json.loads(${shSingleQuote(payload)})`,
      "num_re = re.compile(r'^\\s*([a-z_]+):\\s*([-+]?\\d*\\.?\\d+(?:[eE][-+]?\\d+)?)\\s*$')",
      "with open(path, 'r', encoding='utf-8') as f:",
      "    lines = f.readlines()",
      "out = []",
      "seen = set()",
      "for line in lines:",
      "    m = num_re.match(line.rstrip('\\n'))",
      "    if m and m.group(1) in updates:",
      "        k = m.group(1)",
      "        indent = line[: len(line) - len(line.lstrip())]",
      "        out.append(f\"{indent}{k}: {updates[k]:.6f}\\n\")",
      "        seen.add(k)",
      "    else:",
      "        out.append(line)",
      "missing = [k for k in updates.keys() if k not in seen]",
      "if missing:",
      "    raise RuntimeError('Missing keys in YAML: ' + ','.join(missing))",
      "with open(path, 'w', encoding='utf-8') as f:",
      "    f.writelines(out)",
      "print(json.dumps({'ok': True}))",
      "PY",
    ].join("\n");
    const r = await execForTarget(t, bashLcInDir(t.auvDir, script));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    res.json({ code: 0, saved: true });
  })
);

app.get(
  "/api/missions/point-tracking/status",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const running = await missionProcessRunning(t, "2d_ilos");
    res.json({ running });
  })
);

app.post(
  "/api/missions/point-tracking/start",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (await missionProcessRunning(t, "2d_ilos")) {
      rememberMissionRunIfNew(t, "2d_ilos", req.body);
      res.json({ code: 0, stdout: "point_tracking_2d_ilos: already running (skipped start)\n", skipped: true });
      return;
    }
    const c = t.containerName ?? "auv";
    const body = PointTrackingBody.parse(req.body ?? {});
    if (sendIfAgent(res, await vehicleAgentMissionStart(t, "2d_ilos", body), () => rememberMissionRun(t, "2d_ilos", req.body))) return;
    const xs = body.points.map((p) => Number(p.x).toFixed(3)).join(", ");
    const ys = body.points.map((p) => Number(p.y).toFixed(3)).join(", ");
    const paramsFile = pointTrackingIlosYamlPath(t);
    const runCmd = dockerRos2Detached(
      `ros2 run auv_2d_missions point_tracking_mission_2d_ilos --ros-args --params-file ${shSingleQuote(paramsFile)} -p waypoints_x:="[${xs}]" -p waypoints_y:="[${ys}]"` +
        (body.u_cruise != null ? ` -p u_cruise:=${body.u_cruise.toFixed(6)}` : ""),
      c
    );
    const r = await execForTarget(t, bashLcInDir(t.auvDir, runCmd));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    rememberMissionRun(t, "2d_ilos", req.body);
    res.json({ code: 0 });
  })
);

app.post(
  "/api/missions/point-tracking/stop",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (sendIfAgent(res, await vehicleAgentMissionStop(t, "2d_ilos"), () => clearMissionRun(t))) return;
    const c = t.containerName ?? "auv";
    const pattern = missionStopPattern("2d_ilos");
    const inner = `pkill -u mavlab -9 -f ${shSingleQuote(pattern)} >/dev/null 2>&1 || true`;
    const cmd = `docker exec -u mavlab ${c} bash -lc "${inner.replaceAll('"', '\\"')}"`;
    const r = await execForTarget(t, cmd);
    clearMissionRun(t);
    res.json(r);
  })
);

app.get(
  "/api/missions/point-tracking-los/params",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (sendIfAgent(res, await vehicleAgentMissionParamsGet(t, "2d_los"))) return;
    const yamlPath = pointTrackingLosYamlPath(t);
    const script = buildPointTrackingYamlReadScript(
      yamlPath,
      [...LOS_PARAM_KEYS, "u_cruise"],
      ["waypoints_x", "waypoints_y"]
    );
    const r = await execForTarget(t, bashLcInDir(t.auvDir, script));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    const parsed = JSON.parse(String(r.stdout ?? "{}"));
    res.json(parsed);
  })
);

app.post(
  "/api/missions/point-tracking-los/params",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const yamlPath = pointTrackingLosYamlPath(t);
    const body = PointTrackingLosParamsBody.parse(req.body ?? {});
    if (sendIfAgent(res, await vehicleAgentMissionParamsSet(t, "2d_los", body))) return;
    const payload = JSON.stringify(body);
    const script = [
      "python3 - <<'PY'",
      "import json, re",
      `path = ${shSingleQuote(yamlPath)}`,
      `updates = json.loads(${shSingleQuote(payload)})`,
      "num_re = re.compile(r'^\\s*([a-z_]+):\\s*([-+]?\\d*\\.?\\d+(?:[eE][-+]?\\d+)?)\\s*$')",
      "with open(path, 'r', encoding='utf-8') as f:",
      "    lines = f.readlines()",
      "out = []",
      "seen = set()",
      "for line in lines:",
      "    m = num_re.match(line.rstrip('\\n'))",
      "    if m and m.group(1) in updates:",
      "        k = m.group(1)",
      "        indent = line[: len(line) - len(line.lstrip())]",
      "        out.append(f\"{indent}{k}: {updates[k]:.6f}\\n\")",
      "        seen.add(k)",
      "    else:",
      "        out.append(line)",
      "missing = [k for k in updates.keys() if k not in seen]",
      "if missing:",
      "    raise RuntimeError('Missing keys in YAML: ' + ','.join(missing))",
      "with open(path, 'w', encoding='utf-8') as f:",
      "    f.writelines(out)",
      "print(json.dumps({'ok': True}))",
      "PY",
    ].join("\n");
    const r = await execForTarget(t, bashLcInDir(t.auvDir, script));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    res.json({ code: 0, saved: true });
  })
);

app.get(
  "/api/missions/point-tracking-los/status",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const running = await missionProcessRunning(t, "2d_los");
    res.json({ running });
  })
);

app.post(
  "/api/missions/point-tracking-los/start",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (await missionProcessRunning(t, "2d_los")) {
      rememberMissionRunIfNew(t, "2d_los", req.body);
      res.json({ code: 0, stdout: "point_tracking_2d_los: already running (skipped start)\n", skipped: true });
      return;
    }
    const c = t.containerName ?? "auv";
    const body = PointTrackingBody.parse(req.body ?? {});
    if (sendIfAgent(res, await vehicleAgentMissionStart(t, "2d_los", body), () => rememberMissionRun(t, "2d_los", req.body))) return;
    const xs = body.points.map((p) => Number(p.x).toFixed(3)).join(", ");
    const ys = body.points.map((p) => Number(p.y).toFixed(3)).join(", ");
    const paramsFile = pointTrackingLosYamlPath(t);
    const runCmd = dockerRos2Detached(
      `ros2 run auv_2d_missions point_tracking_mission_2d_los --ros-args --params-file ${shSingleQuote(paramsFile)} -p waypoints_x:="[${xs}]" -p waypoints_y:="[${ys}]"` +
        (body.u_cruise != null ? ` -p u_cruise:=${body.u_cruise.toFixed(6)}` : ""),
      c
    );
    const r = await execForTarget(t, bashLcInDir(t.auvDir, runCmd));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    rememberMissionRun(t, "2d_los", req.body);
    res.json({ code: 0 });
  })
);

app.post(
  "/api/missions/point-tracking-los/stop",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (sendIfAgent(res, await vehicleAgentMissionStop(t, "2d_los"), () => clearMissionRun(t))) return;
    const c = t.containerName ?? "auv";
    const pattern = missionStopPattern("2d_los");
    const inner = `pkill -u mavlab -9 -f ${shSingleQuote(pattern)} >/dev/null 2>&1 || true`;
    const cmd = `docker exec -u mavlab ${c} bash -lc "${inner.replaceAll('"', '\\"')}"`;
    const r = await execForTarget(t, cmd);
    clearMissionRun(t);
    res.json(r);
  })
);

app.get(
  "/api/missions3d/point-tracking/params",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (sendIfAgent(res, await vehicleAgentMissionParamsGet(t, "3d_ilos"))) return;
    const yamlPath = pointTracking3dYamlPath(t);
    const script = buildPointTrackingYamlReadScript(
      yamlPath,
      [...ILOS_3D_PARAM_KEYS, "u_cruise", "glide_heave_speed"],
      ["waypoints_x", "waypoints_y", "waypoints_z"]
    );
    const r = await execForTarget(t, bashLcInDir(t.auvDir, script));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    const parsed = JSON.parse(String(r.stdout ?? "{}"));
    res.json(parsed);
  })
);

app.post(
  "/api/missions3d/point-tracking/params",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const yamlPath = pointTracking3dYamlPath(t);
    const body = PointTracking3dParamsBody.parse(req.body ?? {});
    if (sendIfAgent(res, await vehicleAgentMissionParamsSet(t, "3d_ilos", body))) return;
    const payload = JSON.stringify(body);
    const script = [
      "python3 - <<'PY'",
      "import json, re",
      `path = ${shSingleQuote(yamlPath)}`,
      `updates = json.loads(${shSingleQuote(payload)})`,
      "num_re = re.compile(r'^\\s*([a-z_]+):\\s*([-+]?\\d*\\.?\\d+(?:[eE][-+]?\\d+)?)\\s*$')",
      "with open(path, 'r', encoding='utf-8') as f:",
      "    lines = f.readlines()",
      "out = []",
      "seen = set()",
      "for line in lines:",
      "    m = num_re.match(line.rstrip('\\n'))",
      "    if m and m.group(1) in updates:",
      "        k = m.group(1)",
      "        indent = line[: len(line) - len(line.lstrip())]",
      "        out.append(f\"{indent}{k}: {updates[k]:.6f}\\n\")",
      "        seen.add(k)",
      "    else:",
      "        out.append(line)",
      "missing = [k for k in updates.keys() if k not in seen]",
      "if missing:",
      "    raise RuntimeError('Missing keys in YAML: ' + ','.join(missing))",
      "with open(path, 'w', encoding='utf-8') as f:",
      "    f.writelines(out)",
      "print(json.dumps({'ok': True}))",
      "PY",
    ].join("\n");
    const r = await execForTarget(t, bashLcInDir(t.auvDir, script));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    res.json({ code: 0, saved: true });
  })
);

app.get(
  "/api/missions3d/point-tracking/status",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const running = await missionProcessRunning(t, "3d_ilos");
    res.json({ running });
  })
);

app.post(
  "/api/missions3d/point-tracking/start",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (await missionProcessRunning(t, "3d_ilos")) {
      rememberMissionRunIfNew(t, "3d_ilos", req.body);
      res.json({ code: 0, stdout: "point_tracking_3d_ilos: already running (skipped start)\n", skipped: true });
      return;
    }
    const c = t.containerName ?? "auv";
    const body = PointTracking3dBody.parse(req.body ?? {});
    if (sendIfAgent(res, await vehicleAgentMissionStart(t, "3d_ilos", body), () => rememberMissionRun(t, "3d_ilos", req.body))) return;
    const xs = body.points.map((p) => Number(p.x).toFixed(3)).join(", ");
    const ys = body.points.map((p) => Number(p.y).toFixed(3)).join(", ");
    const zs = body.points.map((p) => Number(p.z).toFixed(3)).join(", ");
    const paramsFile = pointTracking3dYamlPath(t);
    const runCmd = dockerRos2Detached(
      `ros2 run auv_3d_missions point_tracking_mission_3d_ilos --ros-args --params-file ${shSingleQuote(paramsFile)} -p waypoints_x:="[${xs}]" -p waypoints_y:="[${ys}]" -p waypoints_z:="[${zs}]"` +
        waypointAttitudeArgs(body.points) +
        (body.u_cruise != null ? ` -p u_cruise:=${body.u_cruise.toFixed(6)}` : "") +
        (body.glide_heave_speed != null ? ` -p glide_heave_speed:=${body.glide_heave_speed.toFixed(6)}` : ""),
      c
    );
    const r = await execForTarget(t, bashLcInDir(t.auvDir, runCmd));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    rememberMissionRun(t, "3d_ilos", req.body);
    res.json({ code: 0 });
  })
);

app.post(
  "/api/missions3d/point-tracking/stop",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (sendIfAgent(res, await vehicleAgentMissionStop(t, "3d_ilos"), () => clearMissionRun(t))) return;
    const c = t.containerName ?? "auv";
    const pattern = missionStopPattern("3d_ilos");
    const inner = `pkill -u mavlab -9 -f ${shSingleQuote(pattern)} >/dev/null 2>&1 || true`;
    const cmd = `docker exec -u mavlab ${c} bash -lc "${inner.replaceAll('"', '\\"')}"`;
    const r = await execForTarget(t, cmd);
    clearMissionRun(t);
    res.json(r);
  })
);

app.get(
  "/api/missions3d/point-tracking-los/params",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (sendIfAgent(res, await vehicleAgentMissionParamsGet(t, "3d_los"))) return;
    const yamlPath = pointTracking3dLosYamlPath(t);
    const script = buildPointTrackingYamlReadScript(
      yamlPath,
      [...LOS_3D_PARAM_KEYS, "u_cruise", "glide_heave_speed"],
      ["waypoints_x", "waypoints_y", "waypoints_z"]
    );
    const r = await execForTarget(t, bashLcInDir(t.auvDir, script));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    const parsed = JSON.parse(String(r.stdout ?? "{}"));
    res.json(parsed);
  })
);

app.post(
  "/api/missions3d/point-tracking-los/params",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const yamlPath = pointTracking3dLosYamlPath(t);
    const body = PointTracking3dLosParamsBody.parse(req.body ?? {});
    if (sendIfAgent(res, await vehicleAgentMissionParamsSet(t, "3d_los", body))) return;
    const payload = JSON.stringify(body);
    const script = [
      "python3 - <<'PY'",
      "import json, re",
      `path = ${shSingleQuote(yamlPath)}`,
      `updates = json.loads(${shSingleQuote(payload)})`,
      "num_re = re.compile(r'^\\s*([a-z_]+):\\s*([-+]?\\d*\\.?\\d+(?:[eE][-+]?\\d+)?)\\s*$')",
      "with open(path, 'r', encoding='utf-8') as f:",
      "    lines = f.readlines()",
      "out = []",
      "seen = set()",
      "for line in lines:",
      "    m = num_re.match(line.rstrip('\\n'))",
      "    if m and m.group(1) in updates:",
      "        k = m.group(1)",
      "        indent = line[: len(line) - len(line.lstrip())]",
      "        out.append(f\"{indent}{k}: {updates[k]:.6f}\\n\")",
      "        seen.add(k)",
      "    else:",
      "        out.append(line)",
      "missing = [k for k in updates.keys() if k not in seen]",
      "if missing:",
      "    raise RuntimeError('Missing keys in YAML: ' + ','.join(missing))",
      "with open(path, 'w', encoding='utf-8') as f:",
      "    f.writelines(out)",
      "print(json.dumps({'ok': True}))",
      "PY",
    ].join("\n");
    const r = await execForTarget(t, bashLcInDir(t.auvDir, script));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    res.json({ code: 0, saved: true });
  })
);

app.get(
  "/api/missions3d/point-tracking-los/status",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const running = await missionProcessRunning(t, "3d_los");
    res.json({ running });
  })
);

app.post(
  "/api/missions3d/point-tracking-los/start",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (await missionProcessRunning(t, "3d_los")) {
      rememberMissionRunIfNew(t, "3d_los", req.body);
      res.json({ code: 0, stdout: "point_tracking_3d_los: already running (skipped start)\n", skipped: true });
      return;
    }
    const c = t.containerName ?? "auv";
    const body = PointTracking3dBody.parse(req.body ?? {});
    if (sendIfAgent(res, await vehicleAgentMissionStart(t, "3d_los", body), () => rememberMissionRun(t, "3d_los", req.body))) return;
    const xs = body.points.map((p) => Number(p.x).toFixed(3)).join(", ");
    const ys = body.points.map((p) => Number(p.y).toFixed(3)).join(", ");
    const zs = body.points.map((p) => Number(p.z).toFixed(3)).join(", ");
    const paramsFile = pointTracking3dLosYamlPath(t);
    const runCmd = dockerRos2Detached(
      `ros2 run auv_3d_missions point_tracking_mission_3d_los --ros-args --params-file ${shSingleQuote(paramsFile)} -p waypoints_x:="[${xs}]" -p waypoints_y:="[${ys}]" -p waypoints_z:="[${zs}]"` +
        waypointAttitudeArgs(body.points) +
        (body.u_cruise != null ? ` -p u_cruise:=${body.u_cruise.toFixed(6)}` : "") +
        (body.glide_heave_speed != null ? ` -p glide_heave_speed:=${body.glide_heave_speed.toFixed(6)}` : ""),
      c
    );
    const r = await execForTarget(t, bashLcInDir(t.auvDir, runCmd));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    rememberMissionRun(t, "3d_los", req.body);
    res.json({ code: 0 });
  })
);

app.post(
  "/api/missions3d/point-tracking-los/stop",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (sendIfAgent(res, await vehicleAgentMissionStop(t, "3d_los"), () => clearMissionRun(t))) return;
    const c = t.containerName ?? "auv";
    const pattern = missionStopPattern("3d_los");
    const inner = `pkill -u mavlab -9 -f ${shSingleQuote(pattern)} >/dev/null 2>&1 || true`;
    const cmd = `docker exec -u mavlab ${c} bash -lc "${inner.replaceAll('"', '\\"')}"`;
    const r = await execForTarget(t, cmd);
    clearMissionRun(t);
    res.json(r);
  })
);

app.get(
  "/api/missions3d/depth-control/params",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (sendIfAgent(res, await vehicleAgentMissionParamsGet(t, "3d_depth"))) return;
    const yamlPath = depthControl3dYamlPath(t);
    const script = buildPointTrackingYamlReadScript(
      yamlPath,
      ["target_depth", "dive_speed", "depth_tolerance"],
      []
    );
    const r = await execForTarget(t, bashLcInDir(t.auvDir, script));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    const parsed = JSON.parse(String(r.stdout ?? "{}"));
    res.json(parsed);
  })
);

app.post(
  "/api/missions3d/depth-control/params",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const yamlPath = depthControl3dYamlPath(t);
    const body = DepthControl3dParamsBody.parse(req.body ?? {});
    if (sendIfAgent(res, await vehicleAgentMissionParamsSet(t, "3d_depth", body))) return;
    const payload = JSON.stringify(body);
    const script = [
      "python3 - <<'PY'",
      "import json, re",
      `path = ${shSingleQuote(yamlPath)}`,
      `updates = json.loads(${shSingleQuote(payload)})`,
      "num_re = re.compile(r'^\\s*([a-z_]+):\\s*([-+]?\\d*\\.?\\d+(?:[eE][-+]?\\d+)?)\\s*$')",
      "with open(path, 'r', encoding='utf-8') as f:",
      "    lines = f.readlines()",
      "out = []",
      "seen = set()",
      "for line in lines:",
      "    m = num_re.match(line.rstrip('\\n'))",
      "    if m and m.group(1) in updates:",
      "        k = m.group(1)",
      "        indent = line[: len(line) - len(line.lstrip())]",
      "        out.append(f\"{indent}{k}: {updates[k]:.6f}\\n\")",
      "        seen.add(k)",
      "    else:",
      "        out.append(line)",
      "missing = [k for k in updates.keys() if k not in seen]",
      "if missing:",
      "    raise RuntimeError('Missing keys in YAML: ' + ','.join(missing))",
      "with open(path, 'w', encoding='utf-8') as f:",
      "    f.writelines(out)",
      "print(json.dumps({'ok': True}))",
      "PY",
    ].join("\n");
    const r = await execForTarget(t, bashLcInDir(t.auvDir, script));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    res.json({ code: 0, saved: true });
  })
);

app.get(
  "/api/missions3d/depth-control/status",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const running = await missionProcessRunning(t, "3d_depth");
    res.json({ running });
  })
);

app.post(
  "/api/missions3d/depth-control/start",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (await missionProcessRunning(t, "3d_depth")) {
      rememberMissionRunIfNew(t, "3d_depth", req.body);
      res.json({ code: 0, stdout: "depth_control_3d: already running (skipped start)\n", skipped: true });
      return;
    }
    const c = t.containerName ?? "auv";
    const body = DepthControl3dBody.parse(req.body ?? {});
    if (sendIfAgent(res, await vehicleAgentMissionStart(t, "3d_depth", body), () => rememberMissionRun(t, "3d_depth", req.body))) return;
    const paramsFile = depthControl3dYamlPath(t);
    const runCmd = dockerRos2Detached(
      `ros2 run auv_3d_missions depth_control_mission_3d --ros-args --params-file ${shSingleQuote(paramsFile)} -p target_depth:=${body.depth.toFixed(6)}` +
        (body.dive_speed != null ? ` -p dive_speed:=${body.dive_speed.toFixed(6)}` : ""),
      c
    );
    const r = await execForTarget(t, bashLcInDir(t.auvDir, runCmd));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    rememberMissionRun(t, "3d_depth", req.body);
    res.json({ code: 0 });
  })
);

app.post(
  "/api/missions3d/depth-control/stop",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (sendIfAgent(res, await vehicleAgentMissionStop(t, "3d_depth"), () => clearMissionRun(t))) return;
    const c = t.containerName ?? "auv";
    const pattern = missionStopPattern("3d_depth");
    const inner = `pkill -u mavlab -9 -f ${shSingleQuote(pattern)} >/dev/null 2>&1 || true`;
    const cmd = `docker exec -u mavlab ${c} bash -lc "${inner.replaceAll('"', '\\"')}"`;
    const r = await execForTarget(t, cmd);
    clearMissionRun(t);
    res.json(r);
  })
);

app.get(
  "/api/missions/station-keeping/params",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (sendIfAgent(res, await vehicleAgentMissionParamsGet(t, "2d_station"))) return;
    const yamlPath = stationKeeping2dYamlPath(t);
    const script = buildPointTrackingYamlReadScript(
      yamlPath,
      [
        "target_x",
        "target_y",
        "target_yaw_deg",
        "approach_speed",
        "pos_tolerance",
        "yaw_tolerance_deg",
      ],
      []
    );
    const r = await execForTarget(t, bashLcInDir(t.auvDir, script));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    const parsed = JSON.parse(String(r.stdout ?? "{}"));
    res.json(parsed);
  })
);

app.post(
  "/api/missions/station-keeping/params",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const yamlPath = stationKeeping2dYamlPath(t);
    const body = StationKeeping2dParamsBody.parse(req.body ?? {});
    if (sendIfAgent(res, await vehicleAgentMissionParamsSet(t, "2d_station", body))) return;
    const payload = JSON.stringify(body);
    const script = [
      "python3 - <<'PY'",
      "import json, re",
      `path = ${shSingleQuote(yamlPath)}`,
      `updates = json.loads(${shSingleQuote(payload)})`,
      "num_re = re.compile(r'^\\s*([a-z_]+):\\s*([-+]?\\d*\\.?\\d+(?:[eE][-+]?\\d+)?)\\s*$')",
      "with open(path, 'r', encoding='utf-8') as f:",
      "    lines = f.readlines()",
      "out = []",
      "seen = set()",
      "for line in lines:",
      "    m = num_re.match(line.rstrip('\\n'))",
      "    if m and m.group(1) in updates:",
      "        k = m.group(1)",
      "        indent = line[: len(line) - len(line.lstrip())]",
      "        out.append(f\"{indent}{k}: {updates[k]:.6f}\\n\")",
      "        seen.add(k)",
      "    else:",
      "        out.append(line)",
      "missing = [k for k in updates.keys() if k not in seen]",
      "if missing:",
      "    raise RuntimeError('Missing keys in YAML: ' + ','.join(missing))",
      "with open(path, 'w', encoding='utf-8') as f:",
      "    f.writelines(out)",
      "print(json.dumps({'ok': True}))",
      "PY",
    ].join("\n");
    const r = await execForTarget(t, bashLcInDir(t.auvDir, script));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    res.json({ code: 0, saved: true });
  })
);

app.get(
  "/api/missions/station-keeping/status",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const running = await missionProcessRunning(t, "2d_station");
    res.json({ running });
  })
);

app.post(
  "/api/missions/station-keeping/start",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (await missionProcessRunning(t, "2d_station")) {
      rememberMissionRunIfNew(t, "2d_station", req.body);
      res.json({ code: 0, stdout: "station_keeping_2d: already running (skipped start)\n", skipped: true });
      return;
    }
    const c = t.containerName ?? "auv";
    const body = StationKeeping2dBody.parse(req.body ?? {});
    if (sendIfAgent(res, await vehicleAgentMissionStart(t, "2d_station", body), () => rememberMissionRun(t, "2d_station", req.body))) return;
    const paramsFile = stationKeeping2dYamlPath(t);
    const runCmd = dockerRos2Detached(
      `ros2 run auv_2d_missions station_keeping_mission_2d --ros-args --params-file ${shSingleQuote(paramsFile)} -p target_x:=${body.x.toFixed(6)} -p target_y:=${body.y.toFixed(6)} -p target_yaw_deg:=${body.yaw.toFixed(6)}` +
        (body.approach_speed != null ? ` -p approach_speed:=${body.approach_speed.toFixed(6)}` : ""),
      c
    );
    const r = await execForTarget(t, bashLcInDir(t.auvDir, runCmd));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    rememberMissionRun(t, "2d_station", req.body);
    res.json({ code: 0 });
  })
);

app.post(
  "/api/missions/station-keeping/stop",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (sendIfAgent(res, await vehicleAgentMissionStop(t, "2d_station"), () => clearMissionRun(t))) return;
    const c = t.containerName ?? "auv";
    const pattern = missionStopPattern("2d_station");
    const inner = `pkill -u mavlab -9 -f ${shSingleQuote(pattern)} >/dev/null 2>&1 || true`;
    const cmd = `docker exec -u mavlab ${c} bash -lc "${inner.replaceAll('"', '\\"')}"`;
    const r = await execForTarget(t, cmd);
    clearMissionRun(t);
    res.json(r);
  })
);

app.get(
  "/api/missions3d/station-keeping/params",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (sendIfAgent(res, await vehicleAgentMissionParamsGet(t, "3d_station"))) return;
    const yamlPath = stationKeeping3dYamlPath(t);
    const script = buildPointTrackingYamlReadScript(
      yamlPath,
      [
        "target_x",
        "target_y",
        "target_z",
        "target_roll_deg",
        "target_pitch_deg",
        "target_yaw_deg",
        "approach_speed",
        "depth_gate",
        "depth_lost_gate",
        "pos_tolerance",
        "yaw_tolerance_deg",
      ],
      []
    );
    const r = await execForTarget(t, bashLcInDir(t.auvDir, script));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    const parsed = JSON.parse(String(r.stdout ?? "{}"));
    res.json(parsed);
  })
);

app.post(
  "/api/missions3d/station-keeping/params",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const yamlPath = stationKeeping3dYamlPath(t);
    const body = StationKeeping3dParamsBody.parse(req.body ?? {});
    if (sendIfAgent(res, await vehicleAgentMissionParamsSet(t, "3d_station", body))) return;
    const payload = JSON.stringify(body);
    const script = [
      "python3 - <<'PY'",
      "import json, re",
      `path = ${shSingleQuote(yamlPath)}`,
      `updates = json.loads(${shSingleQuote(payload)})`,
      "num_re = re.compile(r'^\\s*([a-z_]+):\\s*([-+]?\\d*\\.?\\d+(?:[eE][-+]?\\d+)?)\\s*$')",
      "with open(path, 'r', encoding='utf-8') as f:",
      "    lines = f.readlines()",
      "out = []",
      "seen = set()",
      "for line in lines:",
      "    m = num_re.match(line.rstrip('\\n'))",
      "    if m and m.group(1) in updates:",
      "        k = m.group(1)",
      "        indent = line[: len(line) - len(line.lstrip())]",
      "        out.append(f\"{indent}{k}: {updates[k]:.6f}\\n\")",
      "        seen.add(k)",
      "    else:",
      "        out.append(line)",
      "missing = [k for k in updates.keys() if k not in seen]",
      "if missing:",
      "    raise RuntimeError('Missing keys in YAML: ' + ','.join(missing))",
      "with open(path, 'w', encoding='utf-8') as f:",
      "    f.writelines(out)",
      "print(json.dumps({'ok': True}))",
      "PY",
    ].join("\n");
    const r = await execForTarget(t, bashLcInDir(t.auvDir, script));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    res.json({ code: 0, saved: true });
  })
);

app.get(
  "/api/missions3d/station-keeping/status",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const running = await missionProcessRunning(t, "3d_station");
    res.json({ running });
  })
);

app.post(
  "/api/missions3d/station-keeping/start",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (await missionProcessRunning(t, "3d_station")) {
      rememberMissionRunIfNew(t, "3d_station", req.body);
      res.json({ code: 0, stdout: "station_keeping_3d: already running (skipped start)\n", skipped: true });
      return;
    }
    const c = t.containerName ?? "auv";
    const body = StationKeeping3dBody.parse(req.body ?? {});
    if (sendIfAgent(res, await vehicleAgentMissionStart(t, "3d_station", body), () => rememberMissionRun(t, "3d_station", req.body))) return;
    const paramsFile = stationKeeping3dYamlPath(t);
    const runCmd = dockerRos2Detached(
      `ros2 run auv_3d_missions station_keeping_mission_3d --ros-args --params-file ${shSingleQuote(paramsFile)} ` +
        `-p target_x:=${body.x.toFixed(6)} -p target_y:=${body.y.toFixed(6)} -p target_z:=${body.z.toFixed(6)} ` +
        `-p target_roll_deg:=${body.roll.toFixed(6)} -p target_pitch_deg:=${body.pitch.toFixed(6)} -p target_yaw_deg:=${body.yaw.toFixed(6)}` +
        (body.approach_speed != null ? ` -p approach_speed:=${body.approach_speed.toFixed(6)}` : ""),
      c
    );
    const r = await execForTarget(t, bashLcInDir(t.auvDir, runCmd));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    rememberMissionRun(t, "3d_station", req.body);
    res.json({ code: 0 });
  })
);

app.post(
  "/api/missions3d/station-keeping/stop",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (sendIfAgent(res, await vehicleAgentMissionStop(t, "3d_station"), () => clearMissionRun(t))) return;
    const c = t.containerName ?? "auv";
    const pattern = missionStopPattern("3d_station");
    const inner = `pkill -u mavlab -9 -f ${shSingleQuote(pattern)} >/dev/null 2>&1 || true`;
    const cmd = `docker exec -u mavlab ${c} bash -lc "${inner.replaceAll('"', '\\"')}"`;
    const r = await execForTarget(t, cmd);
    clearMissionRun(t);
    res.json(r);
  })
);

function dwell3dYamlPath(t: TargetSession): string {
  return `${t.auvDir}/code_ws/src/auv_3d_missions/config/dwell/dwell_3d.yaml`;
}

const Dwell3dBody = z.object({
  x: z.number().finite(),
  y: z.number().finite(),
  z: z.number().finite(),
  pitch: z.number().finite().default(0),
  yaw: z.number().finite().default(0),
  approach_speed: z.number().finite().min(0.02).max(0.6).optional(),
  initial_hold_s: z.number().finite().nonnegative(),
  cycles: z.number().int().positive(),
  cycle_hold_s: z.number().finite().nonnegative().default(10),
  roll_hold_s: z.number().finite().positive().default(4),
});

app.get(
  "/api/missions3d/dwell/status",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const running = await missionProcessRunning(t, "3d_dwell");
    res.json({ running });
  })
);

app.post(
  "/api/missions3d/dwell/start",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (await missionProcessRunning(t, "3d_dwell")) {
      rememberMissionRunIfNew(t, "3d_dwell", req.body);
      res.json({ code: 0, stdout: "dwell_3d: already running (skipped start)\n", skipped: true });
      return;
    }
    const c = t.containerName ?? "auv";
    const body = Dwell3dBody.parse(req.body ?? {});
    if (sendIfAgent(res, await vehicleAgentMissionStart(t, "3d_dwell", body), () => rememberMissionRun(t, "3d_dwell", req.body))) return;
    const paramsFile = dwell3dYamlPath(t);
    const runCmd = dockerRos2Detached(
      `ros2 run auv_3d_missions dwell_mission_3d --ros-args --params-file ${shSingleQuote(paramsFile)} ` +
        `-p target_x:=${body.x.toFixed(6)} -p target_y:=${body.y.toFixed(6)} -p target_z:=${body.z.toFixed(6)} ` +
        `-p target_pitch_deg:=${body.pitch.toFixed(6)} -p target_yaw_deg:=${body.yaw.toFixed(6)} ` +
        `-p initial_hold_s:=${body.initial_hold_s.toFixed(6)} -p cycles:=${body.cycles} ` +
        `-p cycle_hold_s:=${body.cycle_hold_s.toFixed(6)} -p roll_hold_s:=${body.roll_hold_s.toFixed(6)}` +
        (body.approach_speed != null ? ` -p approach_speed:=${body.approach_speed.toFixed(6)}` : ""),
      c
    );
    const r = await execForTarget(t, bashLcInDir(t.auvDir, runCmd));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    rememberMissionRun(t, "3d_dwell", req.body);
    res.json({ code: 0 });
  })
);

app.post(
  "/api/missions3d/dwell/stop",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (sendIfAgent(res, await vehicleAgentMissionStop(t, "3d_dwell"), () => clearMissionRun(t))) return;
    const c = t.containerName ?? "auv";
    const pattern = missionStopPattern("3d_dwell");
    const inner = `pkill -u mavlab -9 -f ${shSingleQuote(pattern)} >/dev/null 2>&1 || true`;
    const cmd = `docker exec -u mavlab ${c} bash -lc "${inner.replaceAll('"', '\\"')}"`;
    const r = await execForTarget(t, cmd);
    clearMissionRun(t);
    res.json(r);
  })
);

function circle3dYamlPath(t: TargetSession): string {
  return `${t.auvDir}/code_ws/src/auv_3d_missions/config/circle/circle_3d.yaml`;
}

const Circle3dBody = z.object({
  center_x: z.number().finite(),
  center_y: z.number().finite(),
  radius: z.number().finite().min(0.3),
  depth: z.number().finite().min(0),
  direction: z.union([z.enum(["cw", "ccw"]), z.number().finite()]).default("cw"),
  laps: z.number().finite().min(0).default(1),
  u_cruise: z.number().finite().min(0.02).max(0.6).optional(),
  label: z.string().optional(),
});

app.get(
  "/api/missions3d/circle/status",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const running = await missionProcessRunning(t, "3d_circle");
    res.json({ running });
  })
);

app.get(
  "/api/missions3d/circle/params",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const via = await vehicleAgentMissionParamsGet(t, "3d_circle");
    if (sendIfAgent(res, via)) return;
    res.status(503).json({ code: 1, stderr: "vehicle agent unavailable" });
  })
);

app.post(
  "/api/missions3d/circle/start",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (await missionProcessRunning(t, "3d_circle")) {
      rememberMissionRunIfNew(t, "3d_circle", req.body);
      res.json({ code: 0, stdout: "circle_3d: already running (skipped start)\n", skipped: true });
      return;
    }
    const c = t.containerName ?? "auv";
    const body = Circle3dBody.parse(req.body ?? {});
    if (
      sendIfAgent(res, await vehicleAgentMissionStart(t, "3d_circle", body), () =>
        rememberMissionRun(t, "3d_circle", req.body)
      )
    )
      return;
    const paramsFile = circle3dYamlPath(t);
    const srcDir = `${t.auvDir}/code_ws/src/auv_3d_missions`;
    const dir = circleDirection(body.direction);
    const runCmd = dockerRos2Detached(
      `PYTHONPATH=${shSingleQuote(srcDir)}:$PYTHONPATH python3 -m auv_3d_missions.circle.circle ` +
        `--ros-args --params-file ${shSingleQuote(paramsFile)} ` +
        `-p center_x:=${body.center_x.toFixed(6)} -p center_y:=${body.center_y.toFixed(6)} ` +
        `-p radius:=${body.radius.toFixed(6)} -p depth:=${body.depth.toFixed(6)} ` +
        `-p direction:=${dir.toFixed(1)} -p laps:=${body.laps.toFixed(6)}` +
        (body.u_cruise != null ? ` -p u_cruise:=${body.u_cruise.toFixed(6)}` : ""),
      c
    );
    const r = await execForTarget(t, bashLcInDir(t.auvDir, runCmd));
    if (r.code !== 0) {
      res.status(500).json({ code: r.code, stderr: r.stderr || r.stdout });
      return;
    }
    rememberMissionRun(t, "3d_circle", req.body);
    res.json({ code: 0 });
  })
);

app.post(
  "/api/missions3d/circle/stop",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    if (sendIfAgent(res, await vehicleAgentMissionStop(t, "3d_circle"), () => clearMissionRun(t))) return;
    const c = t.containerName ?? "auv";
    const pattern = missionStopPattern("3d_circle");
    const inner = `pkill -u mavlab -9 -f ${shSingleQuote(pattern)} >/dev/null 2>&1 || true`;
    const cmd = `docker exec -u mavlab ${c} bash -lc "${inner.replaceAll('"', '\\"')}"`;
    const r = await execForTarget(t, cmd);
    clearMissionRun(t);
    res.json(r);
  })
);

type ActiveMissionKind =
  | "2d_ilos"
  | "2d_los"
  | "2d_station"
  | "3d_ilos"
  | "3d_los"
  | "3d_depth"
  | "3d_station"
  | "3d_dwell"
  | "3d_circle";

const ACTIVE_MISSION_CATALOG: Array<{ kind: ActiveMissionKind; name: string }> = [
  { kind: "2d_ilos", name: "2D - Point Tracking (ILOS)" },
  { kind: "2d_los", name: "2D - Point Tracking (LOS)" },
  { kind: "2d_station", name: "2D - Station Keeping" },
  { kind: "3d_ilos", name: "3D - Point Tracking (ILOS)" },
  { kind: "3d_los", name: "3D - Point Tracking (LOS)" },
  { kind: "3d_station", name: "3D - Station Keeping" },
  { kind: "3d_depth", name: "3D - Depth Control" },
  { kind: "3d_dwell", name: "3D - Dwell" },
  { kind: "3d_circle", name: "3D - Circle" },
];

function missionPointsFromParams(
  kind: ActiveMissionKind,
  j: Record<string, unknown>
): Array<{ n: number; e: number; d: number }> {
  const num = (v: unknown) => (typeof v === "number" && Number.isFinite(v) ? v : null);
  const arr = (v: unknown) => (Array.isArray(v) ? v.map(num) : null);

  if (kind === "2d_ilos" || kind === "2d_los" || kind === "3d_ilos" || kind === "3d_los") {
    const xs = arr(j.waypoints_x);
    const ys = arr(j.waypoints_y);
    const zs = arr(j.waypoints_z);
    if (!xs || !ys) return [];
    const n = Math.min(xs.length, ys.length, zs ? zs.length : xs.length);
    const out: Array<{ n: number; e: number; d: number }> = [];
    for (let i = 0; i < n; i++) {
      const x = xs[i];
      const y = ys[i];
      if (x == null || y == null) continue;
      out.push({ n: x, e: y, d: zs?.[i] ?? 0 });
    }
    return out;
  }
  if (kind === "2d_station") {
    const x = num(j.target_x);
    const y = num(j.target_y);
    if (x == null || y == null) return [];
    return [{ n: x, e: y, d: 0 }];
  }
  if (kind === "3d_station" || kind === "3d_dwell") {
    const x = num(j.target_x);
    const y = num(j.target_y);
    const z = num(j.target_z);
    if (x == null || y == null) return [];
    return [{ n: x, e: y, d: z ?? 0 }];
  }
  if (kind === "3d_depth") {
    const z = num(j.target_depth) ?? num(j.depth);
    if (z == null) return [];
    return [{ n: 0, e: 0, d: z }];
  }
  return [];
}

/** Which mission (if any) is running + waypoints/setpoint for the path visualizer. */
app.get(
  "/api/missions/active",
  asyncHandler(async (req, res) => {
    const t = getTarget(req);
    const raceBool = (p: Promise<boolean>, ms: number) =>
      Promise.race([
        p.catch(() => false),
        new Promise<boolean>((resolve) => setTimeout(() => resolve(false), ms)),
      ]);

    const checks = await Promise.all(
      ACTIVE_MISSION_CATALOG.map(async (m) => ({
        ...m,
        // Cap each probe — unconnected default target must not stall the MISSIONS tab.
        running: await raceBool(missionProcessRunning(t, m.kind), 1200),
      }))
    );
    const active = checks.find((c) => c.running);
    if (!active) {
      clearMissionRun(t);
      res.json({ running: false, kind: null, name: null, label: null, points: [] });
      return;
    }

    // Points the operator entered at start; the YAML only holds defaults (the start request
    // passes the real values as ROS parameter overrides), so it is just a fallback.
    let points: Array<{ n: number; e: number; d: number }> = missionRunPointsFor(t, active.kind);
    let circle: MissionCircle | null = missionRunCircleFor(t, active.kind);
    if (active.kind === "3d_circle" && !circle) {
      try {
        const via = await Promise.race([
          vehicleAgentMissionParamsGet(t, active.kind),
          new Promise<null>((resolve) => setTimeout(() => resolve(null), 1500)),
        ]);
        if (via && via.handled && via.json && typeof via.json === "object" && !Array.isArray(via.json)) {
          circle = missionCircleFrom(active.kind, via.json);
        }
      } catch {
        // YAML defaults are only a fallback for a circle started elsewhere
      }
    }
    if (active.kind !== "3d_circle" && points.length === 0) {
      try {
        const via = await Promise.race([
          vehicleAgentMissionParamsGet(t, active.kind),
          new Promise<null>((resolve) => setTimeout(() => resolve(null), 1500)),
        ]);
        if (via && via.handled && via.json && typeof via.json === "object" && !Array.isArray(via.json)) {
          points = missionPointsFromParams(active.kind, via.json as Record<string, unknown>);
        }
      } catch {
        // params optional — status/name still useful
      }
    }

    const label = missionRunLabelFor(t, active.kind);
    res.json({
      running: true,
      kind: active.kind,
      name: active.name,
      label,
      points,
      circle,
    });
  })
);

// Serve built Vite app (desktop AppImage / single-port production)
if (packagedStaticRoot) {
  const abs = path.resolve(packagedStaticRoot);
  if (fs.existsSync(abs)) {
    const indexFile = path.join(abs, "index.html");
    const assetsDir = path.join(abs, "assets");
    // eslint-disable-next-line no-console
    console.log(
      `[static] MAV_GUI_STATIC=${abs} index=${fs.existsSync(indexFile)} assetsDir=${fs.existsSync(assetsDir)}`
    );
    app.use(express.static(abs));
    app.get("*", (req, res, next) => {
      if (req.path.startsWith("/api")) {
        next();
        return;
      }
      // If a real asset is missing, do NOT send index.html (browser would execute HTML as JS → white screen).
      if (req.path.startsWith("/assets/")) {
        next();
        return;
      }
      const ext = path.extname(req.path);
      if (ext && ext !== ".html") {
        next();
        return;
      }
      if (fs.existsSync(indexFile)) {
        res.sendFile(indexFile);
      } else {
        next();
      }
    });
  } else {
    // eslint-disable-next-line no-console
    console.warn(`[static] MAV_GUI_STATIC path missing: ${abs}`);
  }
}

app.use(
  // eslint-disable-next-line @typescript-eslint/no-unused-vars
  (err: unknown, _req: express.Request, res: express.Response, _next: express.NextFunction) => {
    const message = err instanceof Error ? err.message : String(err);
    res.status(500).json({ code: 255, stdout: "", stderr: message });
  }
);

const server = http.createServer(app);

// All WebSocket servers use noServer mode and a single upgrade dispatcher
// (ws library requires this when sharing one HTTP server across multiple paths).
const wss = new WebSocketServer({ noServer: true, perMessageDeflate: false });
wss.on("connection", (ws, req) => {
  // eslint-disable-next-line no-console
  console.log(`[ws/echo] connected from ${req.socket.remoteAddress ?? "?"}`);
  const pingId = setInterval(() => {
    try {
      ws.ping();
    } catch {}
  }, 15000);
  ws.on("error", (e) => {
    // eslint-disable-next-line no-console
    console.log(`[ws/echo] ws error: ${String(e)}`);
  });
  ws.on("close", (code, reason) => {
    clearInterval(pingId);
    // eslint-disable-next-line no-console
    console.log(`[ws/echo] ws closed code=${code} reason=${reason.toString()}`);
  });
  const t = getTarget(req as any);
  const url = new URL(req.url ?? "", `http://127.0.0.1:${cfg.BACKEND_PORT}`);
  const topic = (url.searchParams.get("topic") ?? "").trim();

  if (!topic) {
    ws.send(JSON.stringify({ type: "error", message: "Missing topic" }));
    ws.close();
    return;
  }

  const topicQ = shSingleQuote(topic);
  const remoteCmd = bashLcInDir(
    t.auvDir,
    dockerRos2(`ros2 topic echo ${topicQ}`, t.containerName)
  );

  ws.send(JSON.stringify({ type: "status", message: `echo started: ${topic}` }));

  const handle = execStream(
    t.ssh,
    remoteCmd,
    (chunk) => {
      if (ws.readyState === ws.OPEN) ws.send(JSON.stringify({ type: "out", chunk }));
    },
    (chunk) => {
      // eslint-disable-next-line no-console
      console.log(`[ws/echo] ssh stderr: ${chunk.trim()}`);
      if (ws.readyState === ws.OPEN) ws.send(JSON.stringify({ type: "err", chunk }));
    },
    (code) => {
      // eslint-disable-next-line no-console
      console.log(`[ws/echo] ssh done exit=${code ?? 0}`);
      if (ws.readyState === ws.OPEN)
        ws.send(JSON.stringify({ type: "status", message: `echo stopped (exit=${code ?? 0})` }));
      try {
        ws.close();
      } catch {}
    },
    // Use a PTY for echo to behave like an interactive SSH terminal.
    { pty: true, retries: 3, retryDelayMs: 400 }
  );

  ws.on("close", () => handle.stop());
  ws.on("error", () => handle.stop());
});

const mrosWss = new WebSocketServer({ noServer: true, perMessageDeflate: false });
mrosWss.on("connection", (ws, req) => {
  const t = getTarget(req as any);
  const remoteCmd = bashLcInDir(t.auvDir, "./mros.sh");

  ws.send(JSON.stringify({ type: "status", message: "micro-ros agent starting..." }));

  const handle = execStream(
    t.ssh,
    remoteCmd,
    (chunk) => {
      if (ws.readyState === ws.OPEN) ws.send(JSON.stringify({ type: "out", chunk }));
    },
    (chunk) => {
      if (ws.readyState === ws.OPEN) ws.send(JSON.stringify({ type: "err", chunk }));
    },
    (code) => {
      if (ws.readyState === ws.OPEN)
        ws.send(JSON.stringify({ type: "status", message: `micro-ros agent stopped (exit=${code ?? 0})` }));
      try {
        ws.close();
      } catch {}
    },
    { pty: true, sendSigintOnStop: true, retries: 2, retryDelayMs: 500 }
  );

  ws.on("close", () => handle.stop());
  ws.on("error", () => handle.stop());
});

const termWss = new WebSocketServer({ noServer: true, perMessageDeflate: false });

server.on("upgrade", (request, socket, head) => {
  const { pathname } = new URL(request.url ?? "", `http://127.0.0.1:${cfg.BACKEND_PORT}`);
  if (pathname === "/ws/echo") {
    wss.handleUpgrade(request, socket, head, (ws) => wss.emit("connection", ws, request));
  } else if (pathname === "/ws/mros") {
    mrosWss.handleUpgrade(request, socket, head, (ws) => mrosWss.emit("connection", ws, request));
  } else if (pathname === "/ws/term") {
    termWss.handleUpgrade(request, socket, head, (ws) => termWss.emit("connection", ws, request));
  } else {
    socket.destroy();
  }
});
termWss.on("connection", (ws, req) => {
  // eslint-disable-next-line no-console
  console.log(`[ws/term] new connection from ${req.socket.remoteAddress ?? "?"}`);
  const t = getTarget(req as any);
  const url = new URL(req.url ?? "", `http://127.0.0.1:${cfg.BACKEND_PORT}`);
  const mode = (url.searchParams.get("mode") ?? "jetson").trim();
  const isDocker = mode === "docker";

  const conn = new Client();
  let ch: ClientChannel | null = null;
  let rows = 30;
  let cols = 120;
  let closed = false;

  const sendStatus = (message: string) => {
    try {
      if (ws.readyState === ws.OPEN) ws.send(JSON.stringify({ type: "status", message }));
    } catch {}
  };

  const cleanup = () => {
    if (closed) return;
    closed = true;
    try {
      ch?.close();
    } catch {}
    ch = null;
    try {
      conn.end();
    } catch {}
    try {
      ws.close();
    } catch {}
  };

  ws.on("close", cleanup);
  ws.on("error", cleanup);

  ws.on("message", (data) => {
    try {
      const msg = JSON.parse(String(data)) as any;
      if (msg?.type === "input" && typeof msg.data === "string") {
        ch?.write(msg.data);
      }
      if (
        msg?.type === "resize" &&
        typeof msg.cols === "number" &&
        typeof msg.rows === "number" &&
        Number.isFinite(msg.cols) &&
        Number.isFinite(msg.rows)
      ) {
        cols = Math.max(20, Math.min(400, Math.floor(msg.cols)));
        rows = Math.max(5, Math.min(200, Math.floor(msg.rows)));
        try {
          ch?.setWindow(rows, cols, 0, 0);
        } catch {}
      }
    } catch {
      // ignore malformed messages
    }
  });

  conn.on("ready", () => {
    sendStatus(isDocker ? "docker terminal connecting..." : "jetson terminal connecting...");

    const pty: any = { term: "xterm-256color", cols, rows };
    if (isDocker) {
      const cname = t.containerName ?? "auv";
      const cmd = `docker exec -it -u mavlab ${cname} bash`;
      conn.exec(cmd, { pty }, (err: Error | undefined, stream: ClientChannel) => {
        if (err) {
          sendStatus(`error: ${String(err)}`);
          cleanup();
          return;
        }
        ch = stream;
        sendStatus("connected");
        stream.on("data", (d: Buffer) => {
          try {
            if (ws.readyState === ws.OPEN) ws.send(JSON.stringify({ type: "output", data: d.toString("utf8") }));
          } catch {}
        });
        stream.stderr.on("data", (d: Buffer) => {
          try {
            if (ws.readyState === ws.OPEN) ws.send(JSON.stringify({ type: "output", data: d.toString("utf8") }));
          } catch {}
        });
        stream.on("close", cleanup);
      });
    } else {
      conn.shell(pty, (err: Error | undefined, stream: ClientChannel) => {
        if (err) {
          sendStatus(`error: ${String(err)}`);
          cleanup();
          return;
        }
        ch = stream;
        sendStatus("connected");
        stream.on("data", (d: Buffer) => {
          try {
            if (ws.readyState === ws.OPEN) ws.send(JSON.stringify({ type: "output", data: d.toString("utf8") }));
          } catch {}
        });
        stream.stderr.on("data", (d: Buffer) => {
          try {
            if (ws.readyState === ws.OPEN) ws.send(JSON.stringify({ type: "output", data: d.toString("utf8") }));
          } catch {}
        });
        stream.on("close", cleanup);
      });
    }
  });

  conn.on("error", (e) => {
    sendStatus(`ssh error: ${String(e)}`);
    cleanup();
  });

  conn.on("close", cleanup);
  conn.connect(t.ssh);
});

// Rosbridge is provided by the persistent `auv_rosbridge` compose service (port 9090).

// Xbox teleop is browser Gamepad API → vehicle rosbridge (not /api/gs/setup).

server.listen(preferredListenPort(cfg.BACKEND_PORT), () => {
  const addr = server.address();
  const port = typeof addr === "object" && addr ? addr.port : cfg.BACKEND_PORT;
  try {
    fs.writeFileSync(backendPortFile, `${port}\n`, "utf8");
  } catch {}
  // eslint-disable-next-line no-console
  console.log(`backend listening on http://localhost:${port}`);
});
