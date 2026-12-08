/**
 * Packaged MAV-GUI self-update against AUV GitHub Releases.
 * Dev / unpackaged runs never offer an update.
 */
import { spawn } from "node:child_process";
import fs from "node:fs";
import https from "node:https";
import http from "node:http";
import os from "node:os";
import path from "node:path";
import { pipeline } from "node:stream/promises";
import { createWriteStream } from "node:fs";

export type AppUpdateInfo = {
  packaged: boolean;
  currentVersion: string | null;
  updateAvailable: boolean;
  availableVersion: string | null;
  assetName: string | null;
  assetUrl: string | null;
  releaseUrl: string | null;
  dismissedVersion: string | null;
  error?: string | null;
};

type GhAsset = { name: string; browser_download_url: string; size?: number };
type GhRelease = {
  tag_name: string;
  html_url: string;
  assets: GhAsset[];
  draft?: boolean;
  prerelease?: boolean;
};

function mavGuiDataDir(): string {
  if (process.platform === "win32") {
    const base = process.env.LOCALAPPDATA || path.join(os.homedir(), "AppData", "Local");
    return path.join(base, "mav-gui");
  }
  const home = process.env.HOME || os.homedir() || "/tmp";
  return path.join(home, ".local", "share", "mav-gui");
}

function skipVersionFile(): string {
  return path.join(mavGuiDataDir(), "app_skip_version");
}

function updatesDir(): string {
  return path.join(mavGuiDataDir(), "updates");
}

export function isPackagedApp(): boolean {
  return process.env.MAV_GUI_PACKAGED === "1" || process.env.MAV_GUI_PACKAGED === "true";
}

export function readCurrentAppVersion(): string | null {
  const fromEnv = (process.env.MAV_GUI_APP_VERSION || "").trim().replace(/^v/i, "");
  if (fromEnv) return fromEnv;
  // Dev / unpackaged: fall back to desktop package.json next to MAV-GUI.
  try {
    const candidates = [
      path.join(process.cwd(), "desktop", "package.json"),
      path.join(process.cwd(), "..", "desktop", "package.json"),
      path.join(__dirname, "..", "..", "desktop", "package.json"),
    ];
    for (const p of candidates) {
      if (!fs.existsSync(p)) continue;
      const raw = JSON.parse(fs.readFileSync(p, "utf8")) as { version?: string };
      const v = String(raw.version || "")
        .trim()
        .replace(/^v/i, "");
      if (v) return v;
    }
  } catch {
    // ignore
  }
  return null;
}

function releaseOwner(): string {
  return (process.env.MAV_GUI_UPDATE_OWNER || "MarineAutonomy").trim() || "MarineAutonomy";
}

function releaseRepo(): string {
  return (process.env.MAV_GUI_UPDATE_REPO || "AUV").trim() || "AUV";
}

function isNumericVersionTag(tag: string): boolean {
  return /^\d+(\.\d+)*$/.test(tag);
}

function parseVersionParts(v: string): number[] | null {
  const t = v.trim().replace(/^v/i, "");
  if (!isNumericVersionTag(t)) return null;
  return t.split(".").map((p) => Number(p));
}

/** Negative if a<b, 0 if equal, positive if a>b. */
export function compareAppVersions(a: string, b: string): number {
  const pa = parseVersionParts(a);
  const pb = parseVersionParts(b);
  if (!pa || !pb) return 0;
  const n = Math.max(pa.length, pb.length);
  for (let i = 0; i < n; i++) {
    const x = pa[i] ?? 0;
    const y = pb[i] ?? 0;
    if (x !== y) return x - y;
  }
  return 0;
}

function readTextFile(p: string): string | null {
  try {
    if (!fs.existsSync(p)) return null;
    const t = fs.readFileSync(p, "utf8").trim();
    return t || null;
  } catch {
    return null;
  }
}

function writeTextFile(p: string, value: string): void {
  fs.mkdirSync(path.dirname(p), { recursive: true });
  fs.writeFileSync(p, `${value}\n`, "utf8");
}

function readDismissedVersion(): string | null {
  const t = readTextFile(skipVersionFile());
  return t ? t.replace(/^v/i, "") : null;
}

function preferredAsset(assets: GhAsset[]): GhAsset | null {
  const names = assets.filter((a) => a?.name && a?.browser_download_url);
  if (process.platform === "win32") {
    return names.find((a) => /^mav-gui-.*\.exe$/i.test(a.name)) ?? null;
  }
  // Prefer matching the running package form so install can replace in place.
  if (process.env.APPIMAGE) {
    return (
      names.find((a) => /^mav-gui-.*\.AppImage$/i.test(a.name)) ??
      names.find((a) => /^mav-gui-.*\.deb$/i.test(a.name)) ??
      null
    );
  }
  return (
    names.find((a) => /^mav-gui-.*\.deb$/i.test(a.name)) ??
    names.find((a) => /^mav-gui-.*\.AppImage$/i.test(a.name)) ??
    null
  );
}

function httpsGetJson<T>(url: string): Promise<T> {
  const token = (process.env.GITHUB_TOKEN || process.env.GH_TOKEN || "").trim();
  const headers: Record<string, string> = {
    Accept: "application/vnd.github+json",
    "User-Agent": "mav-gui-update-check",
    "X-GitHub-Api-Version": "2022-11-28",
  };
  if (token) headers.Authorization = `Bearer ${token}`;

  return new Promise((resolve, reject) => {
    const req = https.get(url, { headers, timeout: 12_000 }, (res) => {
      if (res.statusCode && res.statusCode >= 300 && res.statusCode < 400 && res.headers.location) {
        res.resume();
        httpsGetJson<T>(res.headers.location).then(resolve, reject);
        return;
      }
      const chunks: Buffer[] = [];
      res.on("data", (c) => chunks.push(Buffer.isBuffer(c) ? c : Buffer.from(c)));
      res.on("end", () => {
        const body = Buffer.concat(chunks).toString("utf8");
        if (!res.statusCode || res.statusCode < 200 || res.statusCode >= 300) {
          reject(new Error(`GitHub HTTP ${res.statusCode}: ${body.slice(0, 200)}`));
          return;
        }
        try {
          resolve(JSON.parse(body) as T);
        } catch (e) {
          reject(e);
        }
      });
    });
    req.on("timeout", () => {
      req.destroy(new Error("GitHub request timed out"));
    });
    req.on("error", reject);
  });
}

/**
 * Resolve the latest release tag without the GitHub REST API.
 * Unauthenticated API calls are often rate-limited (60/hr); this uses the
 * public /releases/latest redirect which does not share that quota.
 */
function fetchLatestTagViaRedirect(): Promise<string> {
  const url = `https://github.com/${releaseOwner()}/${releaseRepo()}/releases/latest`;
  return new Promise((resolve, reject) => {
    const req = https.get(
      url,
      {
        headers: { "User-Agent": "mav-gui-update-check", Accept: "text/html" },
        timeout: 12_000,
      },
      (res) => {
        // Do not follow HTML pages — we only want the Location of the first hop.
        const loc = res.headers.location || "";
        res.resume();
        const m = loc.match(/\/releases\/tag\/(v?[\d.]+)/i);
        if (res.statusCode && res.statusCode >= 300 && res.statusCode < 400 && m) {
          resolve(m[1].replace(/^v/i, ""));
          return;
        }
        reject(
          new Error(
            `releases/latest redirect failed: HTTP ${res.statusCode || "?"} loc=${loc.slice(0, 120)}`
          )
        );
      }
    );
    req.on("timeout", () => req.destroy(new Error("releases/latest timed out")));
    req.on("error", reject);
  });
}

/** Build a synthetic release using conventional mav-gui-${ver}.{deb,AppImage,exe} asset names. */
function synthesizeRelease(version: string): GhRelease {
  const ver = version.replace(/^v/i, "");
  const tag = `v${ver}`;
  const base = `https://github.com/${releaseOwner()}/${releaseRepo()}/releases/download/${tag}`;
  const assets: GhAsset[] = [
    { name: `mav-gui-${ver}.deb`, browser_download_url: `${base}/mav-gui-${ver}.deb` },
    { name: `mav-gui-${ver}.AppImage`, browser_download_url: `${base}/mav-gui-${ver}.AppImage` },
    { name: `mav-gui-${ver}.exe`, browser_download_url: `${base}/mav-gui-${ver}.exe` },
  ];
  return {
    tag_name: tag,
    html_url: `https://github.com/${releaseOwner()}/${releaseRepo()}/releases/tag/${tag}`,
    assets,
    draft: false,
    prerelease: false,
  };
}

async function fetchLatestRelease(): Promise<GhRelease> {
  const url = `https://api.github.com/repos/${releaseOwner()}/${releaseRepo()}/releases/latest`;
  try {
    return await httpsGetJson<GhRelease>(url);
  } catch (apiErr) {
    // Rate limit / network: fall back to the public release redirect + known asset names.
    const ver = await fetchLatestTagViaRedirect();
    if (!isNumericVersionTag(ver)) {
      throw apiErr instanceof Error ? apiErr : new Error(String(apiErr));
    }
    return synthesizeRelease(ver);
  }
}

function emptyInfo(extra: Partial<AppUpdateInfo> = {}): AppUpdateInfo {
  return {
    packaged: isPackagedApp(),
    currentVersion: readCurrentAppVersion(),
    updateAvailable: false,
    availableVersion: null,
    assetName: null,
    assetUrl: null,
    releaseUrl: null,
    dismissedVersion: readDismissedVersion(),
    error: null,
    ...extra,
  };
}

export async function getAppUpdateInfo(): Promise<AppUpdateInfo> {
  const packaged = isPackagedApp();
  const current = readCurrentAppVersion();
  const dismissed = readDismissedVersion();
  if (!packaged || !current) {
    return emptyInfo({ packaged, currentVersion: current, dismissedVersion: dismissed });
  }
  try {
    const rel = await fetchLatestRelease();
    if (rel.draft || rel.prerelease) {
      return emptyInfo({ packaged, currentVersion: current, dismissedVersion: dismissed });
    }
    const available = (rel.tag_name || "").replace(/^v/i, "");
    if (!isNumericVersionTag(available)) {
      return emptyInfo({
        packaged,
        currentVersion: current,
        dismissedVersion: dismissed,
        releaseUrl: rel.html_url ?? null,
      });
    }
    const newer = compareAppVersions(available, current) > 0;
    const asset = newer ? preferredAsset(rel.assets || []) : null;
    const dismissedThis = dismissed != null && compareAppVersions(dismissed, available) === 0;
    const updateAvailable = Boolean(newer && asset && !dismissedThis);
    return {
      packaged,
      currentVersion: current,
      updateAvailable,
      availableVersion: newer ? available : null,
      assetName: asset?.name ?? null,
      assetUrl: asset?.browser_download_url ?? null,
      releaseUrl: rel.html_url ?? null,
      dismissedVersion: dismissed,
      error: null,
    };
  } catch (e) {
    // Network / API errors must not block the GUI.
    return emptyInfo({
      packaged,
      currentVersion: current,
      dismissedVersion: dismissed,
      error: e instanceof Error ? e.message : String(e),
    });
  }
}

export function dismissAppUpdate(version?: string | null): AppUpdateInfo {
  const target = (version || "").trim().replace(/^v/i, "");
  if (target && isNumericVersionTag(target)) {
    writeTextFile(skipVersionFile(), target);
  }
  return emptyInfo({
    packaged: isPackagedApp(),
    currentVersion: readCurrentAppVersion(),
    dismissedVersion: readDismissedVersion(),
  });
}

function downloadFile(url: string, dest: string): Promise<void> {
  const token = (process.env.GITHUB_TOKEN || process.env.GH_TOKEN || "").trim();
  return new Promise((resolve, reject) => {
    const doGet = (u: string, redirectsLeft: number) => {
      const lib = u.startsWith("http://") ? http : https;
      const headers: Record<string, string> = {
        "User-Agent": "mav-gui-update-download",
        Accept: "application/octet-stream",
      };
      if (token) headers.Authorization = `Bearer ${token}`;
      const req = lib.get(u, { headers, timeout: 120_000 }, (res) => {
        if (
          res.statusCode &&
          res.statusCode >= 300 &&
          res.statusCode < 400 &&
          res.headers.location &&
          redirectsLeft > 0
        ) {
          res.resume();
          doGet(res.headers.location, redirectsLeft - 1);
          return;
        }
        if (!res.statusCode || res.statusCode < 200 || res.statusCode >= 300) {
          res.resume();
          reject(new Error(`download failed: HTTP ${res.statusCode}`));
          return;
        }
        fs.mkdirSync(path.dirname(dest), { recursive: true });
        const out = createWriteStream(dest);
        pipeline(res, out).then(resolve, reject);
      });
      req.on("timeout", () => req.destroy(new Error("download timed out")));
      req.on("error", reject);
    };
    doGet(url, 5);
  });
}

type UpdateKind = "deb" | "appimage" | "exe" | "unknown";

function updateKindForAsset(assetName: string): UpdateKind {
  if (/\.deb$/i.test(assetName)) return "deb";
  if (/\.AppImage$/i.test(assetName)) return "appimage";
  if (/\.exe$/i.test(assetName)) return "exe";
  return "unknown";
}

function electronParentPid(): number {
  const ppid = process.ppid;
  return typeof ppid === "number" && Number.isFinite(ppid) && ppid > 1 ? ppid : process.pid;
}

function whichSync(cmd: string): string | null {
  const pathEnv = process.env.PATH || "";
  for (const dir of pathEnv.split(path.delimiter)) {
    if (!dir) continue;
    const candidate = path.join(dir, cmd);
    try {
      fs.accessSync(candidate, fs.constants.X_OK);
      return candidate;
    } catch {
      // keep looking
    }
  }
  return null;
}

function writeLinuxUpdaterScript(): string {
  const scriptPath = path.join(updatesDir(), "apply-update.sh");
  const body = `#!/usr/bin/env bash
set -euo pipefail
PACKAGE="$1"
OLD_PID="$2"
MODE="$3"
REPLACE_TARGET="\${4:-}"
LOG_DIR="$(dirname "$PACKAGE")"
LOG="$LOG_DIR/last-update.log"
mkdir -p "$LOG_DIR"
exec >>"$LOG" 2>&1
echo "[$(date -Is)] apply-update mode=$MODE package=$PACKAGE old_pid=$OLD_PID"

wait_for_exit() {
  local pid="$1"
  local i=0
  while kill -0 "$pid" 2>/dev/null; do
    i=$((i + 1))
    if [ "$i" -gt 120 ]; then
      echo "timed out waiting for pid $pid; continuing"
      break
    fi
    sleep 0.5
  done
  sleep 1
}

wait_for_exit "$OLD_PID"

launch_gui() {
  if command -v gtk-launch >/dev/null 2>&1 && gtk-launch mav-gui >/dev/null 2>&1; then
    return 0
  fi
  if command -v mav-gui >/dev/null 2>&1; then
    nohup mav-gui >/dev/null 2>&1 &
    return 0
  fi
  if [ -x /usr/bin/mav-gui ]; then
    nohup /usr/bin/mav-gui >/dev/null 2>&1 &
    return 0
  fi
  if [ -n "$REPLACE_TARGET" ] && [ -x "$REPLACE_TARGET" ]; then
    nohup env APPIMAGE_EXTRACT_AND_RUN=1 "$REPLACE_TARGET" >/dev/null 2>&1 &
    return 0
  fi
  echo "could not find mav-gui binary to relaunch"
  return 1
}

elevate() {
  if command -v pkexec >/dev/null 2>&1; then
    pkexec "$@"
  elif command -v sudo >/dev/null 2>&1; then
    sudo -n "$@" 2>/dev/null || sudo "$@"
  else
    echo "no pkexec/sudo available for elevated install" >&2
    return 127
  fi
}

case "$MODE" in
  deb)
    elevate apt-get install -y "$PACKAGE"
    launch_gui
    ;;
  appimage)
    chmod +x "$PACKAGE"
    if [ -n "$REPLACE_TARGET" ]; then
      # Replace the running AppImage once the old process has exited.
      mkdir -p "$(dirname "$REPLACE_TARGET")"
      mv -f "$PACKAGE" "$REPLACE_TARGET"
      chmod +x "$REPLACE_TARGET"
      nohup env APPIMAGE_EXTRACT_AND_RUN=1 "$REPLACE_TARGET" >/dev/null 2>&1 &
    else
      DEST="$HOME/.local/bin/mav-gui.AppImage"
      mkdir -p "$(dirname "$DEST")"
      mv -f "$PACKAGE" "$DEST"
      chmod +x "$DEST"
      nohup env APPIMAGE_EXTRACT_AND_RUN=1 "$DEST" >/dev/null 2>&1 &
    fi
    ;;
  *)
    echo "unsupported mode: $MODE" >&2
    exit 2
    ;;
esac

echo "[$(date -Is)] update finished"
`;
  fs.mkdirSync(path.dirname(scriptPath), { recursive: true });
  fs.writeFileSync(scriptPath, body, { mode: 0o755 });
  try {
    fs.chmodSync(scriptPath, 0o755);
  } catch {
    // best-effort
  }
  return scriptPath;
}

function writeWindowsUpdaterScript(): string {
  const scriptPath = path.join(updatesDir(), "apply-update.cmd");
  const body = `@echo off
setlocal
set PACKAGE=%~1
set OLD_PID=%~2
set LOG=%~dp1last-update.log
echo [%DATE% %TIME%] apply-update package=%PACKAGE% old_pid=%OLD_PID%>>"%LOG%"
:wait
tasklist /FI "PID eq %OLD_PID%" 2>nul | find "%OLD_PID%" >nul
if not errorlevel 1 (
  timeout /t 1 /nobreak >nul
  goto wait
)
timeout /t 1 /nobreak >nul
start /wait "" "%PACKAGE%" /S
if errorlevel 1 (
  echo installer failed>>"%LOG%"
  exit /b 1
)
set "APP=%LOCALAPPDATA%\\Programs\\MAV GUI\\MAV GUI.exe"
if exist "%APP%" (
  start "" "%APP%"
) else (
  echo could not find installed MAV GUI at %APP%>>"%LOG%"
)
echo [%DATE% %TIME%] update finished>>"%LOG%"
`;
  fs.mkdirSync(path.dirname(scriptPath), { recursive: true });
  fs.writeFileSync(scriptPath, body, "utf8");
  return scriptPath;
}

function spawnDetached(
  command: string,
  args: string[],
  opts: { cwd?: string; env?: NodeJS.ProcessEnv } = {}
): void {
  const child = spawn(command, args, {
    detached: true,
    stdio: "ignore",
    cwd: opts.cwd,
    env: opts.env ?? process.env,
  });
  child.on("error", (err) => {
    console.error("[app-update] updater spawn failed", err);
  });
  child.unref();
}

function runCommand(
  command: string,
  args: string[],
  opts: { env?: NodeJS.ProcessEnv } = {}
): Promise<void> {
  return new Promise((resolve, reject) => {
    const child = spawn(command, args, {
      stdio: ["ignore", "pipe", "pipe"],
      env: opts.env ?? process.env,
    });
    const chunks: Buffer[] = [];
    child.stdout?.on("data", (c) => chunks.push(Buffer.isBuffer(c) ? c : Buffer.from(c)));
    child.stderr?.on("data", (c) => chunks.push(Buffer.isBuffer(c) ? c : Buffer.from(c)));
    child.on("error", reject);
    child.on("close", (code) => {
      if (code === 0) {
        resolve();
        return;
      }
      const detail = Buffer.concat(chunks).toString("utf8").trim().slice(0, 400);
      reject(new Error(`${command} exited ${code}${detail ? `: ${detail}` : ""}`));
    });
  });
}

/** Install a .deb while the GUI is still open so the auth dialog can appear. */
async function installDebPackage(debPath: string): Promise<void> {
  const abs = path.resolve(debPath);
  if (whichSync("pkexec")) {
    await runCommand("pkexec", ["apt-get", "install", "-y", abs]);
    return;
  }
  if (whichSync("sudo")) {
    try {
      await runCommand("sudo", ["-n", "apt-get", "install", "-y", abs]);
      return;
    } catch {
      await runCommand("sudo", ["apt-get", "install", "-y", abs]);
      return;
    }
  }
  throw new Error("Need pkexec or sudo to install the .deb update");
}

function writeLinuxRelaunchScript(): string {
  const scriptPath = path.join(updatesDir(), "relaunch.sh");
  const logDir = updatesDir();
  const body = `#!/usr/bin/env bash
set -euo pipefail
OLD_PID="$1"
LOG_DIR=${JSON.stringify(logDir)}
LOG="$LOG_DIR/last-update.log"
mkdir -p "$LOG_DIR"
exec >>"$LOG" 2>&1
echo "[$(date -Is)] relaunch waiting for pid $OLD_PID"
i=0
while kill -0 "$OLD_PID" 2>/dev/null; do
  i=$((i + 1))
  if [ "$i" -gt 120 ]; then
    break
  fi
  sleep 0.5
done
sleep 1
if command -v gtk-launch >/dev/null 2>&1 && gtk-launch mav-gui >/dev/null 2>&1; then
  exit 0
fi
if command -v mav-gui >/dev/null 2>&1; then
  nohup mav-gui >/dev/null 2>&1 &
  exit 0
fi
if [ -x /usr/bin/mav-gui ]; then
  nohup /usr/bin/mav-gui >/dev/null 2>&1 &
  exit 0
fi
echo "could not find mav-gui binary to relaunch"
exit 1
`;
  fs.mkdirSync(path.dirname(scriptPath), { recursive: true });
  fs.writeFileSync(scriptPath, body, { mode: 0o755 });
  try {
    fs.chmodSync(scriptPath, 0o755);
  } catch {
    // best-effort
  }
  return scriptPath;
}

function scheduleQuitCurrentApp(): void {
  setTimeout(() => {
    const parent = electronParentPid();
    try {
      if (parent !== process.pid) process.kill(parent, "SIGTERM");
    } catch (e) {
      console.error("[app-update] failed to signal Electron parent", e);
    }
    try {
      process.exit(0);
    } catch {
      // ignore
    }
  }, 900);
}

/**
 * Download the release asset, apply it after this process exits, then relaunch.
 * Never opens the package with the desktop file association (e.g. Archive Manager).
 */
export async function installAppUpdate(): Promise<
  AppUpdateInfo & {
    downloadedPath?: string;
    message?: string;
    relaunching?: boolean;
  }
> {
  const info = await getAppUpdateInfo();
  if (!info.updateAvailable || !info.assetUrl || !info.assetName || !info.availableVersion) {
    return { ...info, message: "No update available to install" };
  }
  const kind = updateKindForAsset(info.assetName);
  if (kind === "unknown") {
    throw new Error(`Unsupported update package: ${info.assetName}`);
  }
  if (process.platform === "darwin") {
    throw new Error("macOS packaged updates are not supported yet");
  }

  const dest = path.join(updatesDir(), info.assetName);
  await downloadFile(info.assetUrl, dest);

  const oldPid = String(electronParentPid());

  if (process.platform === "win32") {
    if (kind !== "exe") throw new Error(`Expected .exe update on Windows, got ${info.assetName}`);
    const script = writeWindowsUpdaterScript();
    spawnDetached("cmd.exe", ["/c", script, dest, oldPid]);
    scheduleQuitCurrentApp();
    return {
      ...info,
      downloadedPath: dest,
      relaunching: true,
      message: "Installing update and relaunching MAV GUI…",
    };
  }

  // Linux .deb: install now (auth dialog while GUI is up), then quit + relaunch.
  if (kind === "deb") {
    await installDebPackage(dest);
    const relaunch = writeLinuxRelaunchScript();
    spawnDetached("bash", [relaunch, oldPid]);
    scheduleQuitCurrentApp();
    return {
      ...info,
      downloadedPath: dest,
      relaunching: true,
      message: "Update installed — relaunching MAV GUI…",
    };
  }

  // AppImage: replace on disk after this process exits, then relaunch.
  const replaceTarget = (process.env.APPIMAGE || "").trim() || "";
  const script = writeLinuxUpdaterScript();
  spawnDetached("bash", [script, dest, oldPid, "appimage", replaceTarget]);
  scheduleQuitCurrentApp();
  return {
    ...info,
    downloadedPath: dest,
    relaunching: true,
    message: "Installing update and relaunching MAV GUI…",
  };
}
