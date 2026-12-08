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
  const v = (process.env.MAV_GUI_APP_VERSION || "").trim().replace(/^v/i, "");
  return v || null;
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

async function fetchLatestRelease(): Promise<GhRelease> {
  const url = `https://api.github.com/repos/${releaseOwner()}/${releaseRepo()}/releases/latest`;
  return httpsGetJson<GhRelease>(url);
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

function openInstaller(filePath: string): Promise<void> {
  return new Promise((resolve, reject) => {
    let child;
    if (process.platform === "win32") {
      child = spawn("cmd", ["/c", "start", "", filePath], { detached: true, stdio: "ignore" });
    } else if (process.platform === "darwin") {
      child = spawn("open", [filePath], { detached: true, stdio: "ignore" });
    } else {
      child = spawn("xdg-open", [filePath], { detached: true, stdio: "ignore" });
    }
    child.on("error", reject);
    child.unref();
    // xdg-open exits quickly; treat spawn success as enough.
    setTimeout(() => resolve(), 300);
  });
}

export async function installAppUpdate(): Promise<
  AppUpdateInfo & { downloadedPath?: string; message?: string }
> {
  const info = await getAppUpdateInfo();
  if (!info.updateAvailable || !info.assetUrl || !info.assetName || !info.availableVersion) {
    return { ...info, message: "No update available to install" };
  }
  const dest = path.join(updatesDir(), info.assetName);
  await downloadFile(info.assetUrl, dest);
  await openInstaller(dest);
  return {
    ...info,
    downloadedPath: dest,
    message:
      process.platform === "linux"
        ? `Downloaded ${info.assetName}. Finish the OS installer (e.g. sudo apt install ./${info.assetName}), then relaunch MAV GUI.`
        : `Downloaded ${info.assetName}. Finish the installer, then relaunch MAV GUI.`,
  };
}
