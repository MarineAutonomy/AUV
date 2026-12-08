// @ts-nocheck
// Ground-station Docker setup (files / Docker / image / auv_gs container).
// Xbox teleop is browser Gamepad API → vehicle rosbridge — not this module.
import { spawn } from "node:child_process";
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { execFile } from "node:child_process";
import { promisify } from "node:util";
const execFileAsync = promisify(execFile);
const moduleDir = path.dirname(fileURLToPath(import.meta.url));
/** Docker Hub repo (no tag). Version tags are 1.0, 2.0, … */
const GS_IMAGE_REPO = process.env.AUV_GS_IMAGE_REPO?.trim() || "aatmaj9/auv-ground-station";
/** If set to repo:tag, pins that image and disables Hub version offers. */
const GS_IMAGE_PIN = process.env.AUV_GS_IMAGE?.trim() || "";
/** Long-lived idle GS container (PC modem); Xbox teleop is browser Gamepad → rosbridge. */
const DOCKER_NAME = process.env.AUV_GS_NAME?.trim() || "auv_gs";
function mavGuiDataDir() {
    const home = process.env.HOME || process.env.USERPROFILE || "/tmp";
    return path.join(home, ".local", "share", "mav-gui");
}
function gsVersionFile() {
    return path.join(mavGuiDataDir(), "gs_image_version");
}
function gsSkipVersionFile() {
    return path.join(mavGuiDataDir(), "gs_image_skip_version");
}
function isNumericVersionTag(tag) {
    return /^\d+(\.\d+)*$/.test(tag);
}
function parseVersionParts(v) {
    if (!isNumericVersionTag(v))
        return null;
    return v.split(".").map((p) => Number(p));
}
/** Negative if a<b, 0 if equal, positive if a>b. */
export function compareVersions(a, b) {
    const pa = parseVersionParts(a);
    const pb = parseVersionParts(b);
    if (!pa || !pb)
        return 0;
    const n = Math.max(pa.length, pb.length);
    for (let i = 0; i < n; i++) {
        const x = pa[i] ?? 0;
        const y = pb[i] ?? 0;
        if (x !== y)
            return x - y;
    }
    return 0;
}
function readTextFile(p) {
    try {
        if (!fs.existsSync(p))
            return null;
        const t = fs.readFileSync(p, "utf8").trim();
        return t || null;
    }
    catch {
        return null;
    }
}
function writeTextFile(p, value) {
    fs.mkdirSync(path.dirname(p), { recursive: true });
    fs.writeFileSync(p, `${value}\n`, "utf8");
}
export function readInstalledGsVersion() {
    const fromEnv = process.env.AUV_GS_IMAGE_VERSION?.trim();
    if (fromEnv && isNumericVersionTag(fromEnv))
        return fromEnv;
    const fromFile = readTextFile(gsVersionFile());
    if (fromFile && isNumericVersionTag(fromFile))
        return fromFile;
    if (GS_IMAGE_PIN.includes(":")) {
        const tag = GS_IMAGE_PIN.slice(GS_IMAGE_PIN.lastIndexOf(":") + 1);
        if (isNumericVersionTag(tag))
            return tag;
    }
    return null;
}
function writeInstalledGsVersion(version) {
    writeTextFile(gsVersionFile(), version);
}
function imageRefForVersion(version) {
    return `${GS_IMAGE_REPO}:${version}`;
}
/** Active GS Docker image (pinned env wins). */
export function currentDockerImage() {
    if (GS_IMAGE_PIN)
        return GS_IMAGE_PIN;
    const v = readInstalledGsVersion();
    if (v)
        return imageRefForVersion(v);
    return imageRefForVersion("1.0");
}
let hubTagsCache = null;
const HUB_CACHE_MS = 60_000;
async function fetchHubVersionTags() {
    if (hubTagsCache && Date.now() - hubTagsCache.at < HUB_CACHE_MS) {
        return hubTagsCache.tags;
    }
    const url = `https://hub.docker.com/v2/repositories/${GS_IMAGE_REPO}/tags?page_size=100&ordering=-last_updated`;
    try {
        const ctrl = new AbortController();
        const t = setTimeout(() => ctrl.abort(), 12_000);
        const res = await fetch(url, { signal: ctrl.signal });
        clearTimeout(t);
        if (!res.ok)
            return hubTagsCache?.tags ?? [];
        const data = (await res.json());
        const tags = (data.results ?? [])
            .map((r) => r.name ?? "")
            .filter((n) => isNumericVersionTag(n));
        hubTagsCache = { at: Date.now(), tags };
        return tags;
    }
    catch {
        return hubTagsCache?.tags ?? [];
    }
}
export async function getNewestHubGsVersion() {
    const tags = await fetchHubVersionTags();
    if (tags.length === 0)
        return null;
    return tags.reduce((best, t) => (compareVersions(t, best) > 0 ? t : best));
}
export async function getGsImageUpdateInfo() {
    if (GS_IMAGE_PIN && !isNumericVersionTag(GS_IMAGE_PIN.split(":").pop() || "")) {
        return {
            available: false,
            currentVersion: readInstalledGsVersion(),
            availableVersion: null,
            availableImage: null,
            pinned: true,
        };
    }
    const current = readInstalledGsVersion();
    const newest = await getNewestHubGsVersion();
    if (!newest) {
        return {
            available: false,
            currentVersion: current,
            availableVersion: null,
            availableImage: null,
            pinned: Boolean(GS_IMAGE_PIN),
        };
    }
    // "Later" is session-only (frontend). Always report Hub newer tags so each launch can prompt.
    const newerThanCurrent = !current || compareVersions(newest, current) > 0;
    return {
        available: newerThanCurrent,
        currentVersion: current,
        availableVersion: newerThanCurrent ? newest : null,
        availableImage: newerThanCurrent ? imageRefForVersion(newest) : null,
        pinned: Boolean(GS_IMAGE_PIN),
    };
}
function isPackagedGsMode() {
    if (process.env.GS_PACKAGED === "1")
        return true;
    const bundle = (process.env.GROUND_STATION_BUNDLE ?? "").trim();
    if (bundle && fs.existsSync(path.join(bundle, "setup_env.sh")))
        return true;
    if (process.env.MAV_GUI_RESOURCES) {
        const p = path.join(process.env.MAV_GUI_RESOURCES, "ground_station");
        if (fs.existsSync(path.join(p, "setup_env.sh")))
            return true;
    }
    return false;
}
function packagedGsCandidates() {
    const userGs = userGroundStationDir();
    const bundle = (process.env.GROUND_STATION_BUNDLE ?? "").trim() ||
        (process.env.MAV_GUI_RESOURCES
            ? path.join(process.env.MAV_GUI_RESOURCES, "ground_station")
            : "");
    const fromEnv = (process.env.GROUND_STATION_DIR ?? process.env.AUV_GROUND_STATION_DIR ?? "").trim();
    const allowed = new Set();
    if (userGs)
        allowed.add(path.resolve(userGs));
    if (bundle)
        allowed.add(path.resolve(bundle));
    const out = [];
    // Writable user copy first (Docker setup target).
    out.push(userGs);
    // Explicit env only if it points at user copy or bundle — never ~/AUV/...
    if (fromEnv) {
        const resolved = path.resolve(fromEnv);
        if ([...allowed].some((a) => resolved === a || resolved.startsWith(a + path.sep))) {
            out.push(resolved);
        }
    }
    if (bundle)
        out.push(bundle);
    return out;
}
function devGsCandidates() {
    const fromEnv = (process.env.GROUND_STATION_DIR ?? process.env.AUV_GROUND_STATION_DIR ?? "").trim();
    return [
        fromEnv,
        userGroundStationDir(),
        process.env.GROUND_STATION_BUNDLE?.trim() || "",
        path.resolve(process.cwd(), "..", "..", "ground_station"),
        path.resolve(process.cwd(), "..", "ground_station"),
        path.resolve(process.cwd(), "ground_station"),
        path.resolve(moduleDir, "..", "..", "..", "ground_station"),
        path.resolve(moduleDir, "..", "..", "..", "..", "ground_station"),
    ].filter(Boolean);
}
export function resolveGroundStationDir() {
    const packaged = isPackagedGsMode();
    const candidates = packaged ? packagedGsCandidates() : devGsCandidates();
    const existing = candidates
        .map((c) => path.resolve(c))
        .filter((c, i, arr) => arr.indexOf(c) === i && fs.existsSync(path.join(c, "setup_env.sh")));
    if (existing.length === 0)
        return null;
    const userGs = path.resolve(userGroundStationDir());
    // AppImage / packaged: never use ~/AUV/ground_station. Prefer user copy, then bundle.
    if (packaged) {
        if (existing.includes(userGs))
            return userGs;
        return existing[0];
    }
    // Dev: prefer native install if present, else docker marker, else user/first.
    const withNative = existing.find((c) => hasNativeInstall(c));
    if (withNative)
        return withNative;
    if (existing.includes(userGs) && fs.existsSync(path.join(userGs, ".use_docker")))
        return userGs;
    const withDocker = existing.find((c) => fs.existsSync(path.join(c, ".use_docker")));
    if (withDocker)
        return withDocker;
    if (existing.includes(userGs))
        return userGs;
    return existing[0];
}
function hasNativeInstall(gs) {
    return fs.existsSync(path.join(gs, "ros2_ws", "install", "setup.bash"));
}
export function userGroundStationDir() {
    const home = process.env.HOME || process.env.USERPROFILE || "/tmp";
    return path.join(home, ".local", "share", "mav-gui", "ground_station");
}
function resolveBundleGroundStation() {
    const fromEnv = (process.env.GROUND_STATION_BUNDLE ?? "").trim();
    if (fromEnv && fs.existsSync(path.join(fromEnv, "setup_env.sh")))
        return path.resolve(fromEnv);
    if (process.env.MAV_GUI_RESOURCES) {
        const p = path.join(process.env.MAV_GUI_RESOURCES, "ground_station");
        if (fs.existsSync(path.join(p, "setup_env.sh")))
            return p;
    }
    // Dev-only: allow resolving from repo layout. Packaged must have BUNDLE/RESOURCES.
    if (!isPackagedGsMode()) {
        for (const c of devGsCandidates()) {
            if (c && fs.existsSync(path.join(c, "setup_env.sh")))
                return path.resolve(c);
        }
    }
    return null;
}
/** Copy bundled (possibly read-only AppImage) GS into ~/.local/share/mav-gui/ground_station */
export function ensureWritableGroundStation() {
    const dest = userGroundStationDir();
    const destSetup = path.join(dest, "setup_env.sh");
    const src = resolveBundleGroundStation();
    if (!fs.existsSync(destSetup)) {
        if (!src)
            return null;
        if (path.resolve(src) === path.resolve(dest))
            return dest;
        fs.mkdirSync(path.dirname(dest), { recursive: true });
        fs.cpSync(src, dest, {
            recursive: true,
            filter: (p) => {
                const base = path.basename(p);
                if (base === "build" || base === "install" || base === "log" || base === "__pycache__")
                    return false;
                if (base.endsWith(".pyc"))
                    return false;
                return true;
            },
        });
    }
    else if (src && path.resolve(src) !== path.resolve(dest)) {
        // Refresh launcher scripts from bundle (AppImage updates).
        for (const rel of [
            "scripts/ensure_gs_container.sh",
            "setup_env.sh",
            "docker/entrypoint.sh",
        ]) {
            const from = path.join(src, rel);
            const to = path.join(dest, rel);
            try {
                if (fs.existsSync(from)) {
                    fs.mkdirSync(path.dirname(to), { recursive: true });
                    fs.copyFileSync(from, to);
                }
            }
            catch {
                // may be root-owned from pkexec setup — Connect still works if scripts exist
            }
        }
    }
    try {
        fs.chmodSync(path.join(dest, "setup_env.sh"), 0o755);
        fs.chmodSync(path.join(dest, "scripts", "ensure_gs_container.sh"), 0o755);
        fs.chmodSync(path.join(dest, "docker", "entrypoint.sh"), 0o755);
    }
    catch {
        // ignore
    }
    return dest;
}
async function dockerImagePresent(image) {
    const ref = image ?? currentDockerImage();
    try {
        await execFileAsync("docker", ["image", "inspect", ref], { timeout: 3_000 });
        return true;
    }
    catch {
        try {
            await execFileAsync("sudo", ["-n", "docker", "image", "inspect", ref], { timeout: 3_000 });
            return true;
        }
        catch {
            return false;
        }
    }
}
async function dockerCmd(args, timeout = 120_000) {
    try {
        await execFileAsync("docker", args, { timeout, maxBuffer: 8 * 1024 * 1024 });
    }
    catch {
        await execFileAsync("sudo", ["-n", "docker", ...args], {
            timeout,
            maxBuffer: 8 * 1024 * 1024,
        });
    }
}
function pushSetupLogChunk(buf) {
    for (const line of buf.toString("utf8").split(/\r\n|\n|\r/))
        pushSetupLog(line);
}
function dockerPullLogged(image, timeout = 600_000) {
    return new Promise((resolve, reject) => {
        const run = (cmd, args) => {
            const proc = spawn(cmd, args, { stdio: ["ignore", "pipe", "pipe"] });
            proc.stdout?.on("data", pushSetupLogChunk);
            proc.stderr?.on("data", pushSetupLogChunk);
            return proc;
        };
        let proc = run("docker", ["pull", image]);
        let usedSudo = false;
        let settled = false;
        const finish = (err) => {
            if (settled)
                return;
            settled = true;
            clearTimeout(timer);
            if (err)
                reject(err);
            else
                resolve(undefined);
        };
        const timer = setTimeout(() => {
            try {
                proc.kill("SIGTERM");
            }
            catch {
                // ignore
            }
            finish(new Error("docker pull timed out"));
        }, timeout);
        const onExit = (code, signal) => {
            if (code === 0) {
                finish(null);
                return;
            }
            if (!usedSudo && code != null) {
                usedSudo = true;
                pushSetupLog("Retrying docker pull with sudo…");
                proc = run("sudo", ["-n", "docker", "pull", image]);
                proc.on("error", (e) => finish(e));
                proc.on("exit", onExit);
                return;
            }
            finish(new Error(`docker pull exited code=${code} signal=${signal}`));
        };
        proc.on("error", (err) => {
            if (usedSudo) {
                finish(err);
                return;
            }
            usedSudo = true;
            pushSetupLog("Retrying docker pull with sudo…");
            proc = run("sudo", ["-n", "docker", "pull", image]);
            proc.on("error", (e) => finish(e));
            proc.on("exit", onExit);
        });
        proc.on("exit", onExit);
    });
}
async function dockerInspectOut(args) {
    try {
        const { stdout } = await execFileAsync("docker", args, { timeout: 3_000 });
        return stdout.trim() || null;
    }
    catch {
        try {
            const { stdout } = await execFileAsync("sudo", ["-n", "docker", ...args], { timeout: 3_000 });
            return stdout.trim() || null;
        }
        catch {
            return null;
        }
    }
}
/** True only if auv_gs is running AND its image ID matches the target image. */
async function dockerGsContainerMatchesImage(image) {
    const ref = image ?? currentDockerImage();
    const names = await dockerInspectOut([
        "ps",
        "--filter",
        `name=^/${DOCKER_NAME}$`,
        "--format",
        "{{.Names}}",
    ]);
    if (!names?.split("\n").map((s) => s.trim()).includes(DOCKER_NAME)) {
        return false;
    }
    const wantId = await dockerInspectOut(["image", "inspect", "-f", "{{.Id}}", ref]);
    const haveId = await dockerInspectOut(["inspect", "-f", "{{.Image}}", DOCKER_NAME]);
    if (!wantId || !haveId)
        return false;
    return wantId === haveId;
}
const SETUP_LOG_MAX = 200;
let setupChild = null;
let setupPhase = "idle";
let setupError = null;
const setupLogs = [];
function pushSetupLog(line) {
    const t = line.replace(/\r/g, "").trimEnd();
    if (!t)
        return;
    setupLogs.push(t);
    while (setupLogs.length > SETUP_LOG_MAX)
        setupLogs.shift();
}
async function dockerUsable() {
    try {
        await execFileAsync("docker", ["version", "--format", "{{.Server.Version}}"], { timeout: 3_000 });
        return true;
    }
    catch {
        try {
            await execFileAsync("sudo", ["-n", "docker", "version", "--format", "{{.Server.Version}}"], {
                timeout: 3_000,
            });
            return true;
        }
        catch {
            return false;
        }
    }
}
/** Docker path readiness — order: files → docker → image → container → Docker mode. */
async function collectSetupChecks() {
    const gs = resolveGroundStationDir();
    const bundle = resolveBundleGroundStation();
    const userGs = userGroundStationDir();
    const image = currentDockerImage();
    const filesOk = Boolean((gs && fs.existsSync(path.join(gs, "setup_env.sh"))) ||
        (bundle && fs.existsSync(path.join(bundle, "setup_env.sh"))));
    const dockerOk = await dockerUsable();
    const imageOk = dockerOk ? await dockerImagePresent(image) : false;
    const containerOk = imageOk ? await dockerGsContainerMatchesImage(image) : false;
    const markerOk = Boolean(fs.existsSync(path.join(userGs, ".use_docker")) ||
        (gs && fs.existsSync(path.join(gs, ".use_docker"))));
    const ver = readInstalledGsVersion();
    const checks = [
        { id: "files", label: "Ground station files", ok: filesOk },
        { id: "docker", label: "Docker installed and running", ok: dockerOk },
        {
            id: "image",
            label: ver ? `Docker image ${GS_IMAGE_REPO}:${ver}` : `Docker image (${image})`,
            ok: imageOk,
        },
        {
            id: "container",
            label: imageOk
                ? `Idle container (${DOCKER_NAME}) running from ${ver ? `v${ver}` : image}`
                : `Idle container (${DOCKER_NAME}) (after image is ready)`,
            ok: containerOk,
        },
        { id: "mode", label: "Docker mode configured", ok: markerOk },
    ];
    return {
        checks,
        ready: checks.every((c) => c.ok),
        groundStationDir: gs ?? (filesOk ? bundle : null),
        dockerImagePresent: imageOk,
        useDockerMarker: markerOk,
    };
}
export async function getGroundStationSetupStatus(opts) {
    if (process.env.GS_SKIP_SETUP === "1" || process.platform === "win32") {
        return {
            platform: process.platform,
            skipped: true,
            needsSetup: false,
            ready: true,
            running: false,
            groundStationDir: resolveGroundStationDir(),
            dockerImage: currentDockerImage(),
            dockerImagePresent: false,
            useDockerMarker: false,
            checks: [],
            phase: "done",
            lastError: null,
            logTail: [],
            currentVersion: readInstalledGsVersion(),
            updateAvailable: false,
            availableVersion: null,
            availableImage: null,
            checkingImageVersion: false,
        };
    }
    const collected = await collectSetupChecks();
    const running = (setupChild != null && setupChild.exitCode == null) ||
        setupPhase === "updating" ||
        setupPhase === "running";
    const needsSetup = !collected.ready && !running;
    // Fast path: do not hit Docker Hub on every GUI poll (that stalled the checklist).
    let update = {
        available: false,
        currentVersion: readInstalledGsVersion(),
        availableVersion: null,
        availableImage: null,
        pinned: Boolean(GS_IMAGE_PIN),
    };
    if (opts?.checkHub && collected.dockerImagePresent) {
        update = await getGsImageUpdateInfo();
    }
    else if (collected.dockerImagePresent && hubTagsCache) {
        // Reuse recent Hub cache without a network wait when possible.
        update = await getGsImageUpdateInfo();
    }
    const updateAvailable = Boolean(!running &&
        collected.dockerImagePresent &&
        update.available &&
        Boolean(update.currentVersion));
    const checks = collected.checks.map((c) => {
        if (c.id !== "image")
            return c;
        const ver = update.currentVersion ?? readInstalledGsVersion();
        if (c.ok && ver) {
            return {
                ...c,
                label: `Docker image ${GS_IMAGE_REPO}:${ver}`,
            };
        }
        return c;
    });
    // Hub update availability is a prompt, not a setup failure. "Later" keeps local image;
    // ready is only about files/docker/image/container/mode on this PC.
    const ready = collected.ready;
    return {
        platform: process.platform,
        skipped: false,
        needsSetup: needsSetup && !updateAvailable,
        ready,
        running,
        groundStationDir: collected.groundStationDir,
        dockerImage: currentDockerImage(),
        dockerImagePresent: collected.dockerImagePresent,
        useDockerMarker: collected.useDockerMarker,
        checks,
        phase: running ? (setupPhase === "updating" ? "updating" : "running") : setupPhase,
        lastError: setupError,
        logTail: [...setupLogs],
        currentVersion: update.currentVersion ?? readInstalledGsVersion(),
        updateAvailable,
        availableVersion: update.availableVersion,
        availableImage: update.availableImage,
        checkingImageVersion: false,
    };
}
export type GroundStationSetupPhase = "files" | "docker" | "image" | "mode" | "all";

function spawnSetupScript(inner: string, opts?: { usePkexec?: boolean }) {
    const home = process.env.HOME || "";
    const user = process.env.USER || "";
    const tryPkexec = opts?.usePkexec !== false && fs.existsSync("/usr/bin/pkexec");
    const proc = tryPkexec
        ? spawn("pkexec", ["bash", "-lc", inner], {
            stdio: ["ignore", "pipe", "pipe"],
            env: { ...process.env, HOME: home, USER: user },
        })
        : spawn("bash", ["-lc", inner], {
            stdio: ["ignore", "pipe", "pipe"],
            env: { ...process.env },
        });
    setupChild = proc;
    if (tryPkexec)
        pushSetupLog("Using pkexec for administrator privileges…");
    proc.stdout?.on("data", (buf) => {
        for (const line of buf.toString("utf8").split("\n"))
            pushSetupLog(line);
    });
    proc.stderr?.on("data", (buf) => {
        for (const line of buf.toString("utf8").split("\n"))
            pushSetupLog(line);
    });
    return proc;
}

async function resolveSetupImageTarget() {
    const recorded = readInstalledGsVersion();
    const newest = await getNewestHubGsVersion();
    const recordedPresent = recorded
        ? await dockerImagePresent(imageRefForVersion(recorded))
        : false;
    let version;
    if (GS_IMAGE_PIN) {
        version = recorded ?? newest ?? "1.0";
    }
    else if (recordedPresent) {
        version = recorded;
    }
    else if (newest) {
        version = newest;
        if (recorded && recorded !== newest) {
            pushSetupLog(`No local image for v${recorded} — installing latest Hub v${newest}`);
        }
        else {
            pushSetupLog(`No local image — installing latest Hub v${newest}`);
        }
    }
    else {
        version = recorded ?? "1.0";
        pushSetupLog(`Could not query Docker Hub for latest tag — using v${version}`);
    }
    const image = GS_IMAGE_PIN || imageRefForVersion(version);
    return { version, image };
}

/**
 * Phased ground-station setup for the GUI checklist:
 * - files: copy AppImage ground_station → ~/.local/share/mav-gui
 * - docker: install Docker daemon only
 * - image: pull/build GS image only (no container)
 * - mode: ensure .use_docker marker
 * - all: legacy full setup_env.sh --docker (files + docker + image + container)
 */
export async function startGroundStationSetup(phase: GroundStationSetupPhase = "all") {
    if (process.env.GS_SKIP_SETUP === "1" || process.platform === "win32") {
        return getGroundStationSetupStatus();
    }
    if (setupChild && setupChild.exitCode == null) {
        return getGroundStationSetupStatus();
    }
    setupError = null;
    setupPhase = "copying";
    setupLogs.length = 0;

    let gs = null;
    try {
        pushSetupLog("Preparing ground station files…");
        gs = ensureWritableGroundStation();
    }
    catch (e) {
        setupPhase = "error";
        setupError = `Failed to copy ground_station: ${String(e)}`;
        pushSetupLog(setupError);
        return getGroundStationSetupStatus();
    }
    if (!gs) {
        setupPhase = "error";
        setupError = "ground_station not found (AppImage missing bundle?)";
        pushSetupLog(setupError);
        return getGroundStationSetupStatus();
    }
    process.env.GROUND_STATION_DIR = gs;
    pushSetupLog(`Using ${gs}`);

    if (phase === "files") {
        setupPhase = "done";
        pushSetupLog("Ground station files ready.");
        return getGroundStationSetupStatus();
    }

    if (phase === "mode") {
        try {
            fs.writeFileSync(path.join(gs, ".use_docker"), "");
            setupPhase = "done";
            pushSetupLog("Docker mode marker written (.use_docker).");
        }
        catch (e) {
            setupPhase = "error";
            setupError = e instanceof Error ? e.message : String(e);
            pushSetupLog(setupError);
        }
        return getGroundStationSetupStatus();
    }

    const home = process.env.HOME || "";
    const user = process.env.USER || "";

    if (phase === "docker") {
        pushSetupLog("Installing Docker only (no image pull)…");
        setupPhase = "running";
        const inner = [
            `export HOME=${JSON.stringify(home)}`,
            `export USER=${JSON.stringify(user)}`,
            `cd ${JSON.stringify(gs)}`,
            "chmod +x setup_env.sh 2>/dev/null || true",
            "exec ./setup_env.sh --install-docker",
        ].join(" && ");
        const proc = spawnSetupScript(inner);
        proc.on("error", (err) => {
            setupError = String(err);
            setupPhase = "error";
            pushSetupLog(`[error] ${err}`);
            setupChild = null;
        });
        proc.on("exit", (code, signal) => {
            pushSetupLog(`[docker install exit] code=${code} signal=${signal}`);
            setupChild = null;
            if (code === 0) {
                setupPhase = "done";
                setupError = null;
                pushSetupLog("Docker install step finished.");
            }
            else {
                setupPhase = "error";
                setupError = `docker install exited with code ${code}`;
            }
        });
        return getGroundStationSetupStatus();
    }

    if (phase === "image") {
        const { version, image } = await resolveSetupImageTarget();
        pushSetupLog(`Target image ${image} (version ${version})`);
        pushSetupLog("Pulling / ensuring Docker image (no container start)…");
        setupPhase = "running";
        const inner = [
            `export HOME=${JSON.stringify(home)}`,
            `export USER=${JSON.stringify(user)}`,
            `export AUV_GS_IMAGE_REPO=${JSON.stringify(GS_IMAGE_REPO)}`,
            `export AUV_GS_IMAGE=${JSON.stringify(image)}`,
            `export AUV_GS_IMAGE_VERSION=${JSON.stringify(version)}`,
            `cd ${JSON.stringify(gs)}`,
            "chmod +x setup_env.sh docker/entrypoint.sh 2>/dev/null || true",
            "exec ./setup_env.sh --ensure-image",
        ].join(" && ");
        const proc = spawnSetupScript(inner);
        proc.on("error", (err) => {
            setupError = String(err);
            setupPhase = "error";
            pushSetupLog(`[error] ${err}`);
            setupChild = null;
        });
        proc.on("exit", (code, signal) => {
            pushSetupLog(`[image ensure exit] code=${code} signal=${signal}`);
            setupChild = null;
            if (code === 0) {
                writeInstalledGsVersion(version);
                setupPhase = "done";
                setupError = null;
                pushSetupLog("Image step finished.");
            }
            else {
                setupPhase = "error";
                setupError = `image ensure exited with code ${code}`;
            }
        });
        return getGroundStationSetupStatus();
    }

    // phase === "all" — legacy full bootstrap (docker + image + container)
    const { version, image } = await resolveSetupImageTarget();
    pushSetupLog(`Target image ${image} (version ${version})`);
    pushSetupLog("Starting full setup (Docker + image + container). A password prompt may appear…");
    setupPhase = "running";
    const inner = [
        `export HOME=${JSON.stringify(home)}`,
        `export USER=${JSON.stringify(user)}`,
        `export AUV_GS_IMAGE_REPO=${JSON.stringify(GS_IMAGE_REPO)}`,
        `export AUV_GS_IMAGE=${JSON.stringify(image)}`,
        `export AUV_GS_IMAGE_VERSION=${JSON.stringify(version)}`,
        `cd ${JSON.stringify(gs)}`,
        "chmod +x setup_env.sh scripts/ensure_gs_container.sh docker/entrypoint.sh 2>/dev/null || true",
        "exec ./setup_env.sh --docker",
    ].join(" && ");
    const proc = spawnSetupScript(inner);
    proc.on("error", (err) => {
        setupError = String(err);
        setupPhase = "error";
        pushSetupLog(`[error] ${err}`);
        setupChild = null;
    });
    proc.on("exit", (code, signal) => {
        pushSetupLog(`[setup exit] code=${code} signal=${signal}`);
        setupChild = null;
        if (code === 0) {
            writeInstalledGsVersion(version);
            setupPhase = "done";
            setupError = null;
            pushSetupLog("Ground station setup finished.");
        }
        else {
            setupPhase = "error";
            setupError = `setup_env.sh exited with code ${code}`;
        }
    });
    return getGroundStationSetupStatus();
}
/** Pull a newer versioned image and recreate the idle container. */
export async function applyGroundStationImageUpdate(version) {
    if (process.env.GS_SKIP_SETUP === "1" || process.platform === "win32") {
        return getGroundStationSetupStatus();
    }
    if (setupChild && setupChild.exitCode == null) {
        return getGroundStationSetupStatus();
    }
    const info = await getGsImageUpdateInfo();
    const target = (version && isNumericVersionTag(version) ? version : null) || info.availableVersion;
    if (!target) {
        setupError = "No newer ground-station image version found on Docker Hub";
        setupPhase = "error";
        return getGroundStationSetupStatus();
    }
    const image = imageRefForVersion(target);
    setupError = null;
    setupPhase = "updating";
    setupLogs.length = 0;
    pushSetupLog(`Updating ground-station image → ${image}`);
    try {
        pushSetupLog(`Pulling ${image}…`);
        await dockerPullLogged(image, 600_000);
        writeInstalledGsVersion(target);
        try {
            fs.unlinkSync(gsSkipVersionFile());
        }
        catch {
            // ignore
        }
        pushSetupLog("Recreating idle container…");
        try {
            await dockerCmd(["rm", "-f", DOCKER_NAME], 30_000);
        }
        catch {
            // may not exist
        }
        const gs = ensureWritableGroundStation() ?? resolveGroundStationDir();
        if (!gs)
            throw new Error("ground_station dir missing");
        process.env.GROUND_STATION_DIR = gs;
        process.env.AUV_GS_IMAGE = image;
        process.env.AUV_GS_IMAGE_VERSION = target;
        await execFileAsync("bash", [path.join(gs, "scripts", "ensure_gs_container.sh")], {
            timeout: 120_000,
            env: {
                ...process.env,
                AUV_GS_IMAGE: image,
                AUV_GS_IMAGE_VERSION: target,
                AUV_GS_IMAGE_REPO: GS_IMAGE_REPO,
                AUV_GS_NAME: DOCKER_NAME,
            },
        });
        pushSetupLog(`Updated to ${target}.`);
        setupPhase = "done";
        hubTagsCache = null;
    }
    catch (e) {
        setupPhase = "error";
        setupError = e instanceof Error ? e.message : String(e);
        pushSetupLog(`[update error] ${setupError}`);
    }
    return getGroundStationSetupStatus();
}
/** Ensure idle container for the currently installed image (no Hub upgrade). */
export async function ensureCurrentGsContainer() {
    if (process.env.GS_SKIP_SETUP === "1" || process.platform === "win32") {
        return getGroundStationSetupStatus();
    }
    if (setupChild && setupChild.exitCode == null) {
        return getGroundStationSetupStatus();
    }
    const gs = ensureWritableGroundStation() ?? resolveGroundStationDir();
    if (!gs) {
        setupPhase = "error";
        setupError = "ground_station dir missing";
        return getGroundStationSetupStatus();
    }
    const version = readInstalledGsVersion() ?? "1.0";
    const image = GS_IMAGE_PIN || imageRefForVersion(version);
    setupPhase = "running";
    setupError = null;
    setupLogs.length = 0;
    pushSetupLog(`Ensuring idle container from current image ${image}…`);
    process.env.GROUND_STATION_DIR = gs;

    const home = process.env.HOME || "";
    const user = process.env.USER || "";
    const script = path.join(gs, "scripts", "ensure_gs_container.sh");
    const inner = [
        `export HOME=${JSON.stringify(home)}`,
        `export USER=${JSON.stringify(user)}`,
        `export AUV_GS_IMAGE=${JSON.stringify(image)}`,
        `export AUV_GS_IMAGE_VERSION=${JSON.stringify(version)}`,
        `export AUV_GS_IMAGE_REPO=${JSON.stringify(GS_IMAGE_REPO)}`,
        `export AUV_GS_NAME=${JSON.stringify(DOCKER_NAME)}`,
        `chmod +x ${JSON.stringify(script)} 2>/dev/null || true`,
        `exec bash ${JSON.stringify(script)}`,
    ].join(" && ");

    // Prefer direct docker; fall back to pkexec when the socket needs root
    // (common right after a fresh Docker install before re-login).
    const dockerOk = await dockerUsable();
    if (dockerOk) {
        try {
            await execFileAsync("bash", ["-lc", inner], {
                timeout: 180_000,
                env: { ...process.env },
            });
            pushSetupLog("Current-image container is ready.");
            setupPhase = "done";
            setupChild = null;
            return getGroundStationSetupStatus();
        }
        catch (e) {
            pushSetupLog(`[ensure container] direct run failed: ${e instanceof Error ? e.message : String(e)}`);
        }
    }

    const proc = spawnSetupScript(inner, { usePkexec: true });
    await new Promise((resolve) => {
        proc.on("error", (err) => {
            setupError = String(err);
            setupPhase = "error";
            pushSetupLog(`[error] ${err}`);
            setupChild = null;
            resolve(undefined);
        });
        proc.on("exit", (code, signal) => {
            pushSetupLog(`[ensure container exit] code=${code} signal=${signal}`);
            setupChild = null;
            if (code === 0) {
                setupPhase = "done";
                setupError = null;
                pushSetupLog("Current-image container is ready.");
            }
            else {
                setupPhase = "error";
                setupError = `ensure_gs_container exited with code ${code}`;
            }
            resolve(undefined);
        });
    });
    return getGroundStationSetupStatus();
}
/** Keep current image for this session (GUI "Later"). Do not permanently suppress Hub prompts. */
export async function dismissGroundStationImageUpdate() {
    const info = await getGsImageUpdateInfo();
    if (info.availableVersion && info.currentVersion) {
        pushSetupLog(`Skipped update to ${info.availableVersion} for this session — keeping ${info.currentVersion}.`);
    }
    else if (info.availableVersion) {
        pushSetupLog(`Skipped install of ${info.availableVersion} for this session.`);
    }
    // Drop legacy permanent skip file so 2.0 etc. can be offered again next launch.
    try {
        fs.unlinkSync(gsSkipVersionFile());
    }
    catch {
        // ignore
    }
    return ensureCurrentGsContainer();
}
