/**
 * A/B: current SSH+docker-exec path vs in-auv HTTP agent.
 *
 *   npx tsx scripts/bench-agent-vs-ssh.ts
 */
import { Client, type ConnectConfig } from "ssh2";
import {
  closeAllPersistentSsh,
  getPersistentSsh,
  sshPoolKey,
} from "../src/ssh.js";

const ssh: ConnectConfig = {
  host: process.env.JETSON_HOST ?? "192.168.194.10",
  port: Number(process.env.JETSON_PORT ?? 22),
  username: process.env.JETSON_USER ?? "timi",
  password: process.env.JETSON_PASSWORD ?? "password",
  tryKeyboard: true,
  readyTimeout: 20000,
  keepaliveInterval: 5000,
  keepaliveCountMax: 3,
};

const AGENT = `http://${ssh.host}:9123`;
const CONTAINER = "auv";

const SSH_STATUS =
  `docker exec -u mavlab ${CONTAINER} bash -lc ` +
  `'if pgrep -u mavlab -af sbg 2>/dev/null | grep -vE "pgrep|bash -lc|bash -ic|docker exec" | grep -q .; ` +
  `then echo running; else echo stopped; fi'`;

const SSH_START =
  `docker exec -d -u mavlab ${CONTAINER} bash -ic ` +
  `'ros2 launch sbg_driver sbg_device_launch.py'`;

const SSH_STOP =
  `docker exec -u mavlab ${CONTAINER} bash -lc ` +
  `'pkill -u mavlab -9 -f sbg >/dev/null 2>&1 || true'`;

function ms(n: number) {
  return `${n.toFixed(0)}ms`;
}

async function sshExec(cmd: string) {
  const t0 = performance.now();
  const r = await getPersistentSsh(sshPoolKey(ssh), ssh).exec(cmd);
  return { ms: performance.now() - t0, stdout: r.stdout.trim(), code: r.code };
}

async function httpJson(method: string, url: string) {
  const t0 = performance.now();
  const r = await fetch(url, { method });
  const j = (await r.json()) as any;
  return { ms: performance.now() - t0, j, ok: r.ok };
}

async function waitSsh(expect: "running" | "stopped", timeoutMs: number) {
  const t0 = performance.now();
  let probes = 0;
  let probeSum = 0;
  while (performance.now() - t0 < timeoutMs) {
    const r = await sshExec(SSH_STATUS);
    probes++;
    probeSum += r.ms;
    if (r.stdout.includes(expect)) {
      return { ok: true, wall: performance.now() - t0, probes, avg: probeSum / probes };
    }
    await new Promise((r) => setTimeout(r, 200));
  }
  return { ok: false, wall: performance.now() - t0, probes, avg: probes ? probeSum / probes : 0 };
}

async function waitAgent(expectRunning: boolean, timeoutMs: number) {
  const t0 = performance.now();
  let probes = 0;
  let probeSum = 0;
  while (performance.now() - t0 < timeoutMs) {
    const r = await httpJson("GET", `${AGENT}/sensors/status/sbg`);
    probes++;
    probeSum += r.ms;
    if (r.j?.running === expectRunning) {
      return { ok: true, wall: performance.now() - t0, probes, avg: probeSum / probes };
    }
    await new Promise((r) => setTimeout(r, 200));
  }
  return { ok: false, wall: performance.now() - t0, probes, avg: probes ? probeSum / probes : 0 };
}

async function avgStatus(label: string, fn: () => Promise<number>, n = 8) {
  const times: number[] = [];
  for (let i = 0; i < n; i++) times.push(await fn());
  const avg = times.reduce((a, b) => a + b, 0) / times.length;
  console.log(`${label}: ${times.map(ms).join(", ")}  avg=${ms(avg)}`);
  return avg;
}

async function deployAgent() {
  const src = await import("node:fs").then((fs) =>
    fs.readFileSync(new URL("./mav_sensor_agent.py", import.meta.url), "utf8")
  );
  // Write via SSH into container and start detached.
  const b64 = Buffer.from(src).toString("base64");
  const deploy = [
    `docker exec -u mavlab ${CONTAINER} bash -lc ` +
      `'echo ${b64} | base64 -d > /tmp/mav_sensor_agent.py'`,
    `docker exec -u mavlab ${CONTAINER} bash -lc ` +
      `'pkill -f mav_sensor_agent.py >/dev/null 2>&1 || true'`,
    `docker exec -d -u mavlab ${CONTAINER} bash -lc ` +
      `'python3 /tmp/mav_sensor_agent.py > /tmp/mav_sensor_agent.log 2>&1'`,
  ];
  for (const c of deploy) {
    const r = await sshExec(c);
    if (r.code !== 0) console.log("deploy step:", r.stdout, r.code);
  }
  // Wait until health
  for (let i = 0; i < 40; i++) {
    try {
      const h = await httpJson("GET", `${AGENT}/health`);
      if (h.ok) {
        console.log(`agent up after ${i} polls (${ms(h.ms)})`);
        return;
      }
    } catch {}
    await new Promise((r) => setTimeout(r, 250));
  }
  throw new Error("agent failed to come up — check /tmp/mav_sensor_agent.log in auv");
}

async function teardownAgent() {
  await sshExec(
    `docker exec -u mavlab ${CONTAINER} bash -lc 'pkill -f mav_sensor_agent.py >/dev/null 2>&1 || true'`
  );
}

async function main() {
  console.log(`Jetson ${ssh.username}@${ssh.host}  agent=${AGENT}`);
  await new Promise<void>((resolve, reject) => {
    const c = new Client();
    c.on("ready", () => {
      c.end();
      resolve();
    })
      .on("error", reject)
      .connect(ssh);
  });

  console.log("\n--- Deploy temporary agent inside auv ---");
  await deployAgent();

  // Clean SBG
  await sshExec(SSH_STOP);
  await new Promise((r) => setTimeout(r, 800));

  console.log("\n======== STATUS PROBES (SBG stopped) ========");
  const sshStatusAvg = await avgStatus("SSH+docker status", async () => (await sshExec(SSH_STATUS)).ms);
  const agentStatusAvg = await avgStatus(
    "AGENT HTTP status",
    async () => (await httpJson("GET", `${AGENT}/sensors/status/sbg`)).ms
  );

  console.log("\n======== ON → green ========");
  // SSH path
  await sshExec(SSH_STOP);
  await new Promise((r) => setTimeout(r, 500));
  let t0 = performance.now();
  const sshStart = await sshExec(SSH_START);
  const sshUp = await waitSsh("running", 20000);
  console.log(
    `SSH: start=${ms(sshStart.ms)} On→green=${ms(sshUp.wall)} probes=${sshUp.probes} avgProbe=${ms(sshUp.avg)} ok=${sshUp.ok}`
  );

  await sshExec(SSH_STOP);
  await new Promise((r) => setTimeout(r, 1000));

  // Agent path
  t0 = performance.now();
  const agStart = await httpJson("POST", `${AGENT}/sensors/start/sbg`);
  const agUp = await waitAgent(true, 20000);
  console.log(
    `AGENT: start=${ms(agStart.ms)} On→green=${ms(agUp.wall)} probes=${agUp.probes} avgProbe=${ms(agUp.avg)} ok=${agUp.ok}`
  );

  console.log("\n======== OFF → red ========");
  // ensure running first via agent
  if (!(await httpJson("GET", `${AGENT}/sensors/status/sbg`)).j?.running) {
    await httpJson("POST", `${AGENT}/sensors/start/sbg`);
    await waitAgent(true, 20000);
  }

  const sshStop = await sshExec(SSH_STOP);
  const sshDown = await waitSsh("stopped", 10000);
  console.log(
    `SSH: stop=${ms(sshStop.ms)} Off→red=${ms(sshDown.wall)} avgProbe=${ms(sshDown.avg)} ok=${sshDown.ok}`
  );

  await httpJson("POST", `${AGENT}/sensors/start/sbg`);
  await waitAgent(true, 20000);
  const agStop = await httpJson("POST", `${AGENT}/sensors/stop/sbg`);
  const agDown = await waitAgent(false, 10000);
  console.log(
    `AGENT: stop=${ms(agStop.ms)} Off→red=${ms(agDown.wall)} avgProbe=${ms(agDown.avg)} ok=${agDown.ok}`
  );

  console.log("\n======== COMPARISON ========");
  const statusSpeedup = ((sshStatusAvg - agentStatusAvg) / sshStatusAvg) * 100;
  console.log(
    `Status probe: SSH ${ms(sshStatusAvg)} → AGENT ${ms(agentStatusAvg)} (${statusSpeedup.toFixed(0)}% faster)`
  );
  console.log(
    `On→green wall: SSH ${ms(sshUp.wall)} → AGENT ${ms(agUp.wall)} (dominated by ROS boot either way)`
  );
  console.log(
    `Start command only: SSH ${ms(sshStart.ms)} → AGENT ${ms(agStart.ms)}`
  );
  console.log(
    `Stop command only: SSH ${ms(sshStop.ms)} → AGENT ${ms(agStop.ms)}`
  );

  console.log("\n--- Teardown agent + ensure SBG stopped ---");
  await httpJson("POST", `${AGENT}/sensors/stop/sbg`).catch(() => null);
  await teardownAgent();
  await sshExec(SSH_STOP);
  closeAllPersistentSsh();
  console.log("done");
}

main().catch(async (e) => {
  console.error(e);
  try {
    await teardownAgent();
  } catch {}
  closeAllPersistentSsh();
  process.exit(1);
});
