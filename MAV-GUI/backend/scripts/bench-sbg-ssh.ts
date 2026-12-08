/**
 * A/B timing: ephemeral SSH (connect per command) vs persistent SSH.
 * Exercises the same Jetson path the GUI uses for SBG On / status / Off.
 *
 *   cd MAV-GUI/backend && npx tsx scripts/bench-sbg-ssh.ts
 */
import { Client, type ConnectConfig } from "ssh2";
import {
  closeAllPersistentSsh,
  execOnce,
  getPersistentSsh,
  persistentSshEnabled,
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

const CONTAINER = process.env.DOCKER_CONTAINER ?? "auv";

const STATUS_CMD =
  `docker exec -u mavlab ${CONTAINER} bash -lc ` +
  `'if pgrep -u mavlab -af sbg 2>/dev/null | grep -vE "pgrep|bash -lc|bash -ic|docker exec" | grep -q .; ` +
  `then echo running; else echo stopped; fi'`;

const START_CMD =
  `docker exec -d -u mavlab ${CONTAINER} bash -ic ` +
  `'ros2 launch sbg_driver sbg_device_launch.py'`;

const STOP_CMD =
  `docker exec -u mavlab ${CONTAINER} bash -lc ` +
  `'pkill -u mavlab -9 -f sbg >/dev/null 2>&1 || true'`;

function ms(n: number) {
  return `${n.toFixed(0)}ms`;
}

async function ephemeralExec(command: string): Promise<{ code: number; stdout: string; ms: number }> {
  const t0 = performance.now();
  const r = await execOnce(ssh, command);
  return { code: r.code, stdout: r.stdout.trim(), ms: performance.now() - t0 };
}

async function persistentExec(command: string): Promise<{ code: number; stdout: string; ms: number }> {
  const t0 = performance.now();
  const r = await getPersistentSsh(sshPoolKey(ssh), ssh).exec(command);
  return { code: r.code, stdout: r.stdout.trim(), ms: performance.now() - t0 };
}

async function waitUntil(
  exec: (cmd: string) => Promise<{ stdout: string; ms: number }>,
  expect: "running" | "stopped",
  timeoutMs: number
) {
  const t0 = performance.now();
  let probes = 0;
  let probeMs = 0;
  while (performance.now() - t0 < timeoutMs) {
    const r = await exec(STATUS_CMD);
    probes += 1;
    probeMs += r.ms;
    if (r.stdout.includes(expect)) {
      return {
        ok: true,
        totalMs: performance.now() - t0,
        probes,
        probeMs,
        avgProbeMs: probeMs / probes,
      };
    }
    await new Promise((r) => setTimeout(r, 200));
  }
  return {
    ok: false,
    totalMs: performance.now() - t0,
    probes,
    probeMs,
    avgProbeMs: probes ? probeMs / probes : 0,
  };
}

async function runMode(
  label: string,
  exec: (cmd: string) => Promise<{ code: number; stdout: string; ms: number }>
) {
  console.log(`\n======== ${label} ========`);

  // Ensure clean start
  await exec(STOP_CMD);
  await new Promise((r) => setTimeout(r, 800));
  const before = await exec(STATUS_CMD);
  console.log(`pre-status: ${before.stdout} (${ms(before.ms)})`);

  // Warm: for persistent, first call may still connect
  const warm = await exec("bash -lc 'echo warm'");
  console.log(`warm exec: ${ms(warm.ms)}`);

  const status1 = await exec(STATUS_CMD);
  const status2 = await exec(STATUS_CMD);
  const status3 = await exec(STATUS_CMD);
  console.log(
    `status x3: ${ms(status1.ms)}, ${ms(status2.ms)}, ${ms(status3.ms)} ` +
      `(avg ${ms((status1.ms + status2.ms + status3.ms) / 3)})`
  );

  const tStart = performance.now();
  const start = await exec(START_CMD);
  const startApiMs = performance.now() - tStart;
  console.log(`SBG start (docker exec -d): ${ms(start.ms)} apiWall=${ms(startApiMs)} code=${start.code}`);

  const untilUp = await waitUntil(exec, "running", 20_000);
  console.log(
    `poll until RUNNING: ok=${untilUp.ok} wall=${ms(untilUp.totalMs)} ` +
      `probes=${untilUp.probes} avgProbe=${ms(untilUp.avgProbeMs)} sumProbe=${ms(untilUp.probeMs)}`
  );

  const tStop = performance.now();
  const stop = await exec(STOP_CMD);
  console.log(`SBG stop (pkill): ${ms(stop.ms)} wall=${ms(performance.now() - tStop)}`);

  const untilDown = await waitUntil(exec, "stopped", 10_000);
  console.log(
    `poll until STOPPED: ok=${untilDown.ok} wall=${ms(untilDown.totalMs)} ` +
      `probes=${untilDown.probes} avgProbe=${ms(untilDown.avgProbeMs)}`
  );

  return { statusAvg: (status1.ms + status2.ms + status3.ms) / 3, untilUp, untilDown, startMs: start.ms };
}

async function main() {
  console.log(`Jetson ${ssh.username}@${ssh.host}:${ssh.port} container=${CONTAINER}`);
  console.log(`persistentSshEnabled default=${persistentSshEnabled()}`);

  // Quick TCP/auth check
  await new Promise<void>((resolve, reject) => {
    const c = new Client();
    c.on("ready", () => {
      c.end();
      resolve();
    })
      .on("error", reject)
      .connect(ssh);
  });
  console.log("SSH auth OK");

  const ephemeral = await runMode("EPHEMERAL (new SSH every command)", ephemeralExec);

  closeAllPersistentSsh();
  // Ensure SBG stopped between modes
  await ephemeralExec(STOP_CMD);
  await new Promise((r) => setTimeout(r, 1000));

  const persistent = await runMode("PERSISTENT (reuse SSH connection)", persistentExec);
  closeAllPersistentSsh();

  console.log("\n======== COMPARISON ========");
  console.log(
    `avg status probe: ephemeral ${ms(ephemeral.statusAvg)} → persistent ${ms(persistent.statusAvg)} ` +
      `(${(((ephemeral.statusAvg - persistent.statusAvg) / ephemeral.statusAvg) * 100).toFixed(0)}% faster probes)`
  );
  console.log(
    `On→green wall: ephemeral ${ms(ephemeral.untilUp.totalMs)} → persistent ${ms(persistent.untilUp.totalMs)}`
  );
  console.log(
    `Off→red wall: ephemeral ${ms(ephemeral.untilDown.totalMs)} → persistent ${ms(persistent.untilDown.totalMs)}`
  );
  console.log(
    "Note: On→green wall is dominated by ROS boot; probe avg is the fair SSH comparison."
  );
}

main().catch((e) => {
  console.error(e);
  process.exit(1);
});
