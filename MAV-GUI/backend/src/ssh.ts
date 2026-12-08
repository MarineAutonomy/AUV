import fs from "node:fs";
import path from "node:path";
import { Client, type ConnectConfig, type ClientChannel } from "ssh2";
import type { AppConfig } from "./config.js";

export type ExecResult = { code: number; stdout: string; stderr: string };
export type ExecResultWithOk = ExecResult & { ok: boolean };

/** Set MAV_SSH_PERSISTENT=0 to force connect-per-command (legacy) for A/B tests. */
export function persistentSshEnabled(): boolean {
  const v = (process.env.MAV_SSH_PERSISTENT ?? "1").trim().toLowerCase();
  return v !== "0" && v !== "false" && v !== "off" && v !== "no";
}

function readPrivateKeyIfSet(p?: string): string | undefined {
  if (!p) return undefined;
  const resolved = p.startsWith("~")
    ? path.join(process.env.HOME ?? "", p.slice(1))
    : p;
  return fs.readFileSync(resolved, "utf8");
}

export function buildSshConfig(cfg: AppConfig): ConnectConfig {
  const privateKey = readPrivateKeyIfSet(cfg.JETSON_PRIVATE_KEY);
  const agent = cfg.SSH_AUTH_SOCK ?? process.env.SSH_AUTH_SOCK;
  return {
    host: cfg.JETSON_HOST,
    port: cfg.JETSON_PORT,
    username: cfg.JETSON_USER,
    privateKey,
    password: cfg.JETSON_PASSWORD,
    agent,
    tryKeyboard: true,
    // Prefer keys/agent; keep it permissive to get you running quickly.
    readyTimeout: 20000,
    keepaliveInterval: 5000,
    keepaliveCountMax: 3
  };
}

export function bashLcInDir(dir: string, cmd: string): string {
  // Use double-quoted bash -lc payload so nested single quotes are safe.
  const qd = (s: string) =>
    `"${s
      .replaceAll("\\", "\\\\")
      .replaceAll('"', '\\"')
      .replaceAll("$", "\\$")
      .replaceAll("`", "\\`")}"`;
  const payload = `cd ${qd(dir)} && ${cmd}`;
  return `bash -lc ${qd(payload)}`;
}

/** Stable pool key for a destination (shared by heavy + status execs). */
export function sshPoolKey(sshConfig: ConnectConfig): string {
  return `${sshConfig.host ?? ""}:${sshConfig.port ?? 22}:${sshConfig.username ?? ""}`;
}

/**
 * Keeps one SSH Client open per destination. Multiple concurrent `exec` channels
 * are allowed (start + status polls can overlap). Reconnects on drop.
 */
class PersistentSshConnection {
  private client: Client | null = null;
  private connecting: Promise<Client> | null = null;
  private ended = false;

  constructor(private sshConfig: ConnectConfig) {}

  updateConfig(sshConfig: ConnectConfig) {
    this.sshConfig = sshConfig;
  }

  private connect(): Promise<Client> {
    if (this.connecting) return this.connecting;
    this.connecting = new Promise<Client>((resolve, reject) => {
      const conn = new Client();
      let settled = false;

      const fail = (err: Error) => {
        if (settled) return;
        settled = true;
        this.client = null;
        this.connecting = null;
        try {
          conn.end();
        } catch {}
        reject(err);
      };

      conn
        .on("ready", () => {
          if (settled) return;
          settled = true;
          this.client = conn;
          this.connecting = null;
          resolve(conn);
        })
        .on("close", () => {
          if (this.client === conn) this.client = null;
        })
        .on("end", () => {
          if (this.client === conn) this.client = null;
        })
        .on("error", (e: Error) => {
          if (!settled) fail(e);
          else if (this.client === conn) this.client = null;
        })
        .connect({
          ...this.sshConfig,
          readyTimeout: this.sshConfig.readyTimeout ?? 20000,
          keepaliveInterval: this.sshConfig.keepaliveInterval ?? 5000,
          keepaliveCountMax: this.sshConfig.keepaliveCountMax ?? 3,
        });
    });
    return this.connecting;
  }

  private async getClient(): Promise<Client> {
    if (this.ended) throw new Error("persistent SSH closed");
    if (this.client) return this.client;
    return this.connect();
  }

  private execOnClient(
    client: Client,
    command: string,
    opts?: { signal?: AbortSignal }
  ): Promise<ExecResult> {
    return new Promise((resolve, reject) => {
      if (opts?.signal?.aborted) {
        reject(new Error("aborted"));
        return;
      }
      let stdout = "";
      let stderr = "";
      let settled = false;
      let streamRef: ClientChannel | null = null;

      const settle = (fn: () => void) => {
        if (settled) return;
        settled = true;
        try {
          opts?.signal?.removeEventListener("abort", onAbort);
        } catch {}
        fn();
      };

      const onAbort = () => {
        try {
          streamRef?.close();
        } catch {}
        settle(() => reject(new Error("aborted")));
      };
      opts?.signal?.addEventListener("abort", onAbort, { once: true });

      client.exec(command, { pty: false }, (err: Error | undefined, stream: ClientChannel) => {
        if (err) {
          settle(() => reject(err));
          return;
        }
        streamRef = stream;
        stream
          .on("close", (code: number | null) => {
            settle(() => resolve({ code: code ?? 0, stdout, stderr }));
          })
          .on("data", (d: Buffer) => {
            stdout += d.toString("utf8");
          });
        stream.stderr.on("data", (d: Buffer) => {
          stderr += d.toString("utf8");
        });
      });
    });
  }

  async exec(command: string, opts?: { signal?: AbortSignal }): Promise<ExecResult> {
    let client = await this.getClient();
    try {
      return await this.execOnClient(client, command, opts);
    } catch (e) {
      if (opts?.signal?.aborted) throw e;
      // Drop stale client and retry once on a fresh connection.
      if (this.client === client) this.client = null;
      try {
        client.end();
      } catch {}
      client = await this.getClient();
      return await this.execOnClient(client, command, opts);
    }
  }

  close() {
    this.ended = true;
    this.connecting = null;
    const c = this.client;
    this.client = null;
    try {
      c?.end();
    } catch {}
  }
}

const persistentPools = new Map<string, PersistentSshConnection>();

export function getPersistentSsh(poolKey: string, sshConfig: ConnectConfig): PersistentSshConnection {
  let p = persistentPools.get(poolKey);
  if (!p) {
    p = new PersistentSshConnection(sshConfig);
    persistentPools.set(poolKey, p);
  } else {
    p.updateConfig(sshConfig);
  }
  return p;
}

export function closePersistentSsh(poolKey: string) {
  const p = persistentPools.get(poolKey);
  if (!p) return;
  p.close();
  persistentPools.delete(poolKey);
}

export function closeAllPersistentSsh() {
  for (const key of [...persistentPools.keys()]) closePersistentSsh(key);
}

export function execOnce(
  sshConfig: ConnectConfig,
  command: string,
  opts?: { signal?: AbortSignal }
): Promise<ExecResult> {
  return new Promise((resolve, reject) => {
    if (opts?.signal?.aborted) {
      reject(new Error("aborted"));
      return;
    }
    const conn = new Client();
    let stdout = "";
    let stderr = "";
    let settled = false;

    const settle = (fn: () => void) => {
      if (settled) return;
      settled = true;
      try {
        opts?.signal?.removeEventListener("abort", onAbort);
      } catch {}
      fn();
    };

    const onAbort = () => {
      try {
        conn.end();
      } catch {}
      settle(() => reject(new Error("aborted")));
    };
    opts?.signal?.addEventListener("abort", onAbort, { once: true });

    conn
      .on("ready", () => {
        if (opts?.signal?.aborted) {
          try {
            conn.end();
          } catch {}
          settle(() => reject(new Error("aborted")));
          return;
        }
        conn.exec(command, { pty: false }, (err: Error | undefined, stream: ClientChannel) => {
          if (err) {
            conn.end();
            settle(() => reject(err));
            return;
          }
          stream
            .on("close", (code: number | null) => {
              conn.end();
              settle(() => resolve({ code: code ?? 0, stdout, stderr }));
            })
            .on("data", (d: Buffer) => {
              stdout += d.toString("utf8");
            });
          stream.stderr.on("data", (d: Buffer) => {
            stderr += d.toString("utf8");
          });
        });
      })
      .on("error", (e: Error) => settle(() => reject(e)))
      .connect(sshConfig);
  });
}

async function execViaPoolOrOnce(
  poolKey: string,
  sshConfig: ConnectConfig,
  command: string,
  opts?: { signal?: AbortSignal }
): Promise<ExecResult> {
  if (!persistentSshEnabled()) {
    return execOnce(sshConfig, command, opts);
  }
  return getPersistentSsh(poolKey, sshConfig).exec(command, opts);
}

export async function execOnceWithTimeout(
  sshConfig: ConnectConfig,
  command: string,
  timeoutMs: number,
  poolKey?: string
): Promise<ExecResultWithOk> {
  const ac = new AbortController();
  const timer = setTimeout(() => ac.abort(), timeoutMs);
  try {
    const key = poolKey ?? sshPoolKey(sshConfig);
    const result = await execViaPoolOrOnce(key, sshConfig, command, { signal: ac.signal });
    return { ...result, ok: true };
  } catch (e) {
    const msg = String(e);
    if (msg.includes("aborted") || msg.includes("timeout")) {
      return { ok: false, code: 124, stdout: "", stderr: "timeout" };
    }
    return { ok: false, code: 255, stdout: "", stderr: msg };
  } finally {
    clearTimeout(timer);
  }
}

const execChains = new Map<string, Promise<unknown>>();

/** Serialize SSH exec per queue key so parallel heavy API calls do not pile up. */
export function execOnceSerialized(
  queueKey: string,
  sshConfig: ConnectConfig,
  command: string,
  timeoutMs?: number
): Promise<ExecResultWithOk> {
  const poolKey = sshPoolKey(sshConfig);
  const run = () =>
    timeoutMs != null
      ? execOnceWithTimeout(sshConfig, command, timeoutMs, poolKey)
      : execViaPoolOrOnce(poolKey, sshConfig, command).then((r) => ({ ...r, ok: true as const }));

  const prev = execChains.get(queueKey) ?? Promise.resolve();
  const job = prev.catch(() => undefined).then(run);
  execChains.set(
    queueKey,
    job.then(
      () => undefined,
      () => undefined
    )
  );
  return job;
}

/**
 * Lightweight read-only SSH (status probes). Skips the per-target heavy queue so a
 * cheap pgrep is not stuck behind docker compose. Still reuses the persistent SSH
 * connection to the same host when enabled.
 */
export function execOnceIndependent(
  sshConfig: ConnectConfig,
  command: string,
  timeoutMs: number
): Promise<ExecResultWithOk> {
  return execOnceWithTimeout(sshConfig, command, timeoutMs, sshPoolKey(sshConfig));
}

export function execStream(
  sshConfig: ConnectConfig,
  command: string,
  onData: (chunk: string) => void,
  onErr: (chunk: string) => void,
  onClose: (code: number | null) => void,
  opts?: {
    pty?: boolean;
    sendSigintOnStop?: boolean;
    retries?: number;
    retryDelayMs?: number;
  }
): { stop: () => void } {
  let conn: Client | null = null;
  let streamRef: ClientChannel | null = null;
  let closed = false;
  let cancelled = false;
  let attemptsLeft = opts?.retries ?? 0;

  const stop = () => {
    if (closed) return;
    closed = true;
    cancelled = true;
    try {
      if (streamRef && opts?.sendSigintOnStop) {
        // Best-effort Ctrl+C for PTY-backed sessions (like `docker run -it ...`).
        try {
          streamRef.write("\x03");
        } catch {}
      }
    } catch {}
    // Give the remote process a moment to exit cleanly.
    setTimeout(() => {
      try {
        if (streamRef) streamRef.close();
      } catch {}
      try {
        conn?.end();
      } catch {}
    }, opts?.sendSigintOnStop ? 200 : 0);
  };

  const connectOnce = () => {
    if (cancelled) return;
    conn = new Client();

    const maybeRetry = (why: string) => {
      if (cancelled) return false;
      if (attemptsLeft <= 0) return false;
      attemptsLeft -= 1;
      const delay = opts?.retryDelayMs ?? 350;
      onErr(`[SSH] ${why}, retrying in ${delay}ms (${attemptsLeft} left)\n`);
      try {
        conn?.end();
      } catch {}
      setTimeout(connectOnce, delay);
      return true;
    };

    conn.on("ready", () => {
        conn?.exec(
          command,
          { pty: opts?.pty ?? false },
          (err: Error | undefined, stream: ClientChannel) => {
            if (err) {
              onErr(`[SSH exec error] ${String(err)}\n`);
              stop();
              onClose(255);
              return;
            }
            streamRef = stream;
            stream
              .on("close", (code: number | null) => {
                stop();
                onClose(code);
              })
              .on("data", (d: Buffer) => onData(d.toString("utf8")));
            stream.stderr.on("data", (d: Buffer) => onErr(d.toString("utf8")));
          }
        );
      });

    conn.on("end", () => {
      // 'end' can happen for transport drop without a helpful error.
      const retried = maybeRetry("connection ended");
      if (retried) return;
      onErr("[SSH error] connection ended unexpectedly\n");
      stop();
      onClose(255);
    });

    // @types/ssh2 doesn't type Client 'close' cleanly; use any.
    (conn as any).on("close", (hadError: boolean) => {
      if (!cancelled && hadError) {
        const retried = maybeRetry("connection closed (hadError=true)");
        if (retried) return;
        onErr("[SSH error] connection closed unexpectedly\n");
        stop();
        onClose(255);
      }
    });

    conn.on("error", (e: any) => {
        const msg = String(e?.message ?? e);
        const code = String(e?.code ?? "");
        const isReset = code === "ECONNRESET" || msg.includes("ECONNRESET");

        if (!cancelled && isReset) {
          const retried = maybeRetry("ECONNRESET");
          if (retried) return;
        }

        onErr(`[SSH error] ${String(e)}\n`);
        stop();
        onClose(255);
      });

    conn.connect(sshConfig);
  };

  connectOnce();

  return { stop };
}
