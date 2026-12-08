import { useCallback, useEffect, useRef, useState } from "react";
import {
  Box,
  Button,
  Chip,
  CircularProgress,
  Dialog,
  DialogActions,
  DialogContent,
  LinearProgress,
  Typography,
} from "@mui/material";
import CheckCircleIcon from "@mui/icons-material/CheckCircle";
import CancelIcon from "@mui/icons-material/Cancel";
import RadioButtonUncheckedIcon from "@mui/icons-material/RadioButtonUnchecked";
import SystemUpdateAltIcon from "@mui/icons-material/SystemUpdateAlt";

type SetupCheck = {
  id: string;
  label: string;
  ok: boolean;
};

type SetupStatus = {
  skipped?: boolean;
  needsSetup?: boolean;
  ready?: boolean;
  running?: boolean;
  phase?: string;
  lastError?: string | null;
  logTail?: string[];
  dockerImage?: string;
  checks?: SetupCheck[];
  dockerImagePresent?: boolean;
  currentVersion?: string | null;
  updateAvailable?: boolean;
  availableVersion?: string | null;
  availableImage?: string | null;
};

type Props = {
  apiFetch: (path: string, init?: RequestInit) => Promise<Response>;
};

const DISMISS_KEY = "mav-gui-gs-setup-dismissed";
const UPDATE_DISMISS_KEY = "mav-gui-gs-update-dismissed";
/** Persist across app restarts — skip the checklist when GS was already healthy. */
const READY_KEY = "mav-gui-gs-setup-ready";
const CHECK_ORDER = ["files", "docker", "image", "container", "mode"] as const;
const ROW_SPIN_MS = 1400;
const HUB_SPIN_MS = 1800;
const ACCENT = "#FFC107";

type ImageVisual = "idle" | "checking" | "pulling" | "prompt" | "ok" | "fail";

function writeReadyMarker(version: string | null | undefined) {
  try {
    localStorage.setItem(
      READY_KEY,
      JSON.stringify({ version: version ?? null, at: Date.now() })
    );
  } catch {
    // ignore
  }
}

function clearReadyMarker() {
  try {
    localStorage.removeItem(READY_KEY);
  } catch {
    // ignore
  }
}

/**
 * files → docker → image (Hub / pull) → container (diagnose + start) → Docker mode
 */
export function GroundStationSetupOverlay({ apiFetch }: Props) {
  const [open, setOpen] = useState(false);
  const [status, setStatus] = useState<SetupStatus | null>(null);
  const [bootError, setBootError] = useState<string | null>(null);
  const [revealedCount, setRevealedCount] = useState(0);
  const [activeSpin, setActiveSpin] = useState(false);
  const [imageVisual, setImageVisual] = useState<ImageVisual>("idle");
  const [offerUpdate, setOfferUpdate] = useState(false);
  /** Live text for the row currently spinning (image / container / …). */
  const [liveLabel, setLiveLabel] = useState<string | null>(null);

  const startedRef = useRef(false);
  const updateStartedRef = useRef(false);
  const dismissedRef = useRef(
    typeof sessionStorage !== "undefined" && sessionStorage.getItem(DISMISS_KEY) === "1"
  );
  const updateDismissedRef = useRef(
    typeof sessionStorage !== "undefined" && sessionStorage.getItem(UPDATE_DISMISS_KEY) === "1"
  );
  const logRef = useRef<HTMLPreElement | null>(null);
  const statusRef = useRef<SetupStatus | null>(null);
  const imageGateRef = useRef<{ resolve: (v: "ok" | "fail") => void } | null>(null);

  const sleep = (ms: number) => new Promise((r) => setTimeout(r, ms));

  const refresh = useCallback(
    async (opts?: { hub?: boolean }) => {
      const q = opts?.hub ? "?hub=1" : "";
      try {
        const r = await apiFetch(`/api/gs/setup/status${q}`, {
          signal: AbortSignal.timeout(opts?.hub ? 45_000 : 12_000),
        });
        if (!r.ok) {
          setBootError(`setup status HTTP ${r.status}`);
          return null;
        }
        const j = (await r.json()) as SetupStatus;
        statusRef.current = j;
        setStatus(j);
        setBootError(null);
        return j;
      } catch (e) {
        setBootError(e instanceof Error ? e.message : String(e));
        return null;
      }
    },
    [apiFetch]
  );

  const startSetup = useCallback(
    async (phase: "files" | "docker" | "image" | "mode" | "all" = "all") => {
      startedRef.current = true;
      const timeoutMs =
        phase === "image" || phase === "all"
          ? 600_000
          : phase === "docker"
            ? 300_000
            : 60_000;
      try {
        await apiFetch(`/api/gs/setup/start`, {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ phase }),
          signal: AbortSignal.timeout(timeoutMs),
        });
      } catch {
        // ignore — poll status below
      }
      for (let i = 0; i < 600; i++) {
        await sleep(1000);
        const s = await refresh();
        if (!s?.running && s?.phase !== "running" && s?.phase !== "copying") break;
      }
      return statusRef.current;
    },
    [apiFetch, refresh]
  );

  const checkOk = (s: SetupStatus | null, id: string) =>
    Boolean(s?.checks?.find((c) => c.id === id)?.ok);

  const finishImage = useCallback((result: "ok" | "fail", version?: string | null) => {
    setOfferUpdate(false);
    setLiveLabel(null);
    setImageVisual(result);
    if (result === "ok") {
      const ver = version ?? statusRef.current?.currentVersion;
      setStatus((prev) => {
        if (!prev?.checks) return prev;
        const repo = String(prev.dockerImage ?? "aatmaj9/auv-ground-station").replace(/:.*$/, "");
        return {
          ...prev,
          updateAvailable: false,
          currentVersion: ver ?? prev.currentVersion,
          checks: prev.checks.map((c) =>
            c.id === "image"
              ? {
                  ...c,
                  ok: true,
                  label: ver ? `Docker image ${repo}:${ver}` : c.label,
                }
              : c
          ),
        };
      });
    } else {
      setStatus((prev) => {
        if (!prev?.checks) return prev;
        return {
          ...prev,
          updateAvailable: false,
          checks: prev.checks.map((c) =>
            c.id === "image"
              ? { ...c, ok: false, label: "Docker image missing / update failed" }
              : c
          ),
        };
      });
    }
    imageGateRef.current?.resolve(result);
    imageGateRef.current = null;
  }, []);

  const startUpdate = useCallback(async () => {
    updateStartedRef.current = true;
    const target = statusRef.current?.availableVersion;
    setOfferUpdate(false);
    setImageVisual("pulling");
    setLiveLabel(
      target
        ? `Pulling docker image v${target}…`
        : "Checking docker image version…"
    );
    setActiveSpin(true);
    try {
      await apiFetch(`/api/gs/setup/update`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: "{}",
        signal: AbortSignal.timeout(600_000),
      });
    } catch {
      // handled below
    }
    const s = await refresh();
    if (s?.phase === "error" || !s?.dockerImagePresent) {
      setLiveLabel("Docker image pull failed");
      finishImage("fail");
    } else {
      setLiveLabel(`Docker image v${s.currentVersion ?? target} ready`);
      finishImage("ok", s.currentVersion ?? target);
    }
  }, [apiFetch, refresh, finishImage]);

  const dismissUpdate = useCallback(async () => {
    updateDismissedRef.current = true;
    try {
      sessionStorage.setItem(UPDATE_DISMISS_KEY, "1");
    } catch {
      // ignore
    }
    setOfferUpdate(false);
    setImageVisual("checking");
    setLiveLabel(
      `Keeping local image v${statusRef.current?.currentVersion ?? "…"}…`
    );
    try {
      await apiFetch(`/api/gs/setup/update/dismiss`, {
        method: "POST",
        signal: AbortSignal.timeout(180_000),
      });
    } catch {
      // ignore
    }
    const s = await refresh();
    if (s?.dockerImagePresent) finishImage("ok", s.currentVersion);
    else finishImage("fail");
  }, [apiFetch, refresh, finishImage]);

  const ensureContainer = useCallback(async () => {
    try {
      await apiFetch(`/api/gs/setup/ensure-container`, {
        method: "POST",
        signal: AbortSignal.timeout(180_000),
      });
    } catch {
      // ignore
    }
    return refresh();
  }, [apiFetch, refresh]);

  useEffect(() => {
    if (dismissedRef.current && updateDismissedRef.current) return;
    let cancelled = false;

    const run = async () => {
      let s: SetupStatus | null = null;
      for (let i = 0; i < 30 && !cancelled; i++) {
        s = await refresh();
        if (s && !s.skipped) break;
        if (s?.skipped) {
          setOpen(false);
          return;
        }
        await sleep(1000);
      }
      if (cancelled || !s) return;

      // Quiet Hub check when core setup looks healthy.
      if (s.ready) {
        const hub = (await refresh({ hub: true })) ?? s;
        if (cancelled) return;
        if (hub.ready) writeReadyMarker(hub.currentVersion);

        if (hub.updateAvailable && !updateDismissedRef.current) {
          // Already set up — only show the update prompt, not the full checklist walk.
          setOpen(true);
          setRevealedCount(CHECK_ORDER.length);
          setImageVisual("prompt");
          setOfferUpdate(true);
          setLiveLabel(
            `Docker image v${hub.currentVersion} — update v${hub.availableVersion} available`
          );
          setStatus(hub);
          statusRef.current = hub;
          const decision = await new Promise<"ok" | "fail">((resolve) => {
            imageGateRef.current = { resolve };
          });
          if (cancelled) return;
          setImageVisual(decision);
          setOfferUpdate(false);
          if (decision === "ok") writeReadyMarker(statusRef.current?.currentVersion);
          setOpen(false);
          return;
        }

        // Fully ready, no update (or update dismissed) — never reopen the checklist.
        setOpen(false);
        return;
      }

      // Not ready — clear stale "ready" marker and run the install walkthrough.
      clearReadyMarker();
      setOpen(true);
      setRevealedCount(0);
      setImageVisual("idle");
      setOfferUpdate(false);
      setLiveLabel(null);

      // 1) files — copy AppImage ground_station only
      setActiveSpin(true);
      setLiveLabel("Checking ground station files…");
      await sleep(ROW_SPIN_MS);
      if (cancelled) return;
      s = statusRef.current ?? (await refresh());
      if (!checkOk(s, "files")) {
        setLiveLabel("Installing ground station files…");
        await startSetup("files");
      }
      setLiveLabel(null);
      setActiveSpin(false);
      setRevealedCount(1);

      // 2) docker — install Docker daemon only (no pull / no container)
      setActiveSpin(true);
      setLiveLabel("Checking Docker…");
      await sleep(ROW_SPIN_MS);
      if (cancelled) return;
      s = await refresh();
      if (!checkOk(s, "docker")) {
        setLiveLabel("Installing Docker…");
        await startSetup("docker");
        s = await refresh();
      }
      setLiveLabel(null);
      setActiveSpin(false);
      setRevealedCount(2);

      // 3) image — Hub check + pull/build only
      setActiveSpin(true);
      setImageVisual("checking");
      setLiveLabel("Checking docker image version…");
      const hubSpin = sleep(HUB_SPIN_MS);
      s = await refresh({ hub: true });
      await hubSpin;
      if (cancelled) return;

      if (!s?.dockerImagePresent) {
        setImageVisual("pulling");
        setLiveLabel("Pulling docker image…");
        await startSetup("image");
        s = await refresh({ hub: true });
      }

      if (s?.dockerImagePresent && s.updateAvailable && !updateDismissedRef.current) {
        setImageVisual("prompt");
        setLiveLabel(
          `Docker image v${s.currentVersion} — update v${s.availableVersion} available`
        );
        setOfferUpdate(true);
        const decision = await new Promise<"ok" | "fail">((resolve) => {
          imageGateRef.current = { resolve };
        });
        if (cancelled) return;
        setImageVisual(decision);
      } else if (s?.dockerImagePresent) {
        setLiveLabel(`Docker image v${s.currentVersion} is up to date`);
        setImageVisual("ok");
        finishImage("ok", s.currentVersion);
      } else {
        setImageVisual("fail");
        finishImage("fail");
      }
      await sleep(500);
      if (cancelled) return;
      setOfferUpdate(false);
      setLiveLabel(null);
      setActiveSpin(false);
      setRevealedCount(3);

      // 4) container — start / recreate auv_gs only
      setActiveSpin(true);
      const ver = statusRef.current?.currentVersion ?? "?";
      setLiveLabel(`Checking auv_gs container matches image v${ver}…`);
      await sleep(ROW_SPIN_MS);
      if (cancelled) return;
      s = await refresh();

      if (!checkOk(s, "container")) {
        setLiveLabel(`Starting auv_gs container from image v${ver}…`);
        s = await ensureContainer();
        if (!checkOk(s, "container")) {
          setLiveLabel("Retrying container start…");
          await sleep(1000);
          s = await ensureContainer();
        }
      } else {
        setLiveLabel(`auv_gs container running from image v${ver}`);
        await sleep(600);
      }

      if (cancelled) return;
      setLiveLabel(null);
      setActiveSpin(false);
      setRevealedCount(4);

      // 5) mode — .use_docker marker
      setActiveSpin(true);
      setLiveLabel("Checking Docker mode…");
      await sleep(ROW_SPIN_MS);
      if (cancelled) return;
      s = await refresh();
      if (!checkOk(s, "mode")) {
        setLiveLabel("Configuring Docker mode…");
        await startSetup("mode");
      }
      setLiveLabel(null);
      setActiveSpin(false);
      setRevealedCount(5);

      s = await refresh();
      if (s?.ready) writeReadyMarker(s.currentVersion);
    };

    void run();
    return () => {
      cancelled = true;
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  useEffect(() => {
    if (logRef.current) logRef.current.scrollTop = logRef.current.scrollHeight;
  }, [status?.logTail]);

  useEffect(() => {
    if (!open || offerUpdate) return;
    const t = setInterval(() => {
      if (statusRef.current?.running || imageVisual === "pulling") void refresh();
    }, 2000);
    return () => clearInterval(t);
  }, [open, offerUpdate, refresh, imageVisual]);

  if (!open) return null;

  const running =
    Boolean(status?.running) ||
    status?.phase === "running" ||
    status?.phase === "updating" ||
    imageVisual === "pulling";
  const err = status?.phase === "error" && imageVisual !== "pulling";
  const checksById = new Map((status?.checks ?? []).map((c) => [c.id, c]));
  const orderedChecks: SetupCheck[] = CHECK_ORDER.map((id) => {
    const c = checksById.get(id);
    return c ?? { id, label: id, ok: false };
  });
  const allRevealed = revealedCount >= orderedChecks.length;
  const done = allRevealed && Boolean(status?.ready) && !running && !offerUpdate;
  const probing = !status && !err;

  const title = imageVisual === "pulling"
    ? "Pulling docker image"
    : imageVisual === "checking"
      ? "Checking image version"
      : done
        ? "Ground station ready"
        : "Setting up ground station";
  const subtitle = done
    ? "The PC ground station container is ready."
    : imageVisual === "pulling"
      ? "Downloading the image from Docker Hub. This can take several minutes."
      : "Preparing files → Docker → image pull → container → mode.";

  return (
    <Dialog
      open
      fullScreen={false}
      maxWidth={false}
      disableEscapeKeyDown={!done}
      PaperProps={{
        sx: {
          width: 760,
          height: 680,
          maxWidth: "calc(100vw - 32px)",
          maxHeight: "calc(100vh - 32px)",
          borderRadius: 2,
          overflow: "hidden",
          border: `2px solid ${ACCENT}`,
        },
      }}
    >
      <Box
        sx={{
          px: 3,
          pt: 2.25,
          pb: 1.5,
          flexShrink: 0,
        }}
      >
        <Box sx={{ display: "flex", alignItems: "center", gap: 1.5 }}>
          <Typography variant="h6" sx={{ fontWeight: 600, letterSpacing: -0.2, flex: 1 }}>
            {title}
          </Typography>
          {status?.currentVersion ? (
            <Chip size="small" label={`v${status.currentVersion}`} variant="outlined" />
          ) : null}
          {done ? <Chip size="small" color="success" label="Ready" /> : null}
        </Box>
        <Typography variant="body2" color="text.secondary" sx={{ mt: 0.5 }}>
          {subtitle}
        </Typography>
        <Box sx={{ height: 4, mt: 1.5 }}>
          {running && !offerUpdate ? (
            <LinearProgress
              sx={{
                height: 4,
                borderRadius: 1,
                bgcolor: "rgba(255, 193, 7, 0.2)",
                "& .MuiLinearProgress-bar": { bgcolor: ACCENT },
              }}
            />
          ) : null}
        </Box>
      </Box>

      <DialogContent
        sx={{
          display: "flex",
          flexDirection: "column",
          overflow: "hidden",
          minHeight: 0,
          px: 3,
          py: 2,
        }}
      >
        {bootError && !status ? (
          <Typography variant="body2" color="warning.main" sx={{ mb: 1 }}>
            Waiting for setup status: {bootError}
          </Typography>
        ) : null}

        <Box
          sx={{
            flexShrink: 0,
            border: 1,
            borderColor: "divider",
            borderRadius: 1.5,
            overflow: "hidden",
            mb: 2,
          }}
        >
          {orderedChecks.map((c, idx) => {
            const isImage = c.id === "image";
            const isContainer = c.id === "container";
            const revealed = idx < revealedCount;
            const isCurrent = idx === revealedCount;

            let icon: "tick" | "fail" | "spin" | "empty" = "empty";
            let label = c.label;

            if (isCurrent && liveLabel) {
              label = liveLabel;
            }

            if (isImage) {
              if (
                imageVisual === "checking" ||
                imageVisual === "prompt" ||
                imageVisual === "pulling"
              ) {
                icon = "spin";
                if (!liveLabel) {
                  label =
                    imageVisual === "pulling"
                      ? "Pulling docker image…"
                      : imageVisual === "prompt"
                        ? `Docker image v${status?.currentVersion ?? "?"} — update available`
                        : "Checking docker image version…";
                }
              } else if (revealed || imageVisual === "ok" || imageVisual === "fail") {
                // Trust the image-step decision. Later status polls (container/mode)
                // can briefly report dockerImagePresent=false and must not flip a tick to ✗.
                icon = imageVisual === "fail" ? "fail" : imageVisual === "ok" || c.ok ? "tick" : "fail";
              } else if (isCurrent && activeSpin) {
                icon = "spin";
              }
            } else if (revealed) {
              icon = c.ok ? "tick" : "fail";
            } else if (isCurrent && activeSpin) {
              icon = "spin";
              if (isContainer && !liveLabel) {
                label = "Checking auv_gs container…";
              }
            }

            return (
              <Box
                key={c.id}
                sx={{
                  display: "flex",
                  alignItems: "center",
                  gap: 1.25,
                  px: 1.5,
                  py: 1,
                  borderBottom: idx < orderedChecks.length - 1 ? 1 : 0,
                  borderColor: "divider",
                  bgcolor: isCurrent && activeSpin ? "action.hover" : "transparent",
                }}
              >
                <Box sx={{ width: 22, height: 22, display: "flex", alignItems: "center", justifyContent: "center" }}>
                  {icon === "tick" ? (
                    <CheckCircleIcon color="success" sx={{ fontSize: 20 }} />
                  ) : icon === "spin" ? (
                    <CircularProgress size={16} thickness={5} sx={{ color: ACCENT }} />
                  ) : icon === "fail" ? (
                    <CancelIcon color="warning" sx={{ fontSize: 20 }} />
                  ) : (
                    <RadioButtonUncheckedIcon color="disabled" sx={{ fontSize: 20 }} />
                  )}
                </Box>
                <Typography variant="body2" sx={{ fontWeight: 500 }}>
                  {label}
                </Typography>
              </Box>
            );
          })}
        </Box>

        {err && status?.lastError ? (
          <Typography variant="body2" color="error" sx={{ mb: 1, flexShrink: 0 }}>
            {status.lastError}
          </Typography>
        ) : null}

        <Box
          sx={{
            flex: 1,
            minHeight: 0,
            display: "flex",
            flexDirection: "column",
            border: 1,
            borderColor: "divider",
            borderRadius: 1.5,
            overflow: "hidden",
          }}
        >
          <Typography
            variant="caption"
            sx={{
              px: 1.5,
              py: 0.75,
              letterSpacing: 0.6,
              textTransform: "uppercase",
              color: "#111",
              bgcolor: ACCENT,
              borderBottom: 1,
              borderColor: "divider",
              flexShrink: 0,
            }}
          >
            Setup log
          </Typography>
          <Box
            component="pre"
            ref={logRef}
            sx={{
              m: 0,
              p: 1.5,
              flex: 1,
              minHeight: 0,
              overflow: "auto",
              bgcolor: "rgba(15,18,22,0.96)",
              color: "#c8d0d8",
              fontSize: 12,
              lineHeight: 1.5,
              fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
            }}
          >
            {(status?.logTail ?? []).join("\n") ||
              (done
                ? "Ground station setup finished."
                : probing
                  ? "Checking…"
                  : running
                    ? "Working…"
                    : "")}
          </Box>
        </Box>
      </DialogContent>

      {offerUpdate ? (
        <Box
          sx={{
            mx: 3,
            mb: 1,
            px: 1.5,
            py: 1.25,
            display: "flex",
            alignItems: "center",
            gap: 1.5,
            border: 1,
            borderColor: "primary.main",
            borderRadius: 1.5,
            bgcolor: "action.hover",
            flexShrink: 0,
          }}
        >
          <SystemUpdateAltIcon color="primary" fontSize="small" />
          <Box sx={{ flex: 1, minWidth: 0 }}>
            <Typography variant="body2" sx={{ fontWeight: 600 }}>
              Update available
            </Typography>
            <Typography variant="caption" color="text.secondary">
              v{status?.currentVersion} → v{status?.availableVersion}
              {status?.availableImage ? `  ·  ${status.availableImage}` : ""}
            </Typography>
          </Box>
          <Button size="small" color="inherit" onClick={() => void dismissUpdate()}>
            Later
          </Button>
          <Button size="small" variant="contained" onClick={() => void startUpdate()}>
            Install
          </Button>
        </Box>
      ) : null}

      {done || err ? (
        <DialogActions sx={{ px: 3, py: 1.5, borderTop: 1, borderColor: "divider" }}>
          {err ? (
            <Button variant="outlined" onClick={() => window.location.reload()}>
              Retry
            </Button>
          ) : null}
          <Box sx={{ flex: 1 }} />
          <Button
            variant={done ? "contained" : "text"}
            onClick={() => {
              dismissedRef.current = true;
              try {
                sessionStorage.setItem(DISMISS_KEY, "1");
              } catch {
                // ignore
              }
              if (done || status?.ready) writeReadyMarker(status?.currentVersion);
              setOpen(false);
            }}
          >
            {done ? "Close" : "Continue anyway"}
          </Button>
        </DialogActions>
      ) : null}
    </Dialog>
  );
}
