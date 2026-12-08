import { useEffect, useMemo, useRef } from "react";
import { Box } from "@mui/material";
import { Terminal } from "xterm";
import { FitAddon } from "xterm-addon-fit";
import "xterm/css/xterm.css";

type Props = {
  mode: "jetson" | "docker";
  wsBase: string;
  targetId: string | null;
  /** When false the pane may be display:none — fit again when it becomes visible. */
  visible?: boolean;
};

export function TerminalPane({ mode, wsBase, targetId, visible = true }: Props) {
  const elRef = useRef<HTMLDivElement | null>(null);
  const termRef = useRef<Terminal | null>(null);
  const fitRef = useRef<FitAddon | null>(null);
  const wsRef = useRef<WebSocket | null>(null);

  const wsUrl = useMemo(() => {
    const qs = new URLSearchParams({ mode });
    if (targetId) qs.set("targetId", targetId);
    return `${wsBase}/ws/term?${qs.toString()}`;
  }, [mode, targetId, wsBase]);

  useEffect(() => {
    const el = elRef.current;
    if (!el) return;

    const term = new Terminal({
      cursorBlink: true,
      fontSize: 12,
      fontFamily: 'ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, "Liberation Mono", "Courier New", monospace',
      theme: {
        background: "#0b0f14",
      },
      scrollback: 5000,
    });
    const fit = new FitAddon();
    term.loadAddon(fit);
    term.open(el);
    term.focus();

    termRef.current = term;
    fitRef.current = fit;

    const ws = new WebSocket(wsUrl);
    wsRef.current = ws;

    let clearedAfterConnect = false;
    let clearTimer: number | null = null;

    const sendResize = () => {
      try {
        // Skip fit while hidden — zero-size layout freezes a tiny canvas (half-black look).
        if (el.clientWidth < 8 || el.clientHeight < 8) return;
        fit.fit();
        const cols = term.cols;
        const rows = term.rows;
        if (ws.readyState === ws.OPEN) ws.send(JSON.stringify({ type: "resize", cols, rows }));
      } catch {}
    };

    const wipeStartupNoise = () => {
      if (clearedAfterConnect) return;
      clearedAfterConnect = true;
      try {
        term.reset();
      } catch {}
      try {
        if (ws.readyState === ws.OPEN) {
          // Remote clear so MOTD / login banner does not stay on screen.
          ws.send(JSON.stringify({ type: "input", data: "clear\n" }));
        }
      } catch {}
    };

    const ro = new ResizeObserver(() => sendResize());
    ro.observe(el);

    ws.onopen = () => {
      sendResize();
    };

    ws.onmessage = (ev) => {
      try {
        const msg = JSON.parse(String(ev.data)) as any;
        if (msg?.type === "output" && typeof msg.data === "string") {
          term.write(msg.data);
          return;
        }
        if (msg?.type === "status" && typeof msg.message === "string") {
          // Do not print [status]/ [connected] lines into the terminal.
          if (String(msg.message).toLowerCase().includes("connected") && !clearedAfterConnect) {
            if (clearTimer != null) window.clearTimeout(clearTimer);
            // Let brief MOTD/login text arrive, then wipe for a clean prompt.
            clearTimer = window.setTimeout(wipeStartupNoise, 700);
          }
        }
      } catch {
        term.write(String(ev.data));
      }
    };

    // Keep error/close silent in-pane — reconnect opens a fresh Terminal instance.
    ws.onerror = () => {};
    ws.onclose = () => {};

    const dispo = term.onData((data) => {
      try {
        if (ws.readyState === ws.OPEN) ws.send(JSON.stringify({ type: "input", data }));
      } catch {}
    });

    // initial fit after paint
    const t = window.setTimeout(sendResize, 50);

    return () => {
      window.clearTimeout(t);
      if (clearTimer != null) window.clearTimeout(clearTimer);
      try {
        dispo.dispose();
      } catch {}
      try {
        ro.disconnect();
      } catch {}
      try {
        ws.close();
      } catch {}
      wsRef.current = null;
      try {
        term.dispose();
      } catch {}
      termRef.current = null;
      fitRef.current = null;
    };
  }, [mode, wsUrl, targetId]);

  // Re-fit when the Terminals tab is shown (sessions may have been created while display:none).
  useEffect(() => {
    if (!visible) return;
    const el = elRef.current;
    const fit = fitRef.current;
    const term = termRef.current;
    const ws = wsRef.current;
    if (!el || !fit || !term) return;

    const run = () => {
      try {
        if (el.clientWidth < 8 || el.clientHeight < 8) return;
        fit.fit();
        if (ws && ws.readyState === ws.OPEN) {
          ws.send(JSON.stringify({ type: "resize", cols: term.cols, rows: term.rows }));
        }
      } catch {}
    };

    run();
    const raf = window.requestAnimationFrame(run);
    const t1 = window.setTimeout(run, 50);
    const t2 = window.setTimeout(run, 200);
    return () => {
      window.cancelAnimationFrame(raf);
      window.clearTimeout(t1);
      window.clearTimeout(t2);
    };
  }, [visible]);

  return (
    <Box
      ref={elRef}
      sx={{
        flex: 1,
        minHeight: 0,
        height: "100%",
        bgcolor: "#0b0f14",
        "& .xterm": { padding: 1, height: "100%" },
        "& .xterm-viewport": { backgroundColor: "#0b0f14" },
      }}
    />
  );
}
