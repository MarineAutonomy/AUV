import { defineConfig, loadEnv, type Plugin } from "vite";
import react from "@vitejs/plugin-react";
import fs from "node:fs";
import path from "node:path";

/**
 * roslib's browser entry does `var ROSLIB = this.ROSLIB || {...}`. In bundled ESM,
 * top-level `this` is undefined, so production/Electron crashes with:
 * "Cannot read properties of undefined (reading 'ROSLIB')".
 */
const roslibGlobalThisFix: Plugin = {
  name: "roslib-globalthis-fix",
  transform(code, id) {
    if (!id.includes("roslib") || !id.endsWith("RosLib.js")) return null;
    if (!code.includes("var ROSLIB = this.ROSLIB ||")) return null;
    return code.replace(
      "var ROSLIB = this.ROSLIB ||",
      'var ROSLIB = (typeof globalThis !== "undefined" ? globalThis : typeof window !== "undefined" ? window : {}).ROSLIB ||'
    );
  },
};

export default defineConfig(({ mode }) => {
  const env = loadEnv(mode, process.cwd(), "");
  const backendHost = (env.VITE_BACKEND_HOST || "localhost").trim();
  const fixedPort = (env.VITE_BACKEND_PORT || "").trim();
  const backendPortFile = path.resolve(process.cwd(), "..", ".mav_gui_backend_port");

  const resolveTarget = (scheme: "http" | "ws"): string => {
    if (fixedPort) return `${scheme}://${backendHost}:${fixedPort}`;
    try {
      const raw = fs.readFileSync(backendPortFile, "utf8").trim();
      const p = Number(raw);
      if (Number.isFinite(p) && p > 0) return `${scheme}://${backendHost}:${p}`;
    } catch {}
    return `${scheme}://${backendHost}:8000`;
  };

  return {
    plugins: [react(), roslibGlobalThisFix],
    server: {
      watch: {
        usePolling: true,
        interval: 1000,
      },
      proxy: {
        "/api": {
          target: resolveTarget("http"),
          changeOrigin: true,
          // Read current backend port on each request during dev.
          router: () => resolveTarget("http"),
        },
        "/ws": {
          target: resolveTarget("ws"),
          ws: true,
          router: () => resolveTarget("ws"),
        },
      },
    },
  };
});

