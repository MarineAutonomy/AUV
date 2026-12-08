export type NetworkMode = "wifi" | "lan";

export const DEFAULT_NETWORK_MODE: NetworkMode = "lan";

export const NETWORK_MODE_WIFI_IP = "192.168.1.164";
export const NETWORK_MODE_LAN_IP = "192.168.194.10";
export const DEFAULT_JETSON_PASSWORD = "password";

/** Connect with this password to open an offline layout preview (no SSH). */
export const DEMO_PASSWORD = "demo";
export const DEMO_TARGET_ID = "demo";

export function defaultHostForMode(mode: NetworkMode = DEFAULT_NETWORK_MODE): string {
  return mode === "lan" ? NETWORK_MODE_LAN_IP : NETWORK_MODE_WIFI_IP;
}

export function composeOverrideFilename(mode: NetworkMode): string {
  return mode === "lan" ? "docker-compose.lan.yml" : "docker-compose.wifi.yml";
}

export function networkModeLabel(mode: NetworkMode): string {
  return mode === "lan" ? "LAN" : "Wi‑Fi";
}

/** Yellow highlight for the active Wi‑Fi / LAN toggle. */
export const networkModeToggleSx = {
  "& .MuiToggleButton-root.Mui-selected": {
    backgroundColor: "#ffeb3b",
    color: "rgba(0,0,0,0.87)",
    "&:hover": {
      backgroundColor: "#fdd835",
    },
  },
} as const;
