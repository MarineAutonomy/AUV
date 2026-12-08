import type { VesselKey, VesselProfile } from "./VesselConnectCard";
import { NETWORK_MODE_LAN_IP, NETWORK_MODE_WIFI_IP } from "../networkMode";

export type ConnectFieldHistory = {
  hosts: string[];
  ports: string[];
  dirs: string[];
};

const STORAGE_KEY = "mavgui.connectFieldHistory.v1";
const MAX_PER_FIELD = 12;

type Store = Partial<Record<VesselKey, ConnectFieldHistory>>;

function defaultSeeds(vessel: VesselKey): ConnectFieldHistory {
  if (vessel === "AUV") {
    return {
      hosts: [NETWORK_MODE_LAN_IP, NETWORK_MODE_WIFI_IP],
      ports: ["22"],
      dirs: ["/home/timi/AUV", "/home/timi/AUVTEST"],
    };
  }
  return {
    hosts: [],
    ports: ["22"],
    dirs: ["/home/sookshma/ASV"],
  };
}

function readStore(): Store {
  try {
    const raw = localStorage.getItem(STORAGE_KEY);
    if (!raw) return {};
    const parsed = JSON.parse(raw) as Store;
    return parsed && typeof parsed === "object" ? parsed : {};
  } catch {
    return {};
  }
}

function writeStore(store: Store) {
  try {
    localStorage.setItem(STORAGE_KEY, JSON.stringify(store));
  } catch {
    // ignore quota / private mode
  }
}

function uniqPushFront(list: string[], value: string, max: number): string[] {
  const v = value.trim();
  if (!v) return list;
  const next = [v, ...list.filter((x) => x !== v)];
  return next.slice(0, max);
}

function mergeHistory(vessel: VesselKey, saved?: ConnectFieldHistory | null): ConnectFieldHistory {
  const seeds = defaultSeeds(vessel);
  const hosts = [...(saved?.hosts ?? [])];
  const ports = [...(saved?.ports ?? [])];
  const dirs = [...(saved?.dirs ?? [])];
  for (const h of seeds.hosts) {
    if (!hosts.includes(h)) hosts.push(h);
  }
  for (const p of seeds.ports) {
    if (!ports.includes(p)) ports.push(p);
  }
  for (const d of seeds.dirs) {
    if (!dirs.includes(d)) dirs.push(d);
  }
  return {
    hosts: hosts.slice(0, MAX_PER_FIELD),
    ports: ports.slice(0, MAX_PER_FIELD),
    dirs: dirs.slice(0, MAX_PER_FIELD),
  };
}

export function loadConnectFieldHistory(vessel: VesselKey): ConnectFieldHistory {
  const store = readStore();
  return mergeHistory(vessel, store[vessel]);
}

export function rememberConnectFields(vessel: VesselKey, profile: VesselProfile): ConnectFieldHistory {
  const store = readStore();
  const cur = mergeHistory(vessel, store[vessel]);
  const next: ConnectFieldHistory = {
    hosts: uniqPushFront(cur.hosts, profile.host, MAX_PER_FIELD),
    ports: uniqPushFront(cur.ports, profile.port || "22", MAX_PER_FIELD),
    dirs: uniqPushFront(cur.dirs, profile.auvDir, MAX_PER_FIELD),
  };
  store[vessel] = next;
  writeStore(store);
  return next;
}
