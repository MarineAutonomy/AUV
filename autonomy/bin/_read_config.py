#!/usr/bin/env python3
"""Parse autonomy/config/default.yaml → shell exports (no PyYAML required)."""
from __future__ import annotations

import re
import sys
from typing import Any, Dict, List

DEFAULT_NAV_SENSORS = "dvl,sbg,ping2,bar30_ps,uno_light"
DEFAULT_PERC_SENSORS = "ping360,frontscan,bottomcam,frontcam"


def _strip_comment(line: str) -> str:
    in_s = False
    out: List[str] = []
    i = 0
    while i < len(line):
        c = line[i]
        if c == "'" and not in_s:
            j = line.find("'", i + 1)
            if j < 0:
                out.append(line[i:])
                break
            out.append(line[i : j + 1])
            i = j + 1
            continue
        if c == '"':
            in_s = not in_s
            out.append(c)
            i += 1
            continue
        if c == "#" and not in_s:
            break
        out.append(c)
        i += 1
    return "".join(out).rstrip()


def _parse_scalar(raw: str) -> Any:
    s = raw.strip()
    if s == "":
        return ""
    if (s.startswith('"') and s.endswith('"')) or (s.startswith("'") and s.endswith("'")):
        return s[1:-1]
    low = s.lower()
    if low in ("true", "yes", "on"):
        return True
    if low in ("false", "no", "off"):
        return False
    if low in ("null", "~", "none"):
        return None
    if re.fullmatch(r"-?\d+", s):
        return int(s)
    if re.fullmatch(r"-?\d+\.\d+", s):
        return float(s)
    return s


def parse_simple_yaml(text: str) -> Dict[str, Any]:
    root: Dict[str, Any] = {}
    stack: list[tuple[int, Dict[str, Any]]] = [(-1, root)]
    for lineno, raw in enumerate(text.splitlines(), 1):
        line = _strip_comment(raw)
        if not line.strip():
            continue
        indent = len(line) - len(line.lstrip(" "))
        if "\t" in line[:indent]:
            raise ValueError(f"line {lineno}: tabs not allowed")
        m = re.match(r"^(\s*)([^:]+):\s*(.*)$", line)
        if not m:
            raise ValueError(f"line {lineno}: expected key: value (got {raw!r})")
        key = m.group(2).strip()
        val_raw = m.group(3).strip()
        while stack and indent <= stack[-1][0]:
            stack.pop()
        if not stack:
            raise ValueError(f"line {lineno}: indent underflow")
        parent = stack[-1][1]
        if val_raw == "":
            child: Dict[str, Any] = {}
            parent[key] = child
            stack.append((indent, child))
        else:
            parent[key] = _parse_scalar(val_raw)
    return root


def sh_quote(s: str) -> str:
    return "'" + s.replace("'", "'\"'\"'") + "'"


def bool_sh(v: Any) -> str:
    return "1" if v in (True, 1, "1", "true", "True", "yes", "on") else "0"


def ids_csv(block: Any, default: str) -> str:
    if not isinstance(block, dict):
        return default
    ids = block.get("ids")
    if ids is None or ids == "":
        return default
    return ",".join(p.strip() for p in str(ids).split(",") if p.strip())


def svc_enabled(block: Any, default: bool = True) -> str:
    if isinstance(block, bool):
        return bool_sh(block)
    if isinstance(block, dict):
        return bool_sh(block.get("enabled", default))
    return bool_sh(default)


def svc_timeout(block: Any, default: int) -> str:
    if isinstance(block, dict):
        return str(int(block.get("timeout_s") or default))
    return str(default)


def main() -> int:
    path = sys.argv[1] if len(sys.argv) > 1 else "config/default.yaml"
    with open(path, encoding="utf-8") as f:
        cfg = parse_simple_yaml(f.read())

    services = cfg.get("services") or {}
    containers = services.get("containers") or {}
    nav_s = services.get("nav_sensors") or {}
    perc_s = services.get("perception_sensors") or {}
    dvl_reset = services.get("dvl_reset") or {}
    navigation = services.get("navigation") or {}
    nav_integrity = services.get("nav_integrity") or {}
    perception_safety = services.get("perception_safety") or {}
    control3d = services.get("control3d") or {}
    mission = services.get("mission") or {}
    mission_name = "point_tracking_ilos"
    if isinstance(mission, dict) and mission.get("name"):
        mission_name = str(mission.get("name")).strip()
    if not re.fullmatch(r"[A-Za-z0-9_]+", mission_name or ""):
        raise ValueError(f"services.mission.name must be a mission file stem (got {mission_name!r})")

    exports = {
        "AGENT_URL": str(cfg.get("agent_url") or "http://127.0.0.1:9123").rstrip("/"),
        "WAIT_AGENT_TIMEOUT_S": str(int(cfg.get("wait_agent_timeout_s") or 180)),
        "STAGE_DELAY_S": str(int(cfg.get("stage_delay_s") or 5)),
        "ENSURE_COMPOSE": bool_sh(cfg.get("ensure_compose", True)),
        "COMPOSE_FILE": str(cfg.get("compose_file") or ".devcontainer/docker-compose.yml"),
        "COMPOSE_OVERRIDE": str(cfg.get("compose_override") or ""),
        "COMPOSE_PROJECT": str(cfg.get("compose_project") or "auv"),
        "COMPOSE_WORKDIR": str(cfg.get("compose_workdir") or ".devcontainer"),
        "SVC_CONTAINERS": svc_enabled(containers, True),
        "SVC_CONTAINERS_TIMEOUT_S": svc_timeout(containers, 180),
        "SVC_CONTAINERS_SERVICES": ids_csv(containers, "sookshma,rosbridge,web_video_server,vehicle_agent")
        if not (isinstance(containers, dict) and containers.get("services"))
        else ",".join(p.strip() for p in str(containers.get("services")).split(",") if p.strip()),
        "SVC_UDEV": bool_sh(services.get("udev", True)),
        "SVC_NAV_SENSORS": svc_enabled(nav_s, True),
        "SVC_NAV_SENSORS_IDS": ids_csv(nav_s, DEFAULT_NAV_SENSORS),
        "SVC_NAV_SENSORS_TIMEOUT_S": svc_timeout(nav_s, 90),
        "SVC_PERC_SENSORS": svc_enabled(perc_s, True),
        "SVC_PERC_SENSORS_IDS": ids_csv(perc_s, DEFAULT_PERC_SENSORS),
        "SVC_PERC_SENSORS_TIMEOUT_S": svc_timeout(perc_s, 120),
        "SVC_DVL_RESET": svc_enabled(dvl_reset, True),
        "SVC_DVL_RESET_TIMEOUT_S": svc_timeout(dvl_reset, 20),
        "SVC_NAVIGATION": svc_enabled(navigation, True),
        "SVC_NAVIGATION_TIMEOUT_S": svc_timeout(navigation, 90),
        "SVC_NAV_INTEGRITY": svc_enabled(nav_integrity, True),
        "SVC_NAV_INTEGRITY_TIMEOUT_S": svc_timeout(nav_integrity, 180),
        "SVC_PERCEPTION_SAFETY": svc_enabled(perception_safety, True),
        "SVC_PERCEPTION_SAFETY_TIMEOUT_S": svc_timeout(perception_safety, 60),
        "SVC_CONTROL3D": svc_enabled(control3d, True),
        "SVC_CONTROL3D_TIMEOUT_S": svc_timeout(control3d, 60),
        "SVC_MISSION": svc_enabled(mission, False),
        "SVC_MISSION_NAME": mission_name,
        "SVC_MISSION_TIMEOUT_S": svc_timeout(mission, 30),
    }
    for k, v in exports.items():
        print(f"{k}={sh_quote(v)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
