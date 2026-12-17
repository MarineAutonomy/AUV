#!/usr/bin/env bash
# Stop mission → control3d → safety → integrity → nav → sensor groups (reverse of boot).
# Always-on containers stay up.
set -euo pipefail
# shellcheck source=./_lib.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/_lib.sh"

load_config
log "Stopping autonomy services via ${AGENT_URL}"

if ! curl -fsS --max-time 5 "${AGENT_URL}/health" >/dev/null 2>&1; then
  die "Agent not reachable at ${AGENT_URL}/health"
fi

soft_post() {
  local path="$1"
  if agent_post "${path}" "{}" >/dev/null; then
    log "OK ${path}"
  else
    log "WARN ${path} failed (continuing)"
  fi
}

stop_sensor_group() {
  local ids_csv="$1"
  local sid
  local IFS=','
  # shellcheck disable=SC2086
  set -- ${ids_csv}
  for sid in "$@"; do
    sid="$(echo "${sid}" | tr -d '[:space:]')"
    [[ -n "${sid}" ]] || continue
    soft_post "/sensors/stop/${sid}"
  done
}

# Stop every 3D mission autonomy can start, even if the selected file later changes.
soft_post "/missions3d/point-tracking/stop"
soft_post "/missions3d/point-tracking-los/stop"
soft_post "/missions3d/depth-control/stop"
soft_post "/missions3d/station-keeping/stop"
soft_post "/missions3d/dwell/stop"
soft_post "/missions3d/circle/stop"
if [[ "${SVC_CONTROL3D}" == "1" ]]; then
  soft_post "/control3d/stop"
fi
# Stop safety even when autonomy leaves it disabled, so a leftover node cannot keep holding XY.
soft_post "/safety/stop"
if [[ "${SVC_NAV_INTEGRITY}" == "1" ]]; then
  soft_post "/nav_integrity/stop"
fi
if [[ "${SVC_NAVIGATION}" == "1" ]]; then
  soft_post "/nav/stop"
fi
if [[ "${SVC_PERC_SENSORS}" == "1" ]]; then
  stop_sensor_group "${SVC_PERC_SENSORS_IDS}"
fi
if [[ "${SVC_NAV_SENSORS}" == "1" ]]; then
  stop_sensor_group "${SVC_NAV_SENSORS_IDS}"
fi

clear_state "mission"
clear_state "mission_name"
clear_state "control3d"
clear_state "perception_safety"
clear_state "nav_integrity"
clear_state "navigation"
clear_state "perception_sensors"
clear_state "dvl_reset"
clear_state "nav_sensors"
clear_state "udev"
clear_state "containers"
log "Stop finished"
