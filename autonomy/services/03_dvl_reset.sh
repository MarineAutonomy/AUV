#!/usr/bin/env bash
# Service 3: reset DVL dead reckoning after the sensors are on, before navigation.
# Fail-closed: navigation does not start unless this reset is confirmed.
set -euo pipefail
# shellcheck source=../bin/_lib.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")/../bin" && pwd)/_lib.sh"

load_config

dvl_in_nav_sensors() {
  local sid
  while IFS= read -r sid; do
    [[ "${sid}" == "dvl" ]] && return 0
  done < <(_parse_id_csv "${SVC_NAV_SENSORS_IDS}")
  return 1
}

if [[ "${SVC_DVL_RESET}" != "1" || "${SVC_NAV_SENSORS}" != "1" ]] || ! dvl_in_nav_sensors; then
  log "Service DVL reset: skipped"
  clear_state "dvl_reset"
  record_state "dvl_reset" "SKIPPED"
  log "DVL reset - SKIPPED"
  exit 0
fi

require_state "nav_sensors" "ON"

clear_state "dvl_reset"
log "=== Service: DVL dead-reckoning reset ==="
reset_dvl_after_sensors "${SVC_NAV_SENSORS_IDS}"
record_state "dvl_reset" "OK"
log "DVL reset - OK"
stage_pause
