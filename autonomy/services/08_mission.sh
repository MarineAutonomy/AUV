#!/usr/bin/env bash
# Service 8: start the 3D mission selected in config/default.yaml.
# Change services.mission.name to the autonomy/missions/<name>.yaml file to run.
set -euo pipefail
# shellcheck source=../bin/_lib.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")/../bin" && pwd)/_lib.sh"

load_config
[[ "${SVC_MISSION}" == "1" ]] || {
  log "Service mission: skipped"
  clear_state "mission"
  clear_state "mission_name"
  record_state "mission" "SKIPPED"
  log "Mission - SKIPPED"
  exit 0
}

[[ "${SVC_CONTROL3D}" == "1" ]] || die "Mission start requires control3d"
require_state "control3d" "ACTIVE"
if [[ "${SVC_PERCEPTION_SAFETY}" == "1" ]]; then
  require_state "perception_safety" "OK"
fi

MISSION_FILE="${AUTONOMY_ROOT}/missions/${SVC_MISSION_NAME}.yaml"
[[ -f "${MISSION_FILE}" ]] || die "Mission file missing: ${MISSION_FILE}"

mission_out="$(python3 "${AUTONOMY_ROOT}/bin/_mission_file.py" "${MISSION_FILE}")" \
  || die "failed to parse ${MISSION_FILE}"
# shellcheck disable=SC1090
eval "${mission_out}"

clear_state "mission"
clear_state "mission_name"
log "=== Service: mission ${MISSION_NAME} (${MISSION_FILE}) ==="

nav_status="$(agent_get "/nav_integrity/status")" \
  || die "GET /nav_integrity/status failed"
json_true "${nav_status}" "navOk" \
  || die "Mission start requires live navOk"

# A previous mission must not keep publishing references under the newly selected file.
for stop_path in \
  /missions3d/point-tracking/stop \
  /missions3d/point-tracking-los/stop \
  /missions3d/depth-control/stop \
  /missions3d/station-keeping/stop \
  /missions3d/dwell/stop \
  /missions3d/circle/stop
do
  agent_post "${stop_path}" "{}" >/dev/null \
    || die "POST ${stop_path} failed before mission start"
done

start_raw="$(curl -sS --max-time 180 \
  -H 'Content-Type: application/json' \
  -d "${MISSION_BODY}" \
  -w $'\n%{http_code}' \
  -X POST \
  "${AGENT_URL}${MISSION_START_PATH}")" || die "POST ${MISSION_START_PATH} failed"
start_code="${start_raw##*$'\n'}"
start_body="${start_raw%$'\n'*}"
[[ "${start_code}" == "200" ]] || die "POST ${MISSION_START_PATH} failed (${start_code}): ${start_body}"
wait_json_true \
  "${MISSION_STATUS_PATH}" \
  "running" \
  "${SVC_MISSION_TIMEOUT_S}" \
  "mission ${MISSION_NAME}"
record_state "mission" "ACTIVE"
record_state "mission_name" "${MISSION_NAME}"
log "Mission - ACTIVE (${MISSION_NAME})"
stage_pause
