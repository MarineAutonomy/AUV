#!/usr/bin/env bash
# Service 3: navigation package — only after Navigation sensors - ON.
set -euo pipefail
# shellcheck source=../bin/_lib.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")/../bin" && pwd)/_lib.sh"

load_config
[[ "${SVC_NAVIGATION}" == "1" ]] || { log "Service navigation: skipped"; clear_state "navigation"; exit 0; }

require_state "nav_sensors" "ON"

clear_state "navigation"
log "=== Service: navigation package ==="
agent_post "/nav/start" '{"mode":"live"}' >/dev/null \
  || die "POST /nav/start failed"
wait_json_true "/nav/status" "navigationRunning" "${SVC_NAVIGATION_TIMEOUT_S}" "navigation package"
record_state "navigation" "ACTIVE"
log "Navigation - ACTIVE"
stage_pause
