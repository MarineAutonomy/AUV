#!/usr/bin/env bash
# Service 6: perception / FrontScan keep-out safety (auv_safety → /guidance/safety_ok).
# Separate from nav integrity (/guidance/nav_ok). Prefer perception sensors ON first.
set -euo pipefail
# shellcheck source=../bin/_lib.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")/../bin" && pwd)/_lib.sh"

load_config
[[ "${SVC_PERCEPTION_SAFETY}" == "1" ]] || {
  log "Service perception_safety: skipped (left out of autonomy)"
  # Stop a leftover node so it cannot keep publishing a sticky false /guidance/safety_ok.
  agent_post "/safety/stop" "{}" >/dev/null || die "POST /safety/stop failed while skipping perception safety"
  record_state "perception_safety" "SKIPPED"
  log "Perception safety - SKIPPED (safety node stopped)"
  exit 0
}

require_state "perception_sensors" "ON"

clear_state "perception_safety"
log "=== Service: perception safety (FrontScan keep-out) ==="
agent_post "/safety/start" "{}" >/dev/null \
  || die "POST /safety/start failed"
wait_json_true \
  "/safety/status" \
  "safetyRunning" \
  "${SVC_PERCEPTION_SAFETY_TIMEOUT_S}" \
  "perception safety"
record_state "perception_safety" "OK"
log "Perception safety - OK (publishes /guidance/safety_ok)"
stage_pause
