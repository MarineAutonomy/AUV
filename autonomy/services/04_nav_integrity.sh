#!/usr/bin/env bash
# Service 4: navigation integrity — process up AND nav_ok true.
# Requires navigation=ACTIVE. Fail-closed: wait for filter_ready + healthy odom
# (/guidance/nav_ok) before recording OK. (Nav start also co-starts the watcher.)
set -euo pipefail
# shellcheck source=../bin/_lib.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")/../bin" && pwd)/_lib.sh"

load_config
[[ "${SVC_NAV_INTEGRITY}" == "1" ]] || {
  log "Service nav_integrity: skipped"
  clear_state "nav_integrity"
  exit 0
}

require_state "navigation" "ACTIVE"

clear_state "nav_integrity"
log "=== Service: nav integrity (fail-closed until nav_ok) ==="

# Idempotent if /nav/start already co-started the watchdog.
agent_post "/nav_integrity/start" "{}" >/dev/null \
  || die "POST /nav_integrity/start failed"

wait_json_true \
  "/nav_integrity/status" \
  "navIntegrityRunning" \
  30 \
  "nav integrity process"

# Filter stages (DVL lock, DR handshake, depth seed) + kinematic health.
wait_nav_ok "${SVC_NAV_INTEGRITY_TIMEOUT_S}"

record_state "nav_integrity" "OK"
log "Nav integrity - OK (/guidance/nav_ok true; filter ready + odom healthy)"
stage_pause
