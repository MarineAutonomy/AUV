#!/usr/bin/env bash
# Poll vehicle-agent /health until ready (or timeout).
set -euo pipefail
# shellcheck source=./_lib.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/_lib.sh"

load_config
ensure_compose_up

timeout_s="${WAIT_AGENT_TIMEOUT_S:-180}"
deadline=$((SECONDS + timeout_s))
log "Waiting for agent at ${AGENT_URL}/health (timeout ${timeout_s}s)"

while (( SECONDS < deadline )); do
  if curl -fsS --max-time 3 "${AGENT_URL}/health" >/dev/null 2>&1; then
    log "Agent healthy"
    exit 0
  fi
  # One compose nudge mid-wait if still cold.
  if (( SECONDS > 30 )); then
    ensure_compose_up || true
  fi
  sleep 2
done

die "Agent not healthy after ${timeout_s}s (${AGENT_URL}/health)"
