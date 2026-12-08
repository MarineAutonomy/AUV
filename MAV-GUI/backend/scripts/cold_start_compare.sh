#!/usr/bin/env bash
set -euo pipefail
HOST=192.168.194.10
PASS=password
AGENT=http://$HOST:9123
SSH=(sshpass -p "$PASS" ssh -o StrictHostKeyChecking=no timi@$HOST)
B64=$(base64 -w0 /home/aatmaj/AUV/MAV-GUI/backend/scripts/mav_sensor_agent.py)

echo "=== deploy agent ==="
"${SSH[@]}" "docker exec -u mavlab auv bash -lc 'pkill -f mav_sensor_agent.py >/dev/null 2>&1 || true; pkill -u mavlab -9 -f sbg >/dev/null 2>&1 || true'"
sleep 1
"${SSH[@]}" "docker exec -u mavlab auv bash -lc 'echo $B64 | base64 -d > /tmp/mav_sensor_agent.py'"
"${SSH[@]}" "docker exec -d -u mavlab auv bash -lc 'python3 /tmp/mav_sensor_agent.py > /tmp/mav_sensor_agent.log 2>&1'"

for i in $(seq 1 40); do
  curl -sf "$AGENT/health" >/dev/null && echo "agent healthy" && break
  sleep 0.25
done

force_stop() {
  "${SSH[@]}" "docker exec -u mavlab auv bash -lc 'pkill -u mavlab -9 -f sbg >/dev/null 2>&1 || true'"
  sleep 1.5
}

echo "=== AGENT cold On→green ==="
force_stop
echo "pre: $(curl -s "$AGENT/sensors/status/sbg")"
t0=$(date +%s%3N)
curl -s -X POST "$AGENT/sensors/start/sbg"; echo
for i in $(seq 1 50); do
  st=$(curl -s "$AGENT/sensors/status/sbg")
  echo "  poll $i $st"
  if echo "$st" | grep -q '"running": true'; then
    echo "AGENT On→green $(( $(date +%s%3N) - t0 ))ms"
    break
  fi
  sleep 0.25
done

echo "=== SSH cold On→green (new ssh each probe — worst case) ==="
force_stop
t0=$(date +%s%3N)
"${SSH[@]}" "docker exec -d -u mavlab auv bash -ic 'ros2 launch sbg_driver sbg_device_launch.py'"
echo "start issued $(( $(date +%s%3N) - t0 ))ms"
for i in $(seq 1 50); do
  st=$("${SSH[@]}" "docker exec -u mavlab auv bash -lc 'pgrep -u mavlab -af sbg 2>/dev/null | grep -vE \"pgrep|bash\" | grep -q . && echo running || echo stopped'")
  echo "  poll $i $st"
  if [ "$st" = "running" ]; then
    echo "SSH On→green $(( $(date +%s%3N) - t0 ))ms"
    break
  fi
  sleep 0.25
done

echo "=== cleanup ==="
force_stop
"${SSH[@]}" "docker exec -u mavlab auv bash -lc 'pkill -f mav_sensor_agent.py >/dev/null 2>&1 || true'"
echo DONE
