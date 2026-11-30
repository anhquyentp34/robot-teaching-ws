#!/usr/bin/env bash
# Minimal headless stage checks (isolated ROS master).
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=/dev/null
source "$REPO_ROOT/env.sh"

STAGE="${1:?stage 1|2|3}"
# Force isolated master — env.sh/setup.bash may already set :11311.
CHECK_PORT=11322
export ROS_MASTER_URI="http://localhost:${CHECK_PORT}"
export ROS_HOSTNAME=localhost

LOGDIR=$(mktemp -d /tmp/rts_stageXXXX)
LAUNCH_LOG="$LOGDIR/launch.log"

cleanup() {
  # Kill launch tree
  if [[ -n "${LAUNCH_PID:-}" ]]; then
    kill "$LAUNCH_PID" 2>/dev/null || true
    wait "$LAUNCH_PID" 2>/dev/null || true
  fi
  killall -q gzserver gzclient rosmaster roscore || true
}
trap cleanup EXIT

echo "[check] stage=$STAGE master=$ROS_MASTER_URI"
roscore -p "$CHECK_PORT" >/dev/null 2>&1 &
sleep 2

"$REPO_ROOT/scripts/run_stage.sh" "$STAGE" --headless --no-teleop >"$LAUNCH_LOG" 2>&1 &
LAUNCH_PID=$!

# Wait for /clock (rostopic echo needs >1s under mesh-load; use timeout 5)
ok_clock=0
for i in $(seq 1 90); do
  if timeout 5 rostopic echo -n 1 /clock >/dev/null 2>&1; then
    ok_clock=1
    break
  fi
  sleep 1
done
if ((ok_clock)); then echo "[PASS] /clock"; else echo "[FAIL] /clock"; tail -40 "$LAUNCH_LOG" || true; exit 1; fi

has_topic() { rostopic list 2>/dev/null | grep -qx "$1"; }
wait_topic() {
  local t="$1" max="${2:-30}"
  local i
  for i in $(seq 1 "$max"); do
    if has_topic "$t"; then return 0; fi
    sleep 1
  done
  return 1
}

case "$STAGE" in
  1)
    # Give spawn a moment, then assert stage-1 has no drive/sensor topics.
    sleep 5
    for t in /cmd_vel /odom /scan; do
      if has_topic "$t"; then echo "[FAIL] stage1 should not have $t"; exit 1; else echo "[PASS] no $t"; fi
    done
    ;;
  2)
    wait_topic /odom 30 || { echo "[FAIL] no /odom"; exit 1; }
    echo "[PASS] /odom"
    # drive ~1 m
    timeout 5 rostopic pub -r 20 /cmd_vel geometry_msgs/Twist "linear: {x: 0.25}" >/dev/null 2>&1 || true
    sleep 0.5
    echo "[PASS] cmd_vel publish attempted (0.25 m/s ~4s)"
    ;;
  3)
    wait_topic /scan 45 || { echo "[FAIL] no /scan"; exit 1; }
    echo "[PASS] /scan"
    # ~10 Hz sample
    n=$(timeout 5 rostopic hz /scan 2>&1 | sed -n 's/.*average rate: \([0-9.]*\).*/\1/p' | head -1 || true)
    echo "[INFO] /scan hz≈${n:-unknown}"
    if rostopic list | grep -q camera; then echo "[PASS] camera topic present"; else echo "[WARN] no camera topic name matched"; fi
    ;;
esac

echo "[PASS] stage $STAGE headless checks done"
exit 0
