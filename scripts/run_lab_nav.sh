#!/usr/bin/env bash
# Một lệnh: Gazebo lab_arena stage 3 + Nav2 (map GT) + RViz. Ctrl+C tắt hết.
set -euo pipefail
SELF="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "$SELF/_env.sh"
WORLD="${1:-lab_arena}"
CONTROLLER="${2:-rpp}"

cleanup() { kill 0 2>/dev/null || true; }
trap cleanup EXIT INT TERM

echo "[1/2] Gazebo stage 3 world=$WORLD (không RViz) ..."
"$SELF/run_stage.sh" 3 --world "$WORLD" --no-rviz &
echo "      chờ 25 s cho gz + spawn ..."
sleep 25
echo "[2/2] Nav2 controller=$CONTROLLER + RViz (2D Goal Pose để đặt đích) ..."
"$SELF/run_navigation.sh" --controller "$CONTROLLER" &
wait
