#!/usr/bin/env bash
# One command: Gazebo lab_arena stage 3 + Nav2 (GT map) + RViz. Ctrl+C stops everything.
set -euo pipefail
SELF="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "$SELF/_env.sh"
WORLD="${1:-lab_arena}"
CONTROLLER="${2:-rpp}"

cleanup() { kill 0 2>/dev/null || true; }
trap cleanup EXIT INT TERM

echo "[1/2] Gazebo stage 3 world=$WORLD (no RViz) ..."
"$SELF/run_stage.sh" 3 --world "$WORLD" --no-rviz &
echo "      waiting 25 s for gz + spawn ..."
sleep 25
echo "[2/2] Nav2 controller=$CONTROLLER + RViz (use 2D Goal Pose to set the goal) ..."
"$SELF/run_navigation.sh" --controller "$CONTROLLER" &
wait
