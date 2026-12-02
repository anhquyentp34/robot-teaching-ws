#!/usr/bin/env bash
# Run gmapping once stage 3 (+ lab_arena) is up.
# Lesson layout follows DiffBot (remobot/src/diffbot):
#   T1 = Gazebo + teleop, NO RViz
#   T2 = gmapping + RViz mapping (Fixed Frame=map, Map=/map)
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

USE_RVIZ=true
while [[ $# -gt 0 ]]; do
  case "$1" in
    --no-rviz) USE_RVIZ=false ;;
    -h|--help)
      cat <<'EOF'
Usage: ./scripts/run_mapping.sh [--no-rviz]

Following DiffBot SLAM: a single mapping RViz in terminal 2; terminal 1 does not open RViz.

Terminal 1 — Gazebo + teleop (NO RViz):
  source env.sh && ./scripts/run_stage.sh 3 --world lab_arena --no-rviz

Terminal 2 — gmapping + map RViz (this script):
  source env.sh && ./scripts/run_mapping.sh

Drive the robot around the arena (WASD / arrow keys; focus terminal 1). When the map looks good, in terminal 3:
  mkdir -p maps
  rosrun map_server map_saver -f maps/lab_arena
EOF
      exit 0
      ;;
    *) echo "Unknown arg: $1" >&2; exit 2 ;;
  esac
  shift
done

if [[ -z "${ROS_PACKAGE_PATH:-}" ]] || ! echo "$ROS_PACKAGE_PATH" | grep -q "$REPO_ROOT/src"; then
  if [[ -f "$REPO_ROOT/env.sh" ]]; then
    # shellcheck source=/dev/null
    source "$REPO_ROOT/env.sh"
  else
    echo "env.sh missing. Run ./scripts/setup_noetic.sh && source env.sh" >&2
    exit 1
  fi
fi

if ! command -v rostopic >/dev/null || ! rostopic list >/dev/null 2>&1; then
  echo "ROS master is not running / unreachable. Run run_stage.sh first." >&2
  exit 1
fi
if ! rostopic list | grep -qx /scan; then
  echo "No /scan yet. Stage 3 is required, e.g.:" >&2
  echo "  source env.sh && ./scripts/run_stage.sh 3 --world lab_arena --no-rviz" >&2
  exit 1
fi
if ! rostopic list | grep -qx /odom; then
  echo "No /odom yet — stage 2 or 3 is required." >&2
  exit 1
fi

if [[ "$USE_RVIZ" == true ]] && pgrep -x rviz >/dev/null 2>&1; then
  echo "Warning: RViz is already running (usually because terminal 1 was started without --no-rviz)." >&2
  echo "  Close the stage RViz or restart T1 with --no-rviz, then re-run this script." >&2
  echo "  Still opening mapping.rviz to view /map (there may be 2 windows)." >&2
fi

echo "gmapping + RViz mapping (use_rviz=$USE_RVIZ). Drive the robot, then save:"
echo "  mkdir -p maps && rosrun map_server map_saver -f maps/lab_arena"

exec roslaunch robot_thi_nghiem_description mapping.launch "use_rviz:=${USE_RVIZ}"
