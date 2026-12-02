#!/usr/bin/env bash
# slam_toolbox + RViz2 mapping (lab 4). Gazebo (stage 3, lab_arena) must already be running.
#   T1: ./scripts/run_stage.sh 3 --world lab_arena --no-rviz
#   T2: ./scripts/run_mapping.sh        (this script)
#   T3: ./scripts/run_teleop.sh         (drive the robot around the arena)
set -euo pipefail
SELF="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "$SELF/_env.sh"

RVIZ=true
for a in "$@"; do
  case "$a" in
    --no-rviz) RVIZ=false ;;
    -h|--help)
      sed -n '2,6p' "$0"
      echo "Save the map when it looks good:  mkdir -p maps && ros2 run nav2_map_server map_saver_cli -f maps/lab_arena"
      exit 0 ;;
    *) echo "Unknown arg: $a" >&2; exit 2 ;;
  esac
done

if ! ros2 topic list 2>/dev/null | grep -qx /scan; then
  echo "No /scan yet. Run first: ./scripts/run_stage.sh 3 --world lab_arena --no-rviz" >&2
  exit 1
fi
if pgrep -x rviz2 >/dev/null 2>&1; then
  echo "Warning: RViz2 is already running (did T1 forget --no-rviz?). Opening mapping.rviz anyway." >&2
fi
echo "slam_toolbox + RViz mapping. Save the map:"
echo "  mkdir -p maps && ros2 run nav2_map_server map_saver_cli -f maps/lab_arena"
exec ros2 launch robot_thi_nghiem_description mapping.launch.py "use_rviz:=${RVIZ}"
