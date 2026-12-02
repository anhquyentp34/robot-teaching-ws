#!/usr/bin/env bash
# AMCL + move_base (A* + TEB). Requires stage 3; turn gmapping off.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

USE_RVIZ=true
ODOM_SOURCE=plugin
LOCAL_PLANNER=dwa
MAP_FILE="$REPO_ROOT/src/robot_thi_nghiem_description/maps/lab_arena_gt.yaml"
INIT_X=1.0
INIT_Y=1.325
INIT_A=0.0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --no-rviz) USE_RVIZ=false ;;
    --odom-source)
      ODOM_SOURCE="${2:?plugin|encoder}"
      shift
      ;;
    --odom-source=*) ODOM_SOURCE="${1#--odom-source=}" ;;
    --local-planner)
      LOCAL_PLANNER="${2:?dwa|teb}"
      shift
      ;;
    --local-planner=*) LOCAL_PLANNER="${1#--local-planner=}" ;;
    --map)
      MAP_FILE="${2:?}"
      shift
      ;;
    --map=*) MAP_FILE="${1#--map=}" ;;
    -h|--help)
      cat <<'EOF'
Usage: ./scripts/run_navigation.sh [--no-rviz] [--map PATH] [--odom-source plugin|encoder] [--local-planner dwa|teb]

Exercise 5 (gmapping map) — turn off gmapping and teleop:
  source env.sh && ./scripts/run_stage.sh 3 --world lab_arena --no-rviz --no-teleop
  source env.sh && ./scripts/run_navigation.sh --map maps/lab_arena.yaml
  # TEB: add --local-planner teb

Default GT map (DWA):
  source env.sh && ./scripts/run_navigation.sh

2D Nav Goal in RViz (Fixed Frame=map). AMCL is always on.
EOF
      exit 0
      ;;
    *) echo "Unknown arg: $1" >&2; exit 2 ;;
  esac
  shift
done

if [[ "$ODOM_SOURCE" != "plugin" && "$ODOM_SOURCE" != "encoder" ]]; then
  echo "odom-source must be plugin|encoder" >&2
  exit 2
fi
if [[ "$LOCAL_PLANNER" != "dwa" && "$LOCAL_PLANNER" != "teb" ]]; then
  echo "local-planner must be dwa|teb" >&2
  exit 2
fi

if [[ -z "${ROS_PACKAGE_PATH:-}" ]] || ! echo "$ROS_PACKAGE_PATH" | grep -q "$REPO_ROOT/src"; then
  if [[ -f "$REPO_ROOT/env.sh" ]]; then
    # shellcheck source=/dev/null
    source "$REPO_ROOT/env.sh"
  else
    echo "env.sh missing" >&2
    exit 1
  fi
fi

ARENA_YAML="$REPO_ROOT/src/robot_thi_nghiem_description/config/arena.yaml"
if [[ -f "$ARENA_YAML" ]]; then
  eval "$(python3 - "$ARENA_YAML" <<'PY'
import sys, yaml
cfg = yaml.safe_load(open(sys.argv[1], encoding="utf-8"))
print(f"INIT_X={cfg['spawn_x']}")
print(f"INIT_Y={cfg['spawn_y']}")
print(f"INIT_A={cfg['spawn_yaw']}")
PY
)"
fi

[[ -f "$MAP_FILE" ]] || { echo "Map missing: $MAP_FILE" >&2; exit 1; }
MAP_DIR="$(cd "$(dirname "$MAP_FILE")" && pwd)"
MAP_FILE="$MAP_DIR/$(basename "$MAP_FILE")"

if ! rostopic list >/dev/null 2>&1; then
  echo "ROS master is not running. Start run_stage / run_lab_nav first." >&2
  exit 1
fi
for t in /scan /odom; do
  rostopic list | grep -qx "$t" || { echo "Missing $t (stage 3 required)" >&2; exit 1; }
done

if rosnode list 2>/dev/null | grep -q slam_gmapping; then
  echo "slam_gmapping is running — stop mapping, then re-run navigation." >&2
  exit 1
fi
if rosnode list 2>/dev/null | grep -q robot_keyboard_teleop; then
  echo "Warning: robot_keyboard_teleop is running — it will override move_base's /cmd_vel." >&2
  echo "  Restart the stage with --no-teleop, or: rosnode kill /robot_keyboard_teleop" >&2
fi
echo "navigation AMCL: map=$MAP_FILE init=($INIT_X,$INIT_Y,$INIT_A) odom=$ODOM_SOURCE planner=$LOCAL_PLANNER rviz=$USE_RVIZ"

exec roslaunch robot_thi_nghiem_description navigation.launch \
  "map_file:=${MAP_FILE}" \
  "use_rviz:=${USE_RVIZ}" \
  "odom_source:=${ODOM_SOURCE}" \
  "local_planner:=${LOCAL_PLANNER}" \
  "initial_pose_x:=${INIT_X}" \
  "initial_pose_y:=${INIT_Y}" \
  "initial_pose_a:=${INIT_A}"
