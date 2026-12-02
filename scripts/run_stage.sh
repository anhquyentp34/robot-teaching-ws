#!/usr/bin/env bash
# Launch experimental robot stage 1|2|3.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

STAGE="${1:-}"
shift || true
HEADLESS=0
NO_TELEOP=0
NO_RVIZ=0
USE_REALSENSE=0
WORLD="default"
while [[ $# -gt 0 ]]; do
  case "$1" in
    --headless) HEADLESS=1 ;;
    --no-teleop) NO_TELEOP=1 ;;
    --no-rviz) NO_RVIZ=1 ;;
    --use-realsense) USE_REALSENSE=1 ;;
    --world)
      WORLD="${2:?--world needs default|lab_arena|lab_arena_obstacles}"
      shift
      ;;
    --world=*)
      WORLD="${1#--world=}"
      ;;
    *) echo "Unknown arg: $1" >&2; exit 2 ;;
  esac
  shift
done

if [[ ! "$STAGE" =~ ^[123]$ ]]; then
  echo "Usage: $0 <1|2|3> [--headless] [--no-teleop] [--no-rviz] [--use-realsense] [--world default|lab_arena|lab_arena_obstacles]" >&2
  exit 2
fi
if ((USE_REALSENSE)) && [[ "$STAGE" != "3" ]]; then
  echo "--use-realsense can only be used with stage 3" >&2
  exit 2
fi
if [[ "$WORLD" != "default" && "$WORLD" != "lab_arena" && "$WORLD" != "lab_arena_obstacles" ]]; then
  echo "world must be default|lab_arena|lab_arena_obstacles (got: $WORLD)" >&2
  exit 2
fi

if [[ -z "${ROS_PACKAGE_PATH:-}" ]] || ! echo "$ROS_PACKAGE_PATH" | grep -q "$REPO_ROOT/src"; then
  if [[ -f "$REPO_ROOT/env.sh" ]]; then
    echo "Sourcing env.sh ..."
    # shellcheck source=/dev/null
    source "$REPO_ROOT/env.sh"
  else
    echo "env.sh missing. Run ./scripts/setup_noetic.sh first, then: source env.sh" >&2
    exit 1
  fi
fi

MODEL_SUFFIX=""
if ((USE_REALSENSE)); then
  MODEL_SUFFIX="_realsense"
fi
URDF="$REPO_ROOT/src/robot_thi_nghiem_description/urdf/robot_thi_nghiem_gazebo_stage${STAGE}${MODEL_SUFFIX}.urdf"
SDF="$REPO_ROOT/src/robot_thi_nghiem_description/urdf/robot_thi_nghiem_gazebo_stage${STAGE}${MODEL_SUFFIX}.sdf"
if [[ ! -f "$URDF" || ! -f "$SDF" ]]; then
  if ((USE_REALSENSE)); then
    echo "Missing stage3_realsense model. Run:" >&2
    echo "  python3 src/robot_thi_nghiem_description/scripts/build_gazebo_urdf.py --all" >&2
  else
    echo "Generated URDF/SDF missing for stage $STAGE. Run ./scripts/setup_noetic.sh" >&2
  fi
  exit 1
fi

BUILD_WORLD_PY="$REPO_ROOT/src/robot_thi_nghiem_description/scripts/build_world.py"
PKG_DESC="$REPO_ROOT/src/robot_thi_nghiem_description"
if [[ "$WORLD" == "lab_arena" ]]; then
  WORLD_FILE="$PKG_DESC/worlds/lab_arena.world"
  if [[ ! -f "$WORLD_FILE" ]]; then
    echo "lab_arena.world missing — generating via build_world.py ..."
    python3 "$BUILD_WORLD_PY"
  fi
elif [[ "$WORLD" == "lab_arena_obstacles" ]]; then
  WORLD_FILE="$PKG_DESC/worlds/lab_arena_obstacles.world"
  if [[ ! -f "$WORLD_FILE" ]]; then
    echo "lab_arena_obstacles.world missing — generating ..."
    python3 "$BUILD_WORLD_PY" \
      --yaml "$PKG_DESC/config/arena_obstacles.yaml" \
      --out "$WORLD_FILE"
  fi
fi

GUI=true
USE_RVIZ=true
START_TELEOP=true
if ((HEADLESS)); then
  GUI=false
  USE_RVIZ=false
fi
if ((NO_RVIZ)); then
  USE_RVIZ=false
fi
if ((NO_TELEOP)) || [[ "$STAGE" == "1" ]]; then
  # Stage 1 has no /cmd_vel; default teleop off.
  START_TELEOP=false
fi
if [[ "$STAGE" == "1" ]]; then
  START_TELEOP=false
fi

LAUNCH_EXTRA=()
if [[ "$WORLD" == "lab_arena" || "$WORLD" == "lab_arena_obstacles" ]]; then
  # Read the spawn pose from the matching yaml (source of truth).
  if [[ "$WORLD" == "lab_arena_obstacles" ]]; then
    ARENA_YAML="$PKG_DESC/config/arena_obstacles.yaml"
  else
    ARENA_YAML="$PKG_DESC/config/arena.yaml"
  fi
  eval "$(python3 - "$ARENA_YAML" <<'PY'
import sys, yaml
cfg = yaml.safe_load(open(sys.argv[1], encoding="utf-8"))
print(f"SPAWN_X={cfg['spawn_x']}")
print(f"SPAWN_Y={cfg['spawn_y']}")
print(f"SPAWN_YAW={cfg['spawn_yaw']}")
PY
)"
  LAUNCH_EXTRA+=("spawn_x:=${SPAWN_X}" "spawn_y:=${SPAWN_Y}" "spawn_yaw:=${SPAWN_YAW}")
fi

USE_RS_ARG=false
if ((USE_REALSENSE)); then
  USE_RS_ARG=true
fi

echo "Launching stage=$STAGE world=$WORLD gui=$GUI rviz=$USE_RVIZ teleop=$START_TELEOP use_realsense=$USE_RS_ARG"
echo "Note: in Gazebo GUI, Space = pause (sim clock stops → RViz may look frozen)."
echo "Motion demo (after spawn): rosrun robot_thi_nghiem_description demo_motion_script.py"
echo "Or: ./scripts/run_demo.sh"
if ((USE_REALSENSE)); then
  echo "RealSense: real USB driver (realsense2_camera). D436 needs librealsense ≥ 2.57.7."
fi

exec roslaunch robot_thi_nghiem_description gazebo.launch \
  "stage:=${STAGE}" \
  "world:=${WORLD}" \
  "gui:=${GUI}" \
  "use_rviz:=${USE_RVIZ}" \
  "start_teleop:=${START_TELEOP}" \
  "use_realsense:=${USE_RS_ARG}" \
  "${LAUNCH_EXTRA[@]}"
