#!/usr/bin/env bash
# Launch experimental robot stage 1|2|3.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

STAGE="${1:-}"
shift || true
HEADLESS=0
NO_TELEOP=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --headless) HEADLESS=1 ;;
    --no-teleop) NO_TELEOP=1 ;;
    *) echo "Unknown arg: $1" >&2; exit 2 ;;
  esac
  shift
done

if [[ ! "$STAGE" =~ ^[123]$ ]]; then
  echo "Usage: $0 <1|2|3> [--headless] [--no-teleop]" >&2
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

URDF="$REPO_ROOT/src/robot_thi_nghiem_description/urdf/robot_thi_nghiem_gazebo_stage${STAGE}.urdf"
SDF="$REPO_ROOT/src/robot_thi_nghiem_description/urdf/robot_thi_nghiem_gazebo_stage${STAGE}.sdf"
if [[ ! -f "$URDF" || ! -f "$SDF" ]]; then
  echo "Generated URDF/SDF missing for stage $STAGE. Run ./scripts/setup_noetic.sh" >&2
  exit 1
fi

GUI=true
USE_RVIZ=true
START_TELEOP=true
if ((HEADLESS)); then
  GUI=false
  USE_RVIZ=false
fi
if ((NO_TELEOP)) || [[ "$STAGE" == "1" ]]; then
  # Stage 1 has no /cmd_vel; default teleop off.
  START_TELEOP=false
fi
if [[ "$STAGE" == "1" ]]; then
  START_TELEOP=false
fi

echo "Launching stage=$STAGE gui=$GUI rviz=$USE_RVIZ teleop=$START_TELEOP"
echo "Note: in Gazebo GUI, Space = pause (sim clock stops → RViz may look frozen)."
echo "Motion demo (after spawn): rosrun robot_thi_nghiem_description demo_motion_script.py"
echo "Or: ./scripts/run_demo.sh"

exec roslaunch robot_thi_nghiem_description gazebo.launch \
  "stage:=${STAGE}" \
  "gui:=${GUI}" \
  "use_rviz:=${USE_RVIZ}" \
  "start_teleop:=${START_TELEOP}"
