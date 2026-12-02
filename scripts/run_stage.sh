#!/usr/bin/env bash
# Run the experimental robot, stage 1|2|3, on Gazebo Harmonic (Jazzy).
set -euo pipefail
SELF="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "$SELF/_env.sh"

STAGE="${1:-}"
shift || true
WORLD=default
GUI=true
RVIZ=true
HEADLESS_RENDER=false
while [[ $# -gt 0 ]]; do
  case "$1" in
    --world) WORLD="${2:?default|lab_arena|lab_arena_obstacles}"; shift ;;
    --world=*) WORLD="${1#--world=}" ;;
    --headless) GUI=false; RVIZ=false; HEADLESS_RENDER=true ;;
    --no-rviz) RVIZ=false ;;
    --no-teleop) ;;  # flag kept for parity with Noetic; Jazzy does not start teleop automatically
    *) echo "Unknown arg: $1" >&2; exit 2 ;;
  esac
  shift
done

if [[ ! "$STAGE" =~ ^[123]$ ]]; then
  echo "Usage: $0 <1|2|3> [--world default|lab_arena|lab_arena_obstacles] [--no-rviz] [--headless]" >&2
  exit 2
fi
case "$WORLD" in default|lab_arena|lab_arena_obstacles) ;; *) echo "invalid world: $WORLD" >&2; exit 2 ;; esac

EXTRA=()
if [[ "$WORLD" != default ]]; then
  PKG="$REPO_ROOT/src/robot_thi_nghiem_description"
  if [[ "$WORLD" == lab_arena_obstacles ]]; then ARENA="$PKG/config/arena_obstacles.yaml"; else ARENA="$PKG/config/arena.yaml"; fi
  eval "$(python3 - "$ARENA" <<'PY'
import sys, yaml
c = yaml.safe_load(open(sys.argv[1], encoding="utf-8"))
print(f"SX={c['spawn_x']}"); print(f"SY={c['spawn_y']}"); print(f"SYAW={c['spawn_yaw']}")
PY
)"
  EXTRA=("spawn_x:=${SX}" "spawn_y:=${SY}" "spawn_yaw:=${SYAW}")
fi

echo "Launching stage=$STAGE world=$WORLD gui=$GUI rviz=$RVIZ"
if [[ "$STAGE" != 1 ]]; then
  echo "Drive the robot (in another terminal):  ./scripts/run_teleop.sh"
fi
exec ros2 launch robot_thi_nghiem_description gazebo.launch.py \
  "stage:=${STAGE}" "world:=${WORLD}" "gui:=${GUI}" "use_rviz:=${RVIZ}" \
  "headless_rendering:=${HEADLESS_RENDER}" "${EXTRA[@]}"
