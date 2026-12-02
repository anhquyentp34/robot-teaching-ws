#!/usr/bin/env bash
# One command: Gazebo lab_arena stage 3 + AMCL + A*/TEB + RViz (2D Nav Goal).
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

ODOM_SOURCE=plugin
while [[ $# -gt 0 ]]; do
  case "$1" in
    --odom-source)
      ODOM_SOURCE="${2:?plugin|encoder}"
      shift
      ;;
    --odom-source=*) ODOM_SOURCE="${1#--odom-source=}" ;;
    -h|--help)
      echo "Usage: $0 [--odom-source plugin|encoder]"
      exit 0
      ;;
    *) echo "Unknown: $1" >&2; exit 2 ;;
  esac
  shift
done

if [[ -f "$REPO_ROOT/env.sh" ]]; then
  # shellcheck source=/dev/null
  source "$REPO_ROOT/env.sh"
else
  echo "env.sh missing — run ./scripts/setup_noetic.sh first." >&2
  exit 1
fi

export GAZEBO_MODEL_DATABASE_URI="${GAZEBO_MODEL_DATABASE_URI:-}"

PKG="$REPO_ROOT/src/robot_thi_nghiem_description"
MAP_FILE="$PKG/maps/lab_arena_gt.yaml"
WORLD_FILE="$PKG/worlds/lab_arena.world"

[[ -f "$PKG/urdf/robot_thi_nghiem_gazebo_stage3.urdf" ]] || {
  echo "Stage 3 URDF missing — run ./scripts/setup_noetic.sh" >&2
  exit 1
}
if [[ "$ODOM_SOURCE" == "encoder" && ! -f "$PKG/urdf/robot_thi_nghiem_gazebo_stage3_encoder.sdf" ]]; then
  python3 "$PKG/scripts/build_gazebo_urdf.py" --stage 3 --publish-odom-tf false
fi
[[ -f "$WORLD_FILE" ]] || python3 "$PKG/scripts/build_world.py"
[[ -f "$MAP_FILE" ]] || python3 "$PKG/scripts/build_arena_map.py" --out "$PKG/maps/lab_arena_gt"

eval "$(python3 - "$PKG/config/arena.yaml" <<'PY'
import sys, yaml
cfg = yaml.safe_load(open(sys.argv[1], encoding="utf-8"))
print(f"SX={cfg['spawn_x']}"); print(f"SY={cfg['spawn_y']}"); print(f"SYAW={cfg['spawn_yaw']}")
PY
)"

cleanup() {
  if [[ -n "${NAV_PID:-}" ]]; then kill "$NAV_PID" 2>/dev/null || true; fi
  if [[ -n "${GZ_PID:-}" ]]; then kill "$GZ_PID" 2>/dev/null || true; fi
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "[1/2] Gazebo stage3 world=lab_arena odom_source=$ODOM_SOURCE ..."
roslaunch robot_thi_nghiem_description gazebo.launch \
  stage:=3 world:=lab_arena \
  "odom_source:=${ODOM_SOURCE}" \
  gui:=true use_rviz:=false start_teleop:=false \
  "spawn_x:=${SX}" "spawn_y:=${SY}" "spawn_yaw:=${SYAW}" &
GZ_PID=$!

ok=0
for _ in $(seq 1 120); do
  if rostopic list 2>/dev/null | grep -qx /scan && rostopic list 2>/dev/null | grep -qx /odom; then
    ok=1; break
  fi
  sleep 1
done
((ok)) || { echo "Timed out waiting for /scan /odom"; exit 1; }

echo "[2/2] AMCL + A*+DWA (smooth) + RViz. For TEB, add local_planner:=teb."
roslaunch robot_thi_nghiem_description navigation.launch \
  "map_file:=${MAP_FILE}" \
  use_rviz:=true \
  "odom_source:=${ODOM_SOURCE}" \
  local_planner:=dwa \
  "initial_pose_x:=${SX}" "initial_pose_y:=${SY}" "initial_pose_a:=${SYAW}" &
NAV_PID=$!

wait "$GZ_PID" "$NAV_PID" || true
