#!/usr/bin/env bash
# Nav2: map_server + AMCL + NavFn A* + RPP/DWB (bài 5). Cần Gazebo stage 3 đang chạy; TẮT slam_toolbox.
#   T1: ./scripts/run_stage.sh 3 --world lab_arena --no-rviz        (hoặc lab_arena_obstacles)
#   T2: ./scripts/run_navigation.sh --map maps/lab_arena.yaml       (script này)
# Trong RViz: nút "2D Goal Pose" để đặt đích. KHÔNG chạy run_teleop.sh cùng lúc.
set -euo pipefail
SELF="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "$SELF/_env.sh"

RVIZ=true
CONTROLLER=rpp
MAP=""
INIT=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --no-rviz) RVIZ=false ;;
    --map) MAP="${2:?}"; shift ;;
    --map=*) MAP="${1#--map=}" ;;
    --controller|--local-planner) CONTROLLER="${2:?rpp|dwb}"; shift ;;
    --controller=*|--local-planner=*) CONTROLLER="${1#*=}" ;;
    --initial-pose) INIT=("initial_pose_x:=${2:?x}" "initial_pose_y:=${3:?y}" "initial_pose_yaw:=${4:?yaw}"); shift 3 ;;
    -h|--help)
      sed -n '2,6p' "$0"
      echo "Tuỳ chọn: --map FILE.yaml  --controller rpp|dwb  --initial-pose X Y YAW  --no-rviz"
      echo "  rpp (mặc định) thay TEB; dwb thử nghiệm. --local-planner teb của Noetic -> rpp"
      exit 0 ;;
    *) echo "Unknown arg: $1" >&2; exit 2 ;;
  esac
  shift
done
[[ "$CONTROLLER" == teb ]] && CONTROLLER=rpp
[[ "$CONTROLLER" == dwa ]] && CONTROLLER=dwb
[[ "$CONTROLLER" == dwb || "$CONTROLLER" == rpp ]] || { echo "controller phải là rpp|dwb" >&2; exit 2; }

if ! ros2 topic list 2>/dev/null | grep -qx /scan; then
  echo "Chưa có /scan. Chạy trước: ./scripts/run_stage.sh 3 --world lab_arena --no-rviz" >&2
  exit 1
fi
if ros2 node list 2>/dev/null | grep -q slam_toolbox; then
  echo "Đang chạy slam_toolbox — tắt mapping rồi chạy lại navigation (xung đột TF map->odom)." >&2
  exit 1
fi
if ros2 node list 2>/dev/null | grep -q teleop_twist_keyboard; then
  echo "Cảnh báo: teleop_twist_keyboard đang chạy — nó sẽ đè /cmd_vel của Nav2. Tắt nó đi." >&2
fi

ARGS=("use_rviz:=${RVIZ}" "controller:=${CONTROLLER}")
[[ -n "$MAP" ]] && ARGS+=("map:=$(realpath "$MAP")")
echo "Nav2: map=${MAP:-<lab_arena_gt trong package>} controller=$CONTROLLER rviz=$RVIZ"
exec ros2 launch robot_thi_nghiem_description navigation.launch.py "${ARGS[@]}" "${INIT[@]}"
