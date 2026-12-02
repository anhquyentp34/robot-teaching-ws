#!/usr/bin/env bash
# slam_toolbox + RViz2 mapping (bài 4). Gazebo (stage 3, lab_arena) phải đang chạy.
#   T1: ./scripts/run_stage.sh 3 --world lab_arena --no-rviz
#   T2: ./scripts/run_mapping.sh        (script này)
#   T3: ./scripts/run_teleop.sh         (lái robot quanh sân)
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
      echo "Lưu map khi ổn:  mkdir -p maps && ros2 run nav2_map_server map_saver_cli -f maps/lab_arena"
      exit 0 ;;
    *) echo "Unknown arg: $a" >&2; exit 2 ;;
  esac
done

if ! ros2 topic list 2>/dev/null | grep -qx /scan; then
  echo "Chưa có /scan. Chạy trước: ./scripts/run_stage.sh 3 --world lab_arena --no-rviz" >&2
  exit 1
fi
if pgrep -x rviz2 >/dev/null 2>&1; then
  echo "Cảnh báo: đã có RViz2 (T1 quên --no-rviz?). Vẫn mở mapping.rviz." >&2
fi
echo "slam_toolbox + RViz mapping. Lưu map:"
echo "  mkdir -p maps && ros2 run nav2_map_server map_saver_cli -f maps/lab_arena"
exec ros2 launch robot_thi_nghiem_description mapping.launch.py "use_rviz:=${RVIZ}"
