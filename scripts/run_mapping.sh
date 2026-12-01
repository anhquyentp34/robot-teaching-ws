#!/usr/bin/env bash
# Chạy gmapping khi stage 3 (+ lab_arena) đã lên.
# Mô hình bài học theo DiffBot (remobot/src/diffbot):
#   T1 = Gazebo + teleop, KHÔNG RViz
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

Theo DiffBot SLAM: một RViz mapping ở terminal 2; terminal 1 không mở RViz.

Terminal 1 — Gazebo + teleop (KHÔNG RViz):
  source env.sh && ./scripts/run_stage.sh 3 --world lab_arena --no-rviz

Terminal 2 — gmapping + RViz map (script này):
  source env.sh && ./scripts/run_mapping.sh

Lái robot quanh sân (WASD / mũi tên; focus terminal 1). Khi bản đồ ổn, terminal 3:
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
  echo "ROS master chưa chạy / không kết nối được. Chạy run_stage.sh trước." >&2
  exit 1
fi
if ! rostopic list | grep -qx /scan; then
  echo "Chưa có /scan. Cần stage 3, ví dụ:" >&2
  echo "  source env.sh && ./scripts/run_stage.sh 3 --world lab_arena --no-rviz" >&2
  exit 1
fi
if ! rostopic list | grep -qx /odom; then
  echo "Chưa có /odom — cần stage 2 hoặc 3." >&2
  exit 1
fi

if [[ "$USE_RVIZ" == true ]] && pgrep -x rviz >/dev/null 2>&1; then
  echo "Cảnh báo: đã có RViz (thường do terminal 1 quên --no-rviz)." >&2
  echo "  Tắt RViz stage hoặc restart T1 với --no-rviz, rồi chạy lại script này." >&2
  echo "  Vẫn mở mapping.rviz để xem /map (có thể có 2 cửa sổ)." >&2
fi

echo "gmapping + RViz mapping (use_rviz=$USE_RVIZ). Lái robot, rồi lưu:"
echo "  mkdir -p maps && rosrun map_server map_saver -f maps/lab_arena"

exec roslaunch robot_thi_nghiem_description mapping.launch "use_rviz:=${USE_RVIZ}"
