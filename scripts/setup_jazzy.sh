#!/usr/bin/env bash
# Cài gói + build workspace trên Ubuntu 24.04 + ROS 2 Jazzy (chạy một lần).
#
#   git clone -b jazzy https://github.com/anhquyentp34/robot-teaching-ws.git
#   cd robot-teaching-ws && ./scripts/setup_jazzy.sh
#
# Tuỳ chọn:  --skip-apt   bỏ qua bước apt (đã cài)
#            --regen      sinh lại URDF stage + world từ CAD / arena.yaml
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

SKIP_APT=0
REGEN=0
for a in "$@"; do
  case "$a" in
    --skip-apt) SKIP_APT=1 ;;
    --regen) REGEN=1 ;;
    -h|--help) sed -n '2,10p' "$0"; exit 0 ;;
    *) echo "Unknown arg: $a" >&2; exit 2 ;;
  esac
done

. /etc/os-release
if [[ "${VERSION_ID:-}" != "24.04" ]]; then
  echo "Cảnh báo: nhánh jazzy dành cho Ubuntu 24.04 (máy này: ${PRETTY_NAME:-?})." >&2
  echo "  Ubuntu 20.04 dùng nhánh 'noetic'. Tiếp tục sau 5 giây (Ctrl+C để dừng)..." >&2
  sleep 5
fi

if ((!SKIP_APT)); then
  if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo "Chưa cài ROS 2 Jazzy. Làm theo https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html" >&2
    echo "(thêm apt source ROS 2) rồi chạy lại script này." >&2
    exit 1
  fi
  PKGS=$(grep -v '^\s*#' "$REPO_ROOT/scripts/apt_packages_jazzy.txt" | grep -v '^\s*$' | tr '\n' ' ')
  echo "[1/4] apt install: $PKGS"
  sudo apt-get update
  # shellcheck disable=SC2086
  sudo apt-get install -y $PKGS
fi

echo "[2/4] Git LFS (mesh STL) ..."
git lfs install --local >/dev/null 2>&1 || true
git lfs pull || echo "(bỏ qua lfs pull — không phải git clone hoặc không có mạng)"
if head -c 20 src/robot_thi_nghiem_description/meshes/base_link_000.stl | grep -q "version https://git-lfs"; then
  echo "LỖI: mesh vẫn là con trỏ LFS. Chạy: git lfs install && git lfs pull" >&2
  exit 1
fi

if ((REGEN)); then
  echo "[3/4] Sinh lại URDF + world ..."
  python3 src/robot_thi_nghiem_description/scripts/build_gz_urdf.py --all
  python3 src/robot_thi_nghiem_description/scripts/build_world.py
  python3 src/robot_thi_nghiem_description/scripts/build_world.py \
    --yaml src/robot_thi_nghiem_description/config/arena_obstacles.yaml \
    --out src/robot_thi_nghiem_description/worlds/lab_arena_obstacles.sdf
else
  echo "[3/4] URDF stage + world đã có sẵn trong repo (dùng --regen để sinh lại)."
fi

echo "[4/4] colcon build ..."
# shellcheck disable=SC1091
set +u; source /opt/ros/jazzy/setup.bash; set -u
colcon build --symlink-install --event-handlers console_cohesion+

cat <<MSG

Xong. Chạy bài lab:
  ./scripts/run_stage.sh 3 --world lab_arena          # bài 1-3 / teleop
  ./scripts/run_mapping.sh                            # bài 4 (terminal 2)
  ./scripts/run_navigation.sh --map maps/lab_arena.yaml   # bài 5
Xem HUONG_DAN_JAZZY.md
MSG
