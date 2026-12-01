#!/usr/bin/env bash
# Chạy driver thật realsense2_camera (D436 / D435 cùng form).
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

if [[ -z "${ROS_PACKAGE_PATH:-}" ]] || ! echo "$ROS_PACKAGE_PATH" | grep -q "$REPO_ROOT/src"; then
  if [[ -f "$REPO_ROOT/env.sh" ]]; then
    # shellcheck source=/dev/null
    source "$REPO_ROOT/env.sh"
  else
    echo "Thiếu env.sh — chạy ./scripts/setup_noetic.sh rồi source env.sh" >&2
    exit 1
  fi
fi

if ! rospack find realsense2_camera >/dev/null 2>&1; then
  echo "Thiếu gói realsense2_camera. Cài:" >&2
  echo "  sudo apt install ros-noetic-realsense2-camera ros-noetic-realsense2-description" >&2
  exit 1
fi

# In cảnh báo SDK nếu phát hiện bản cũ (D436 cần ≥ 2.57.7).
LRS_VER="$(dpkg-query -W -f='${Version}' ros-noetic-librealsense2 2>/dev/null || true)"
if [[ -n "$LRS_VER" ]]; then
  echo "[info] ros-noetic-librealsense2 = $LRS_VER"
  echo "[info] D436 cần librealsense ≥ 2.57.7; D435/D435i chạy được với 2.50."
fi

EXTRA=()
while [[ $# -gt 0 ]]; do
  EXTRA+=("$1")
  shift
done

echo "Launch realsense_d436.launch (driver thật) ..."
exec roslaunch robot_thi_nghiem_description realsense_d436.launch "${EXTRA[@]}"
