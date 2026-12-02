#!/usr/bin/env bash
# Run the real realsense2_camera driver (D436 / D435 share the same form factor).
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

if [[ -z "${ROS_PACKAGE_PATH:-}" ]] || ! echo "$ROS_PACKAGE_PATH" | grep -q "$REPO_ROOT/src"; then
  if [[ -f "$REPO_ROOT/env.sh" ]]; then
    # shellcheck source=/dev/null
    source "$REPO_ROOT/env.sh"
  else
    echo "env.sh missing — run ./scripts/setup_noetic.sh and then source env.sh" >&2
    exit 1
  fi
fi

if ! rospack find realsense2_camera >/dev/null 2>&1; then
  echo "Missing package realsense2_camera. Install it with:" >&2
  echo "  sudo apt install ros-noetic-realsense2-camera ros-noetic-realsense2-description" >&2
  exit 1
fi

# Print an SDK warning if an old version is detected (D436 needs ≥ 2.57.7).
LRS_VER="$(dpkg-query -W -f='${Version}' ros-noetic-librealsense2 2>/dev/null || true)"
if [[ -n "$LRS_VER" ]]; then
  echo "[info] ros-noetic-librealsense2 = $LRS_VER"
  echo "[info] D436 needs librealsense ≥ 2.57.7; D435/D435i work with 2.50."
fi

EXTRA=()
while [[ $# -gt 0 ]]; do
  EXTRA+=("$1")
  shift
done

echo "Launching realsense_d436.launch (real driver) ..."
exec roslaunch robot_thi_nghiem_description realsense_d436.launch "${EXTRA[@]}"
