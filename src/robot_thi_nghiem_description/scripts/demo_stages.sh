#!/usr/bin/env bash
# Quickly run stage 1|2|3 on ROS 2 Jazzy.
set -euo pipefail
STAGE="${1:-3}"
ROOT="$(cd "$(dirname "$0")/../../.." && pwd)"
# ROOT = jazzy/ if the script is in the install tree or source tree:
# Prefer package share when sourced; fallback source tree launch.
source /opt/ros/jazzy/setup.bash 2>/dev/null || true
if [[ -f "${ROOT}/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "${ROOT}/install/setup.bash"
elif [[ -f "$(cd "$(dirname "$0")/../../.." && pwd)/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "$(cd "$(dirname "$0")/../../.." && pwd)/install/setup.bash"
fi

echo "[demo_stages] stage=${STAGE}"
if [[ "${STAGE}" == "1" ]]; then
  exec ros2 launch robot_thi_nghiem_description display.launch.py stage:=1
else
  exec ros2 launch robot_thi_nghiem_description gazebo.launch.py "stage:=${STAGE}"
fi
