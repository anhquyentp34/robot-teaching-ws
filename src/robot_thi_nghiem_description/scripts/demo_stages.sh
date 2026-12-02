#!/usr/bin/env bash
# Quick launch of stage 1|2|3 on ROS 2 Jazzy:  demo_stages.sh <stage> [world]
set -euo pipefail
STAGE="${1:-3}"
WORLD="${2:-default}"
source /opt/ros/jazzy/setup.bash 2>/dev/null || true
if [[ -f "$(cd "$(dirname "$0")/../../.." && pwd)/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "$(cd "$(dirname "$0")/../../.." && pwd)/install/setup.bash"
fi
echo "[demo_stages] stage=${STAGE} world=${WORLD}"
exec ros2 launch robot_thi_nghiem_description gazebo.launch.py "stage:=${STAGE}" "world:=${WORLD}"
