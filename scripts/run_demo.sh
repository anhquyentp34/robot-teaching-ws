#!/usr/bin/env bash
# Run the experimental-robot motion demo (forward/back/spin + circle R=1).
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -z "${ROS_PACKAGE_PATH:-}" ]] || ! echo "${ROS_PACKAGE_PATH:-}" | grep -q "$REPO_ROOT/src"; then
  # shellcheck source=/dev/null
  source "$REPO_ROOT/env.sh"
fi
exec rosrun robot_thi_nghiem_description demo_motion_script.py "$@"
