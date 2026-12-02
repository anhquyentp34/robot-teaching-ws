# shellcheck shell=bash
# Nguồn chung cho scripts/*.sh: source ROS 2 Jazzy + install/ của workspace.
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export REPO_ROOT
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo "Không thấy /opt/ros/jazzy. Cần Ubuntu 24.04 + ROS 2 Jazzy. Chạy: ./scripts/setup_jazzy.sh" >&2
  exit 1
fi
# shellcheck disable=SC1091
set +u; source /opt/ros/jazzy/setup.bash; set -u
if [[ -f "$REPO_ROOT/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  set +u; source "$REPO_ROOT/install/setup.bash"; set -u
else
  echo "Chưa build workspace. Chạy: ./scripts/setup_jazzy.sh" >&2
  exit 1
fi
