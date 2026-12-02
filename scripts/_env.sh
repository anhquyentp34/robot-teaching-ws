# shellcheck shell=bash
# Shared by scripts/*.sh: sources ROS 2 Jazzy + the workspace install/.
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export REPO_ROOT
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo "/opt/ros/jazzy not found. Requires Ubuntu 24.04 + ROS 2 Jazzy. Run: ./scripts/setup_jazzy.sh" >&2
  exit 1
fi
# shellcheck disable=SC1091
set +u; source /opt/ros/jazzy/setup.bash; set -u
if [[ -f "$REPO_ROOT/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  set +u; source "$REPO_ROOT/install/setup.bash"; set -u
else
  echo "Workspace not built yet. Run: ./scripts/setup_jazzy.sh" >&2
  exit 1
fi
