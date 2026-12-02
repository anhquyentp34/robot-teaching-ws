#!/usr/bin/env bash
# Guide to running the 3 robot_thi_nghiem stages — does NOT launch anything by default.
# This script is located at: <repo>/src/robot_thi_nghiem_description/scripts/demo_stages.sh
set -euo pipefail

PKG=robot_thi_nghiem_description
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
BUILD_PY="$REPO_ROOT/src/robot_thi_nghiem_description/scripts/build_gazebo_urdf.py"

if [[ "${1:-}" == "--build" ]]; then
  # shellcheck source=/dev/null
  source /opt/ros/noetic/setup.bash
  export ROS_PACKAGE_PATH="${REPO_ROOT}/src:${ROS_PACKAGE_PATH:-/opt/ros/noetic/share}"
  python3 "$BUILD_PY" --all
  echo "[OK] Generated stage URDF/SDF under ${REPO_ROOT}/src/robot_thi_nghiem_description/urdf/"
  exit 0
fi

cat <<MSG
=== 3-stage demo of robot_thi_nghiem (ROS Noetic) ===

Repo: ${REPO_ROOT}

Preparation (once / whenever the URDF changes):
  source /opt/ros/noetic/setup.bash
  export ROS_PACKAGE_PATH=${REPO_ROOT}/src:/opt/ros/noetic/share
  python3 ${BUILD_PY} --all
  # or: $0 --build

--- Stage 1: CAD + casters only (no /cmd_vel, /odom, /scan, camera) ---
  roslaunch robot_thi_nghiem_description gazebo.launch stage:=1 start_teleop:=false
  # RViz: Fixed Frame = base_link; RobotModel + TF
  # /joint_states comes from the ROS joint_state_publisher (joints = 0)

--- Stage 2: + diff drive (/cmd_vel, /odom; no sensors yet) ---
  roslaunch robot_thi_nghiem_description gazebo.launch stage:=2
  # Try: rostopic pub -r 10 /cmd_vel geometry_msgs/Twist "linear: {x: 0.25}"
  # RViz: Fixed Frame = odom; with Odometry

--- Stage 3: + lidar C1 + camera D436 (default, same as the full version) ---
  roslaunch robot_thi_nghiem_description gazebo.launch stage:=3
  # or: roslaunch robot_thi_nghiem_description gazebo.launch
  # Motion demo + circle:
  #   python3 ${REPO_ROOT}/src/robot_thi_nghiem_description/scripts/demo_motion_script.py

Notes:
  - Stage 2/3: /joint_states comes from the Gazebo plugin (do not run the ROS JSP — avoids duplicates).
  - The E4 caster is identical in all 3 stages.
  - URDF/SDF files: urdf/robot_thi_nghiem_gazebo_stage{1,2,3}.*
    Stage 3 also writes robot_thi_nghiem_gazebo.urdf/.sdf (legacy name).
  - Recommended quickstart: ./scripts/setup_noetic.sh && source env.sh && ./scripts/run_stage.sh 3
MSG
