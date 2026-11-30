#!/usr/bin/env bash
# Hướng dẫn chạy 3 stage robot_thi_nghiem — KHÔNG tự launch.
set -euo pipefail
PKG=robot_thi_nghiem_description
WS="${HOME}/robot_teaching_ws"

cat <<'MSG'
=== Demo 3 stage robot_thi_nghiem (ROS Noetic) ===

Chuẩn bị (một lần / khi đổi URDF):
  source /opt/ros/noetic/setup.bash
  export ROS_PACKAGE_PATH=~/robot_teaching_ws/src:/opt/ros/noetic/share
  python3 ~/robot_teaching_ws/src/robot_thi_nghiem_description/scripts/build_gazebo_urdf.py --all

--- Stage 1: chỉ CAD + caster (không /cmd_vel, /odom, /scan, camera) ---
  roslaunch robot_thi_nghiem_description gazebo.launch stage:=1 start_teleop:=false
  # RViz: Fixed Frame = base_link; RobotModel + TF
  # /joint_states do ROS joint_state_publisher (khớp = 0)

--- Stage 2: + diff drive (/cmd_vel, /odom; chưa sensor) ---
  roslaunch robot_thi_nghiem_description gazebo.launch stage:=2
  # Thử: rostopic pub -r 10 /cmd_vel geometry_msgs/Twist "linear: {x: 0.25}"
  # RViz: Fixed Frame = odom; có Odometry

--- Stage 3: + lidar C1 + camera D436 (mặc định, giống bản đầy đủ) ---
  roslaunch robot_thi_nghiem_description gazebo.launch stage:=3
  # hoặc: roslaunch robot_thi_nghiem_description gazebo.launch
  # Demo chuyển động + vòng tròn:
  #   python3 ~/robot_teaching_ws/src/robot_thi_nghiem_description/scripts/demo_motion_script.py

Ghi chú:
  - Stage 2/3: /joint_states từ plugin Gazebo (không chạy ROS JSP — tránh trùng).
  - Caster E4 giống nhau cả 3 stage.
  - File URDF/SDF: urdf/robot_thi_nghiem_gazebo_stage{1,2,3}.*
    Stage 3 cũng ghi robot_thi_nghiem_gazebo.urdf/.sdf (tên cũ).
MSG
