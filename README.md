# Robot teaching workspace — ROS 2 Jazzy branch

Ubuntu 24.04 + ROS 2 Jazzy + ros_gz.

Contains the **experimental robot** package ported/scaffolded for Jazzy (Stage 1 RViz2 ready; Stages 2/3 need gz-sim plugin work).

## Quick start (RViz2, no Gazebo)

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone -b jazzy https://github.com/anhquyentp34/robot-teaching-ws.git
cd ~/ros2_ws
git -C src/robot-teaching-ws lfs pull
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch robot_thi_nghiem_description display.launch.py stage:=1
```

Stages: `stage:=1` (CAD+casters), `stage:=2`, `stage:=3` (sensors — URDF/RViz only until gz plugins are ported).

Skip RViz: `use_rviz:=false`.

## Common issues

| Symptom | Fix |
|---------|-----|
| RViz2 “không lên” / cửa sổ biến mất | Config cũ đặt cửa sổ ở `X=3840` (màn 3). Bản hiện tại đã đưa về màn chính. Nếu vẫn lệch: Alt+Tab tìm **rviz** / **rviz2**, hoặc: `rviz2 -d $(ros2 pkg prefix robot_thi_nghiem_description)/share/robot_thi_nghiem_description/rviz/stage1.rviz` |
| Meshes missing / tiny | `git -C src/robot-teaching-ws lfs pull` |
| Package not found after build | `source install/setup.bash` again |
| No display / bad GL | `export LIBGL_ALWAYS_SOFTWARE=1` before launch |

Full Noetic teaching workspace (Gazebo Classic + stages + teleop): branch [`noetic`](https://github.com/anhquyentp34/robot-teaching-ws/tree/noetic).
