# Robot teaching workspace — ROS 2 Jazzy branch

Ubuntu 24.04 + ROS 2 Jazzy + ros_gz.

Contains the **experimental robot** package ported/scaffolded for Jazzy (Stage 1 RViz2 ready; Stages 2/3 need gz-sim plugin work).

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

Full Noetic teaching workspace (diff/omni + experimental robot demos): branch [`noetic`](https://github.com/anhquyentp34/robot-teaching-ws/tree/noetic).
