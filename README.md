# Robot teaching workspace — ROS Noetic branch

Ubuntu 20.04 + ROS Noetic + Gazebo Classic.

Clone this branch as your catkin workspace (or into an existing workspace root):

```bash
git clone -b noetic https://github.com/anhquyentp34/robot-teaching-ws.git robot_teaching_ws
cd robot_teaching_ws
git lfs pull
source /opt/ros/noetic/setup.bash
# catkin expects src/CMakeLists.txt — create if missing:
ln -sf /opt/ros/noetic/share/catkin/cmake/toplevel.cmake src/CMakeLists.txt
catkin_make
source devel/setup.bash
```

## Packages under `src/`
| Package | Role |
|---------|------|
| `robot_thi_nghiem_description` | Experimental robot (CAD→Gazebo, stages 1–3, sensors, demos) — **today's main teaching robot** |
| `teaching_robot_teleop` | Keyboard teleop |
| `teaching_robot_gazebo` | Shared Gazebo helpers |
| `robot_description` | Diff-drive demo model |
| `x_omni4wd_description` / `x_omni4wd_control` | Omni 4WD demo |

## Experimental robot quick start
```bash
roslaunch robot_thi_nghiem_description gazebo.launch stage:=3
rosrun robot_thi_nghiem_description demo_motion_script.py
```

ROS 2 Jazzy counterpart: branch [`jazzy`](https://github.com/anhquyentp34/robot-teaching-ws/tree/jazzy).  
Overview: branch [`main`](https://github.com/anhquyentp34/robot-teaching-ws).

See also `README_WORKSPACE.md` for the longer teaching notes (incl. Yahboom Docker on host).
