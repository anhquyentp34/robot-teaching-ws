# Robot Teaching Workspace

Robot teaching workspace made of **two independent layers**:

| Layer | Robot | Environment |
|-----|-------|------------|
| **ROS Noetic (host)** | Diff-drive + Omni 4WD | Ubuntu 20.04 / Gazebo 11 |
| **ROS 2 Humble (Docker)** | Yahboom ROSMASTER X3 mecanum | Container Jammy + Gazebo Fortress |

---

# Part A — ROSMASTER X3 (ROS 2 / Docker)

Mecanum simulator from [AIRclub-UdeSA/yahboom_rosmaster](https://github.com/AIRclub-UdeSA/yahboom_rosmaster). The Ubuntu 20.04 host does not have Humble installed natively — it runs through Docker.

## Location

```
<directory of the repo you just cloned>/yahboom_rosmaster/
```

## Quick start

```bash
cd <directory of the repo you just cloned>/yahboom_rosmaster/dockerfiles

./container.sh start          # create/start the container (once)
./container.sh build          # rosdep + colcon (already run the first time)
./container.sh sim            # Gazebo Fortress + RViz
# in another terminal:
./container.sh teleop         # drive the mecanum robot: W/S forward-back, Q/E strafe, A/D rotate

./container.sh sim-headless   # no GUI
./container.sh stop           # stop the container (keeps image/deps)
./container.sh doctor         # check GPU / X11
```

Command topic: `/cmd_vel` (holonomic: `linear.x`, `linear.y`, `angular.z`).

Teleop:
- Keep focus on the **teleop terminal** when pressing keys (not the Gazebo/RViz window).
- In the Gazebo GUI, **Space = PAUSE** — the sim freezes and the robot will not move.
- The stock `teleop_twist_keyboard` does not strafe unless you hold **Shift**; `./container.sh teleop` uses a holonomic WASD/QE teleop.

Other worlds:

```bash
./container.sh enter
# inside the container:
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch yahboom_rosmaster_bringup rosmaster_x3_sim.launch.py world:=cafe.world
# or the maze: world:=laberinto_simple.world
```

Host notes:
- Snap Docker on this machine needs `--runtime=nvidia` (already set in `dockerfiles/container.sh`).
- If RViz reports `jump back in time` or the robot model flickers: **two** sims are running on top of each other. Press `Ctrl+C` and run `./container.sh sim` again (the script cleans up old processes), or run `./container.sh stop && ./container.sh start` and then `sim` again.

Details: `yahboom_rosmaster/README.md` and `yahboom_rosmaster/dockerfiles/README.md`.

---

# Part B — Diff / Omni (ROS Noetic / host)

Keyboard-control demo for two **real robot models** used in research:

| Robot | Model package | Teleop |
|-------|-----------------|--------|
| **2-wheel differential drive** | `robot_description` (`robot.urdf.xacro`) | `teaching_robot_teleop` |
| **4-wheel omni** | `x_omni4wd_description` | `teaching_robot_teleop` |

## Requirements

```bash
sudo apt install ros-noetic-gazebo-ros-pkgs ros-noetic-gazebo-ros-control \
  ros-noetic-controller-manager ros-noetic-velocity-controllers \
  ros-noetic-joint-state-controller ros-noetic-robot-state-publisher \
  ros-noetic-xacro ros-noetic-joint-state-publisher

# Global keyboard capture (no terminal focus needed)
pip3 install --user pynput
```

## Build

```bash
cd <directory of the repo you just cloned>
catkin_make
source devel/setup.bash
```

## Run — one command (Gazebo + robot + keyboard)

```bash
cd <directory of the repo you just cloned> && source devel/setup.bash

# 2-wheel differential-drive robot
roslaunch teaching_robot_gazebo diffbot_keyboard.launch

# 4-wheel omni robot
roslaunch teaching_robot_gazebo omni4wd_keyboard.launch

# BOTH robots at once — one keyboard, compare diff vs omni
roslaunch teaching_robot_gazebo both_robots_keyboard.launch
```

Disable teleop in the launch file (view the sim only): `start_teleop:=false`

**Two-robot demo:** diff at `(0, -2)`, omni at `(0, 2)`. They spawn **sequentially** (~3 s diff, ~8 s omni); wait **~13 s** before pressing keys. Both use the same `/cmd_vel` — **Q/E** only strafes the omni robot.

### Keys (`robot_keyboard_teleop.py`)

- `W/S` — forward / backward (`vx` only; `wz` is forced to 0 — the diff robot does not curve)
- `Q/E` — strafe left / right (omni only, `linear.y`)
- `A/D` — rotate in place (`wz` only; `vx`/`vy` are forced to 0)
- Arrow keys: up/down change vx, left/right change wz
- `Space` — stop | `Esc` — quit

## Keyboard without terminal focus

Teleop uses **`pynput`** — you can click into the Gazebo window and still drive.

Run teleop separately (optional):

```bash
roslaunch teaching_robot_gazebo diffbot_keyboard.launch start_teleop:=false
rosrun teaching_robot_teleop robot_keyboard_teleop.py
```

## Structure

```
robot-teaching-ws/
├── yahboom_rosmaster/              # ROS 2 Humble + Gazebo Fortress (Docker)
│   ├── dockerfiles/container.sh    # start | build | sim | teleop | ...
│   ├── yahboom_rosmaster_bringup/
│   ├── yahboom_rosmaster_description/
│   ├── yahboom_rosmaster_gazebo/
│   └── yahboom_rosmaster_msgs/
├── src/                            # ROS Noetic (host)
│   ├── robot_description/          # Diff-drive (Kinect + Hokuyo URDF)
│   ├── x_omni4wd_description/      # Omni 4WD + mesh STL
│   ├── x_omni4wd_control/          # cmd_vel_to_omni_wheels + controllers
│   ├── teaching_robot_teleop/      # robot_keyboard_teleop.py (pynput, shared)
│   └── teaching_robot_gazebo/      # Launch files + teaching floor world
├── build/ devel/                   # catkin (Noetic)
└── README.md
```

## Teaching notes

- **Diff** in the teaching workspace: the Gazebo lidar is **disabled by default** (`enable_lidar:=false`); the lidar mesh is still kept on the body. To re-enable it, set `enable_lidar:=true` in the launch file.
- **Omni**: `gazebo_ros_control` + Jacobian X-drive (`cmd_vel_to_omni_wheels.py`) — adds `linear.y` (strafe).
- `diffbot_gazebo` (a 2.3 GB world) is not copied — the lightweight `teaching_floor.world` is used instead.
