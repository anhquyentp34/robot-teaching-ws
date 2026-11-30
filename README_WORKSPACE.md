# Robot Teaching Workspace

Workspace giảng dạy robot gồm **hai lớp độc lập**:

| Lớp | Robot | Môi trường |
|-----|-------|------------|
| **ROS Noetic (host)** | Diff-drive + Omni 4WD | Ubuntu 20.04 / Gazebo 11 |
| **ROS 2 Humble (Docker)** | Yahboom ROSMASTER X3 mecanum | Container Jammy + Gazebo Fortress |

---

# Phần A — ROSMASTER X3 (ROS 2 / Docker)

Simulator mecanum từ [AIRclub-UdeSA/yahboom_rosmaster](https://github.com/AIRclub-UdeSA/yahboom_rosmaster). Host Ubuntu 20.04 không cài Humble native — chạy qua Docker.

## Vị trí

```
~/robot_teaching_ws/yahboom_rosmaster/
```

## Chạy nhanh

```bash
cd ~/robot_teaching_ws/yahboom_rosmaster/dockerfiles

./container.sh start          # tạo/khởi động container (một lần)
./container.sh build          # rosdep + colcon (đã chạy lần đầu)
./container.sh sim            # Gazebo Fortress + RViz
# terminal khác:
./container.sh teleop         # lái mecanum: W/S tiến-lùi, Q/E strafe, A/D quay

./container.sh sim-headless   # không GUI
./container.sh stop           # dừng container (giữ lại image/deps)
./container.sh doctor         # kiểm tra GPU / X11
```

Topic lệnh: `/cmd_vel` (holonomic: `linear.x`, `linear.y`, `angular.z`).

Teleop:
- Focus **terminal teleop** khi bấm phím (không phải cửa sổ Gazebo/RViz).
- Trong Gazebo GUI, **Space = PAUSE** — sim đứng hình, robot sẽ không chạy.
- `teleop_twist_keyboard` cũ không strafe trừ khi giữ **Shift**; `./container.sh teleop` dùng teleop holonomic WASD/QE.

World khác:

```bash
./container.sh enter
# trong container:
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch yahboom_rosmaster_bringup rosmaster_x3_sim.launch.py world:=cafe.world
# hoặc maze: world:=laberinto_simple.world
```

Ghi chú host:
- Docker Snap trên máy này cần `--runtime=nvidia` (đã chỉnh trong `dockerfiles/container.sh`).
- Nếu RViz báo `jump back in time` / model robot nhấp nháy: đang có **hai** sim chồng nhau. `Ctrl+C` rồi chạy lại `./container.sh sim` (script sẽ dọn process cũ), hoặc `./container.sh stop && ./container.sh start` rồi `sim` lại.

Chi tiết: `yahboom_rosmaster/README.md` và `yahboom_rosmaster/dockerfiles/README.md`.

---

# Phần B — Diff / Omni (ROS Noetic / host)

Minh họa điều khiển bằng bàn phím hai **mô hình thật** đang dùng trong nghiên cứu:

| Robot | Package mô hình | Teleop |
|-------|-----------------|--------|
| **2 bánh vi sai** | `robot_description` (`robot.urdf.xacro`) | `teaching_robot_teleop` |
| **4 bánh omni** | `x_omni4wd_description` | `teaching_robot_teleop` |

Nguồn copy:
- `human_trajectory_prediction_ws/src/robot_description`
- `omni4wd_ws/src/x_omni4wd_{description,control}`

## Yêu cầu

```bash
sudo apt install ros-noetic-gazebo-ros-pkgs ros-noetic-gazebo-ros-control \
  ros-noetic-controller-manager ros-noetic-velocity-controllers \
  ros-noetic-joint-state-controller ros-noetic-robot-state-publisher \
  ros-noetic-xacro ros-noetic-joint-state-publisher

# Bàn phím toàn cục (không cần focus terminal)
pip3 install --user pynput
```

## Build

```bash
cd ~/robot_teaching_ws
catkin_make
source devel/setup.bash
```

## Chạy — một lệnh (Gazebo + robot + bàn phím)

```bash
cd ~/robot_teaching_ws && source devel/setup.bash

# Robot 2 bánh vi sai
roslaunch teaching_robot_gazebo diffbot_keyboard.launch

# Robot 4 bánh omni
roslaunch teaching_robot_gazebo omni4wd_keyboard.launch

# CẢ HAI robot cùng lúc — một bàn phím, so sánh diff vs omni
roslaunch teaching_robot_gazebo both_robots_keyboard.launch
```

Tắt teleop trong launch (chỉ xem sim): `start_teleop:=false`

**Demo 2 robot:** diff ở `(0, -2)`, omni ở `(0, 2)`. Spawn **tuần tự** (~3 s diff, ~8 s omni); đợi **~13 s** rồi bấm phím. Cùng `/cmd_vel` — **Q/E** chỉ omni strafe.

### Phím (`robot_keyboard_teleop.py`)

- `W/S` — tiến / lùi (chỉ `vx`; `wz` bị ép về 0 — diff không cong)
- `Q/E` — strafe trái / phải (chỉ omni, `linear.y`)
- `A/D` — quay tại chỗ (chỉ `wz`; `vx`/`vy` bị ép về 0)
- Mũi tên: lên/xuống vx, trái/phải wz
- `Space` — dừng | `Esc` — thoát

## Bàn phím không cần focus terminal

Teleop dùng **`pynput`** — click sang cửa sổ Gazebo vẫn lái được.

Chạy teleop riêng (tùy chọn):

```bash
roslaunch teaching_robot_gazebo diffbot_keyboard.launch start_teleop:=false
rosrun teaching_robot_teleop robot_keyboard_teleop.py
```

## Cấu trúc

```
robot_teaching_ws/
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
│   ├── teaching_robot_teleop/      # robot_keyboard_teleop.py (pynput, chung)
│   └── teaching_robot_gazebo/      # Launch + world sàn giảng dạy
├── build/ devel/                   # catkin (Noetic)
└── README.md
```

## Ghi chú giảng dạy

- **Diff** trong workspace giảng dạy: lidar Gazebo **tắt mặc định** (`enable_lidar:=false`); vẫn giữ mesh lidar trên thân. Bật lại: `enable_lidar:=true` trong launch.
- **Omni**: `gazebo_ros_control` + Jacobian X-drive (`cmd_vel_to_omni_wheels.py`) — thêm `linear.y` (strafe).
- Không copy `diffbot_gazebo` (2.3 GB world) — dùng `teaching_floor.world` nhẹ.
- Workspace tách biệt `omni4wd_ws` / `human_trajectory_prediction_ws` để mang đi giảng dạy.
