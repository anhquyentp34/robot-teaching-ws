# Hướng dẫn các bài lab — robot-teaching-ws (ROS Noetic)

Ubuntu 20.04 · ROS Noetic · Gazebo Classic · nhánh `noetic`.

Mô hình bài học theo DiffBot: **mỗi bước một RViz đúng mục đích**; mapping/navigation **không** dùng chung RViz stage.

**Quy trình CAD → robot đang dùng:** [`HUONG_DAN_QUY_TRINH_CAD_SANG_ROBOT.md`](HUONG_DAN_QUY_TRINH_CAD_SANG_ROBOT.md)  
(`./scripts/demo_cad_to_robot.sh` — in sơ đồ + rebuild stage 1/2/3)

---

## Cheat sheet — lệnh có chú thích

### 0. Cài đặt (một lần / mỗi máy)

```bash
# Clone đúng nhánh Noetic (đủ bài 1→5)
git clone -b noetic https://github.com/anhquyentp34/robot-teaching-ws.git
cd robot-teaching-ws

# Cài apt + clone navigation/gmapping/TEB vào src/ + LFS mesh + catkin_make
./scripts/setup_noetic.sh --install

# Nạp ROS + workspace (bắt buộc mỗi terminal mới)
source env.sh
```

### Mỗi lần mở terminal mới

```bash
cd ~/robot-teaching-ws && source env.sh   # vào repo + nạp môi trường ROS
```

---

### Bài 1 — CAD (chưa điều khiển)

```bash
./scripts/run_stage.sh 1
# → Gazebo + RViz stage1
# Có: model, caster, TF
# Không: /cmd_vel, /odom, /scan
```

---

### Bài 2 — Vi sai + teleop

```bash
./scripts/run_stage.sh 2
# → Gazebo + RViz + teleop bàn phím
# Có: /cmd_vel, /odom
# Lái: focus cửa sổ teleop — W/S tiến/lùi, A/D quay
```

---

### Bài 3 — Lidar + camera (+ sân lab)

```bash
# Stage 3 trên sàn trống (floor.world)
./scripts/run_stage.sh 3
# → có /scan (lidar C1) + camera depth

# Stage 3 trên sân lab 2×2 m, hành lang ~0.60 m (KHÔNG vật cản — bài mapping)
./scripts/run_stage.sh 3 --world lab_arena
# --world lab_arena: worlds/lab_arena.world (config/arena.yaml)

# Cùng sân + 4 vật cản cao 0.50 m (bài navigation / demo TEB tránh vật)
./scripts/run_stage.sh 3 --world lab_arena_obstacles
# --world lab_arena_obstacles: worlds/lab_arena_obstacles.world
```

---

### Bài 4 — Mapping (gmapping)

Theo DiffBot: **T1 không RViz**, **T2 mới mở RViz map**.

```bash
# --- Terminal 1: mô phỏng + lái (KHÔNG mở RViz) ---
./scripts/run_stage.sh 3 --world lab_arena --no-rviz
# --world lab_arena: sân SẠCH (không vật cản) để tạo map
# --no-rviz: tránh 2 cửa sổ RViz khi T2 mở mapping.rviz
# Focus T1 để teleop (WASD)

# --- Terminal 2: SLAM + RViz xem /map ---
./scripts/run_mapping.sh
# Chạy slam_gmapping + RViz mapping.rviz (Fixed Frame=map, Map=/map)
# Lái robot quanh sân ở T1 cho đến khi map ổn

# --- Terminal 3: lưu bản đồ ---
mkdir -p maps                              # thư mục map local (không commit)
rosrun map_server map_saver -f maps/lab_arena
# → maps/lab_arena.pgm + maps/lab_arena.yaml

# (Tuỳ chọn) tự quét sân
# rosrun robot_thi_nghiem_description auto_explore_arena.py
```

**Trước bài 5:** `Ctrl+C` ở Terminal 2 để tắt gmapping (tránh xung đột TF `map→odom` với AMCL).

---

### Bài 5 — Navigation (AMCL + A* + DWA/TEB)

Teleop **đè** `/cmd_vel` của move_base → bài 5 dùng `--no-teleop`.

```bash
# --- Terminal 1: Gazebo, không RViz, không teleop ---
# Sân sạch (cùng map bài 4):
./scripts/run_stage.sh 3 --world lab_arena --no-rviz --no-teleop
# Hoặc sân + vật cản (lidar/local costmap thấy; map tĩnh vẫn là map bài 4):
# ./scripts/run_stage.sh 3 --world lab_arena_obstacles --no-rviz --no-teleop
# --no-teleop: bắt buộc khi chạy move_base

# --- Terminal 2: navigation trên map vừa quét (DWA mặc định) ---
./scripts/run_navigation.sh --map maps/lab_arena.yaml
# --map: dùng bản đồ bài 4 (không dùng thì mặc định map GT trong package)
# AMCL + A* + DWA + RViz navigation.rviz
# RViz: Fixed Frame=map → toolbar "2D Nav Goal"

# --- Terminal 2 (thay thế): dùng TEB thay DWA ---
./scripts/run_navigation.sh --map maps/lab_arena.yaml --local-planner teb
# --local-planner teb: quỹ đạo TEB (đã cấu hình ưu tiên đi tiến, hạn chế lùi)

# Map GT ổn định (không cần quét bài 4)
# ./scripts/run_navigation.sh

# Gửi goal bằng lệnh (x y yaw_rad trong frame map)
# rosrun robot_thi_nghiem_description send_nav_goal.py 1.40 1.325 0
```

---

### Demo một lệnh

```bash
./scripts/run_lab_nav.sh
# Gazebo lab_arena stage3 + AMCL + move_base (map GT) + RViz — nhanh để demo
```

---

## Chi tiết theo bài

### 0. Cài đặt

`--install` cài apt, clone overlay (`navigation`, `gmapping`, `teb_local_planner`, …), sinh URDF/world/map GT, rồi `catkin_make`.

### Bài 1

| Có | Không |
|----|--------|
| Model, TF tĩnh | `/cmd_vel`, `/odom`, `/scan` |

### Bài 2

Focus cửa sổ teleop: `W/S` tiến/lùi, `A/D` quay, phím mũi tên tương đương.

### Bài 3

Sân sinh từ `src/robot_thi_nghiem_description/config/arena.yaml` (`build_world.py` / setup).

Hai world lab:

| World | Dùng cho | Config |
|-------|----------|--------|
| `lab_arena` | Bài 4 mapping (sân sạch) | `arena.yaml` |
| `lab_arena_obstacles` | Bài 5 / demo tránh vật cản | `arena_obstacles.yaml` |

Sinh lại file world:

```bash
python3 src/robot_thi_nghiem_description/scripts/build_world.py
python3 src/robot_thi_nghiem_description/scripts/build_world.py \
  --yaml src/robot_thi_nghiem_description/config/arena_obstacles.yaml \
  --out src/robot_thi_nghiem_description/worlds/lab_arena_obstacles.world
```

### Bài 4

- T1: Gazebo + teleop, không RViz  
- T2: gmapping + `mapping.rviz`  
- T3: `map_saver`

### Bài 5

- TF: `odom→base_link` từ odom; `map→odom` từ **AMCL** + `/scan`
- Global: **A\*** · Local: **DWA** (mặc định) hoặc **TEB**
- TEB tránh lùi: `allow_init_with_backwards_motion: false`, `max_vel_x_backwards: 0.0`, `weight_kinematics_forward_drive: 1000` trong `config/teb_local_planner_params.yaml`

---

## Kiểm tra nhanh

| Topic / node | Kỳ vọng |
|--------------|---------|
| `/scan` | ~10 Hz (stage 3) |
| `/odom` | pose đổi khi chạy |
| `/map` (bài 4) | gmapping publish |
| `/amcl_pose` (bài 5) | gần spawn sau khi set pose |
| `/move_base` | nhận 2D Nav Goal |
| Không có `robot_keyboard_teleop` khi nav | tránh đè `/cmd_vel` |

---

## Sự cố thường gặp

| Hiện tượng | Cách xử lý |
|------------|------------|
| Hai cửa sổ RViz (mapping) | T1 dùng `--no-rviz`; chỉ T2 mở mapping RViz |
| Không thấy map khi SLAM | Fixed Frame=`map`, display Map topic=`/map` |
| `roslaunch` XML lỗi “invalid token” | Trong comment XML **không** được có `--` |
| Robot không đi dù đã Nav Goal | `rosnode kill /robot_keyboard_teleop` hoặc T1 `--no-teleop` |
| TEB đi lùi | Restart nav với TEB (file yaml đã siết forward); hoặc `rqt_reconfigure` |
| RViz đen / TF stuck | Gazebo đang pause → Unpause (Space) |
| Thiếu package | `./scripts/setup_noetic.sh --install` |

---

## Cấu trúc script chính

| Script | Vai trò |
|--------|---------|
| `scripts/setup_noetic.sh` | Cài + build |
| `scripts/run_stage.sh` | Bài 1–3 (`--world`, `--no-rviz`, `--no-teleop`) |
| `scripts/run_mapping.sh` | Bài 4 gmapping + RViz map |
| `scripts/run_navigation.sh` | Bài 5 AMCL + move_base (`--map`, `--local-planner`) |
| `scripts/run_lab_nav.sh` | Demo một lệnh |

Package chính: `src/robot_thi_nghiem_description/`.

---

## ROS 2 Jazzy (Ubuntu 24.04) — chỉ scaffold

Nhánh `jazzy` **chưa** có đủ bài 4–5. Trên máy 24.04:

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone -b jazzy https://github.com/anhquyentp34/robot-teaching-ws.git   # nhánh Jazzy
cd ~/ros2_ws
git -C src/robot-teaching-ws lfs pull   # kéo mesh STL
source /opt/ros/jazzy/setup.bash        # nạp ROS 2 Jazzy
colcon build --symlink-install          # biên dịch workspace
source install/setup.bash               # nạp package vừa build
ros2 launch robot_thi_nghiem_description display.launch.py stage:=1
# stage:=1|2|3 — chủ yếu RViz2; plugin gz-sim đầy đủ chưa port xong
```
