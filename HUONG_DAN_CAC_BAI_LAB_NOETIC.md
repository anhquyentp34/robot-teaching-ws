# Hướng dẫn các bài lab — robot-teaching-ws (ROS Noetic)

Ubuntu 20.04 · ROS Noetic · Gazebo Classic · nhánh `noetic`.

Mô hình bài học theo DiffBot: **mỗi bước một RViz đúng mục đích**; mapping/navigation **không** dùng chung RViz stage.

---

## 0. Cài đặt (một lần mỗi máy)

```bash
git clone -b noetic https://github.com/anhquyentp34/robot-teaching-ws.git
cd robot-teaching-ws
./scripts/setup_noetic.sh --install
source env.sh
```

`--install` cài apt, clone overlay (`navigation`, `gmapping`, `teb_local_planner`, …), sinh URDF/world/map GT, rồi `catkin_make`.

Mỗi terminal sau đó:

```bash
cd ~/robot-teaching-ws && source env.sh
```

---

## Bài 1 — Stage 1: mô hình CAD (chưa điều khiển)

**Mục tiêu:** xem robot trong Gazebo + RViz (casters, chưa `/cmd_vel`).

```bash
./scripts/run_stage.sh 1
```

| Có | Không |
|----|--------|
| Model, TF tĩnh | `/cmd_vel`, `/odom`, `/scan` |

---

## Bài 2 — Stage 2: vi sai + teleop

**Mục tiêu:** điều khiển bằng bàn phím, quan sát `/odom`.

```bash
./scripts/run_stage.sh 2
```

Focus cửa sổ teleop: `W/S` tiến/lùi, `A/D` quay, phím mũi tên tương đương.

---

## Bài 3 — Stage 3: lidar + camera + sân lab

**Mục tiêu:** có `/scan`, camera; chạy trên `lab_arena`.

```bash
# Sàn trống
./scripts/run_stage.sh 3

# Sân lab 2×2 m, hành lang ~0.60 m
./scripts/run_stage.sh 3 --world lab_arena
```

Sân sinh từ `src/robot_thi_nghiem_description/config/arena.yaml` (setup/`build_world.py`).

---

## Bài 4 — Mapping (gmapping)

**Mục tiêu:** tạo bản đồ occupancy từ lidar.

Theo DiffBot SLAM: Terminal 1 **không** RViz; Terminal 2 mở `mapping.rviz` (Fixed Frame=`map`, Map=`/map`).

**Terminal 1** — Gazebo + teleop:

```bash
./scripts/run_stage.sh 3 --world lab_arena --no-rviz
```

**Terminal 2** — gmapping + RViz map:

```bash
./scripts/run_mapping.sh
```

Lái robot quanh sân (focus terminal 1). Khi map ổn:

**Terminal 3** — lưu map:

```bash
mkdir -p maps
rosrun map_server map_saver -f maps/lab_arena
```

File ra: `maps/lab_arena.pgm` + `maps/lab_arena.yaml` (không commit; mỗi lần quét lưu local).

Tuỳ chọn tự quét:

```bash
rosrun robot_thi_nghiem_description auto_explore_arena.py
```

**Lưu ý:** tắt mapping (`Ctrl+C` terminal 2) trước khi sang bài 5.

---

## Bài 5 — Navigation (AMCL + A* + DWA/TEB)

**Mục tiêu:** định vị trên map + đi tới mục tiêu (2D Nav Goal).

- TF: `odom→base_link` từ odom robot; `map→odom` từ **AMCL** + `/scan`.
- Global planner: **A\***  
- Local planner: **DWA** (mặc định) hoặc **TEB**

**Quan trọng:** tắt **gmapping** và **teleop** (teleop publish `/cmd_vel=0` sẽ đè move_base).

**Terminal 1:**

```bash
./scripts/run_stage.sh 3 --world lab_arena --no-rviz --no-teleop
```

**Terminal 2** — dùng map vừa quét:

```bash
# DWA
./scripts/run_navigation.sh --map maps/lab_arena.yaml

# TEB (khuyến nghị khi đã thử DWA)
./scripts/run_navigation.sh --map maps/lab_arena.yaml --local-planner teb
```

Map GT ổn định (không cần quét bài 4):

```bash
./scripts/run_navigation.sh
# tuong duong --map .../robot_thi_nghiem_description/maps/lab_arena_gt.yaml
```

Trên RViz (`navigation.rviz`): Fixed Frame = `map` → toolbar **2D Nav Goal** → click+kéo hướng.

Gửi goal bằng lệnh:

```bash
rosrun robot_thi_nghiem_description send_nav_goal.py 1.40 1.325 0
```

### TEB — tránh đi lùi

Trong `config/teb_local_planner_params.yaml`:

- `allow_init_with_backwards_motion: false`
- `max_vel_x_backwards: 0.0`
- `weight_kinematics_forward_drive: 1000`

Robot ưu tiên **quay tại chỗ rồi đi tiến**.

---

## Lệnh một phát (demo nhanh)

```bash
./scripts/run_lab_nav.sh
```

Gazebo `lab_arena` stage 3 + navigation (map GT) + RViz.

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
| TEB đi lùi | Xem mục TEB ở trên; restart `run_navigation.sh ... --local-planner teb` |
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
