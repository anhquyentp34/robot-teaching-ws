# Robot teaching workspace — ROS Noetic

Ubuntu 20.04 + ROS Noetic + Gazebo Classic. Experimental robot: `robot_thi_nghiem_description` (stages, lab arena, gmapping, A\*+TEB navigation).

**Hướng dẫn đầy đủ các bài lab (1→5):** [`HUONG_DAN_CAC_BAI_LAB_NOETIC.md`](HUONG_DAN_CAC_BAI_LAB_NOETIC.md)  
**CAD → robot Gazebo (stage 1→3):** [`HUONG_DAN_QUY_TRINH_CAD_SANG_ROBOT.md`](HUONG_DAN_QUY_TRINH_CAD_SANG_ROBOT.md) · `./scripts/demo_cad_to_robot.sh`

## Chạy trên máy bất kỳ (portable)

```bash
git clone -b noetic https://github.com/anhquyentp34/robot-teaching-ws.git
cd robot-teaching-ws
./scripts/setup_noetic.sh --install   # apt + clone stacks vao src/ + LFS + build
source env.sh
./scripts/run_lab_nav.sh              # Gazebo lab_arena + A*/TEB + RViz (2D Nav Goal)
```

`./scripts/setup_noetic.sh --install` sẽ **git clone** các stack vào `src/`:

| Thư mục `src/` | Nội dung |
|----------------|----------|
| `navigation/` | move_base, amcl, map_server, global_planner, … |
| `navigation_msgs/` | move_base_msgs |
| `slam_gmapping/` + `openslam_gmapping/` | gmapping |
| `teb_local_planner/` | TEB |
| `costmap_converter/` | dependency TEB |
| `move_base_flex/` | mbf_* (dependency TEB Noetic) |

Danh sách clone: `scripts/src_overlay.repos`. Apt hệ thống: `scripts/apt_packages_noetic.txt` (Gazebo, RViz, libg2o, …). Các repo overlay **gitignore** — mỗi máy tự clone bằng `--install`.

Yêu cầu: Ubuntu **20.04**, ROS Noetic tại `/opt/ros/noetic`, mạng cho `apt` / `git clone` / `git lfs pull`.

Trong RViz: Fixed Frame = `map` → toolbar **2D Nav Goal** → click+kéo trên bản đồ.

## Stages (từng bước)

| Stage | Content |
|-------|---------|
| **1** | CAD + casters (no `/cmd_vel`, `/odom`, `/scan`) |
| **2** | + differential drive |
| **3** | + lidar C1 + depth camera D436 |

```bash
./scripts/run_stage.sh 1
./scripts/run_stage.sh 2
./scripts/run_stage.sh 3
./scripts/run_stage.sh 3 --world lab_arena
./scripts/run_demo.sh
```

**Worlds:** `default` = `floor.world`. `lab_arena` sinh từ `config/arena.yaml` (`build_world.py`, không commit).

### Mapping (gmapping)

Theo DiffBot SLAM: Terminal 1 **không** RViz; Terminal 2 mở `mapping.rviz` (Map `/map`):

```bash
source env.sh && ./scripts/run_stage.sh 3 --world lab_arena --no-rviz
source env.sh && ./scripts/run_mapping.sh
# tu quet: rosrun robot_thi_nghiem_description auto_explore_arena.py
mkdir -p maps && rosrun map_server map_saver -f maps/lab_arena
```

### Navigation (A* + DWA/TEB) — tách bước (bài 5)

Tắt gmapping + teleop (teleop đè `/cmd_vel`). Dùng map vừa quét hoặc map GT:

```bash
source env.sh && ./scripts/run_stage.sh 3 --world lab_arena --no-rviz --no-teleop
source env.sh && ./scripts/run_navigation.sh --map maps/lab_arena.yaml   # DWA mac dinh
# TEB:  ./scripts/run_navigation.sh --map maps/lab_arena.yaml --local-planner teb
# map GT: ./scripts/run_navigation.sh
# hoac: rosrun robot_thi_nghiem_description send_nav_goal.py 1.40 1.325 0
```

- Global: **A\*** (`use_dijkstra: false`)
- Local: **DWA** (mặc định) hoặc **TEB** (`--local-planner teb`)
- **Localization (như robot thật):** `odom→base_link` từ odometry robot; `map→odom` từ **AMCL** + `/scan` trên bản đồ. Không dùng ground-truth Gazebo cho điều hướng.
- Tuỳ chọn dạy trôi odom: `--odom-source encoder` (mặc định `plugin`) — xem `config/encoder.yaml` (số **GIẢ ĐỊNH**).

Map dạy học (ổn định): `$(rospack find robot_thi_nghiem_description)/maps/lab_arena_gt.*` — sinh bởi `setup_noetic.sh` / `build_arena_map.py`. Khi chuyển robot thật: giữ AMCL + đổi nguồn `/odom` và `/scan`.

**Note:** lidar/camera mounts are **assumed**; not yet cross-checked against STEP.

## Common issues

| Symptom | Fix |
|---------|-----|
| RViz cửa sổ lệch / biến mất | Config về màn chính; Alt+Tab tìm **rviz** |
| Không thấy **2D Nav Goal** | Dùng `rviz/navigation.rviz` (đã có SetGoal); hoặc Add tool trên toolbar |
| RViz black / TF stuck | Gazebo **Space = pause** → Unpause |
| Gazebo treo lúc start | `export GAZEBO_MODEL_DATABASE_URI=""` (`env.sh`) |
| Thiếu package apt | `./scripts/setup_noetic.sh --install` |
| Mesh LFS pointer | `git lfs pull --include='*.stl'` |
| Teleop bàn phím không chạy | `pip3 install --user pynput`; focus/keyboard grab |
| No GPU | `export LIBGL_ALWAYS_SOFTWARE=1` |

## Packages trong `src/` (workspace)

| Package | Role |
|---------|------|
| `robot_thi_nghiem_description` | Robot thí nghiệm, arena, mapping, navigation configs/scripts |
| `teaching_robot_teleop` | Keyboard teleop (pynput) |
| `teaching_robot_gazebo` | Shared worlds/helpers |
| `robot_description` | Diff-drive demo |
| `x_omni4wd_description` / `x_omni4wd_control` | Omni 4WD demo |

TEB / move_base / gmapping được **clone vào `src/`** bởi `setup_noetic.sh --install` (xem `src_overlay.repos`).

ROS 2 Jazzy: branch [`jazzy`](https://github.com/anhquyentp34/robot-teaching-ws/tree/jazzy).  
Index: branch [`main`](https://github.com/anhquyentp34/robot-teaching-ws).
