# Hướng dẫn chạy robot-teaching-ws trên Ubuntu 24.04 + ROS 2 Jazzy

Nhánh `jazzy` = bản song song với nhánh `noetic` (Ubuntu 20.04), cùng robot CAD, cùng sân lab 2×2 m,
cùng 5 bài lab. Khác nhau về công nghệ: **Gazebo Harmonic (gz-sim)** thay Gazebo Classic,
**slam_toolbox** thay gmapping, **Nav2** thay move_base.

## 1. Cài đặt (một lần)

Yêu cầu: Ubuntu **24.04**, ROS 2 **Jazzy** (đã thêm apt source ROS 2 — xem
<https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html>), có `git` + `git-lfs`.

```bash
git clone -b jazzy https://github.com/anhquyentp34/robot-teaching-ws.git
cd robot-teaching-ws
./scripts/setup_jazzy.sh        # apt install + git lfs pull (mesh STL) + colcon build
```

`setup_jazzy.sh --skip-apt` nếu đã cài gói; `--regen` để sinh lại URDF/world từ CAD / `arena.yaml`.
Mỗi terminal mới **không cần source gì thêm** — các script `run_*.sh` tự source ROS + `install/`.
(Muốn gõ `ros2 ...` tay: `source /opt/ros/jazzy/setup.bash && source install/setup.bash`.)

## 2. Năm bài lab

| Bài | Nội dung | Lệnh |
|-----|----------|------|
| 1 | CAD + caster (RViz, bánh đỡ xoay) | `./scripts/run_stage.sh 1` |
| 2 | + diff-drive, odom, TF | `./scripts/run_stage.sh 2` rồi `./scripts/run_teleop.sh` ở terminal khác |
| 3 | + lidar C1 + camera D436 | `./scripts/run_stage.sh 3 --world lab_arena` |
| 4 | Mapping (slam_toolbox) | xem 2.1 |
| 5 | Navigation Nav2 (AMCL + A* + RPP, thay TEB) | xem 2.2 |

### 2.1 Bài 4 — Mapping (mô hình DiffBot: T1 không RViz, T2 mở RViz map)

```bash
# Terminal 1 — Gazebo sân SẠCH (không vật cản), KHÔNG mở RViz
./scripts/run_stage.sh 3 --world lab_arena --no-rviz
# Terminal 2 — slam_toolbox + RViz mapping (Fixed Frame=map, Map=/map)
./scripts/run_mapping.sh
# Terminal 3 — lái robot quanh sân (focus terminal này khi bấm phím)
./scripts/run_teleop.sh
# Khi map đủ đẹp, Terminal 4 — lưu map
mkdir -p maps && ros2 run nav2_map_server map_saver_cli -f maps/lab_arena
```

### 2.2 Bài 5 — Navigation (nhớ TẮT mapping và teleop)

```bash
# Terminal 1 — có thể dùng world có vật cản
./scripts/run_stage.sh 3 --world lab_arena_obstacles --no-rviz
# Terminal 2 — Nav2 với map vừa quét (bỏ --map để dùng map GT có sẵn trong package)
./scripts/run_navigation.sh --map maps/lab_arena.yaml
# Controller mặc định = rpp (Regulated Pure Pursuit, chỉ đi tiến — thay TEB của Noetic).
# Có thêm dwb (tương đương DWA) nhưng còn thử nghiệm, có thể đứng yên khi robot quay lưng với đường đi:
./scripts/run_navigation.sh --map maps/lab_arena.yaml --controller dwb
```

Trong RViz: nút **2D Goal Pose** để đặt đích (Fixed Frame = `map`). Thử không cần RViz:

```bash
ros2 run robot_thi_nghiem_description send_nav_goal.py 1.45 1.325 0.0
```

Một lệnh cho cả hai (Gazebo + Nav2 + RViz): `./scripts/run_lab_nav.sh [lab_arena|lab_arena_obstacles] [rpp|dwb]`.

Lưu ý world `lab_arena_obstacles`: hộp `obs_small_4` nằm tại (1.55, 0.35) — đừng đặt đích bên trong hộp (vd dùng đích (1.25, 0.33)).

## 3. Hai world lab

| World | Cấu hình | Dùng cho |
|-------|----------|----------|
| `lab_arena` | `config/arena.yaml` (không vật cản) | bài 4 |
| `lab_arena_obstacles` | `config/arena_obstacles.yaml` (4 hộp 0.15×0.15×0.50 m) | bài 5 |
| `default` | `worlds/floor.sdf` (sàn + vật cản mẫu) | bài 1–3 |

Đổi kích thước sân → sửa yaml rồi `python3 src/robot_thi_nghiem_description/scripts/build_world.py`
(xem `--help`; file `.sdf` sinh ra được commit sẵn nên người dùng không cần chạy lại).

## 4. Khác biệt so với Noetic

| Noetic (20.04) | Jazzy (24.04) |
|----------------|---------------|
| Gazebo Classic + `libgazebo_ros_*` | gz-sim Harmonic + `ros_gz_bridge` (`gazebo.launch.py`) |
| `build_gazebo_urdf.py` (URDF + SDF) | `build_gz_urdf.py` (chỉ URDF; plugin gz-sim: DiffDrive, JointStatePublisher, gpu_lidar, camera) |
| gmapping | slam_toolbox (`config/slam_toolbox.yaml`) |
| map_server + AMCL + move_base | Nav2 (`config/nav2_params.yaml` = RPP, `nav2_params_dwb.yaml` = DWB) |
| DWA / **TEB** | **RPP** (mặc định, `allow_reversing=false`) hoặc DWB (thử nghiệm) — Jazzy không có TEB |
| Camera plugin PAL RealSense (color/depth/infra) | gz `camera` + `depth_camera` (color + depth + points), không infra |
| Lidar quét 0…2π | quét −π…π |
| `map_saver` | `nav2_map_server map_saver_cli` |

Topic chính (giống Noetic): `/scan`, `/odom`, `/cmd_vel`, `/tf`, `/joint_states`,
`/camera/color/image_raw`, `/camera/depth/image_raw`, `/camera/depth/image_raw/points`.

## 5. Đã kiểm thử gì (và chưa)

Kiểm thử tự động trong Docker `ros:jazzy` (Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic 8.15, render phần mềm, **không GPU, không xem cửa sổ**):

- URDF stage 1/2/3 và 3 world: `gz sdf -k` hợp lệ; stage 1/2/3 spawn được; mesh CAD nạp đúng.
- Topic có dữ liệu: `/scan` (frame `lidar_link`), `/odom`, `/tf` (odom→base_link), `/joint_states` (6 khớp), camera color + depth + points.
- Lái `/cmd_vel` 0.2 m/s → robot đi thẳng (lệch y ≈ 0), caster không kéo lệch.
- slam_toolbox tạo `/map` (2 cm/ô) và TF map→odom.
- Nav2 + RPP: đích (1.5, 0.33) trong hành lang dưới của `lab_arena` → **SUCCEEDED**; đích (1.25, 0.33) trong `lab_arena_obstacles` → **SUCCEEDED**.
- RViz2: 5 file `.rviz` nạp không lỗi plugin/YAML (trên Xvfb).
- Chưa kiểm: cửa sổ Gazebo GUI + RViz2 trên màn hình thật, GPU thật, `setup_jazzy.sh` bước apt (script chỉ kiểm cú pháp), DWB chưa ổn.
  Nếu gặp lỗi ở các phần này trên máy của bạn, hãy mở issue trên GitHub kèm log và cấu hình máy.

## 6. Xử lý sự cố

| Triệu chứng | Cách xử lý |
|-------------|-----------|
| `Không thấy /opt/ros/jazzy` | Cài ROS 2 Jazzy trước (mục 1) |
| Mesh trắng / robot không hiện, STL "version https://git-lfs" | `git lfs install && git lfs pull`, build lại |
| Gazebo/RViz không lên cửa sổ trên Wayland | `export QT_QPA_PLATFORM=xcb` rồi chạy lại, hoặc đăng nhập phiên "Ubuntu on Xorg" |
| Máy không có GPU / chạy qua SSH/Docker | `ros2 launch robot_thi_nghiem_description gazebo.launch.py stage:=3 world:=lab_arena gui:=false use_rviz:=false headless_rendering:=true` |
| Sim chậm (RTF thấp), `/scan` ≪ 10 Hz | Render phần mềm (không GPU): camera 640×480 là phần nặng nhất (đo trong Docker: RTF ≈ 0.1 khi bật camera, ≈ 1 khi tắt). Có GPU thì bình thường. Bài mapping/nav chỉ cần lidar |
| RViz không thấy Map | Terminal 1 phải `--no-rviz`; Fixed Frame = `map`; chờ SLAM tạo `/map` sau khi robot di chuyển vài chục cm |
| Nav2 "Timed out waiting for transform" lúc khởi động | Bình thường vài giây đầu (chờ AMCL đặt pose). Nếu kéo dài: kiểm tra đang không chạy `slam_toolbox` |
| Robot không đi khi Nav2 chạy | Đang chạy `run_teleop.sh` đè `/cmd_vel` — tắt teleop |
| Muốn xem topic gz gốc | `gz topic -l`, `gz topic -e -t /scan` |
