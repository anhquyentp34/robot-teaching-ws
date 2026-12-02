# Robot teaching workspace — ROS 2 Jazzy branch

**Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic (gz-sim).** Bản song song với nhánh
[`noetic`](https://github.com/anhquyentp34/robot-teaching-ws/tree/noetic) (Ubuntu 20.04): cùng robot CAD thí nghiệm,
cùng sân lab 2×2 m, cùng 5 bài lab (CAD → diff-drive → sensor → mapping → navigation).

Hướng dẫn đầy đủ: **[`HUONG_DAN_JAZZY.md`](HUONG_DAN_JAZZY.md)**.

## Chạy nhanh (đồng nghiệp trên Ubuntu 24.04)

```bash
git clone -b jazzy https://github.com/anhquyentp34/robot-teaching-ws.git
cd robot-teaching-ws
./scripts/setup_jazzy.sh                 # apt + git lfs pull (mesh) + colcon build

./scripts/run_stage.sh 3 --world lab_arena            # bài 1-3: Gazebo + RViz2
./scripts/run_teleop.sh                               # terminal khác: lái robot
```

Bài 4 (mapping) và bài 5 (navigation):

```bash
./scripts/run_stage.sh 3 --world lab_arena --no-rviz  # T1
./scripts/run_mapping.sh                              # T2: slam_toolbox + RViz2 map
ros2 run nav2_map_server map_saver_cli -f maps/lab_arena

./scripts/run_stage.sh 3 --world lab_arena_obstacles --no-rviz   # T1 (tắt mapping/teleop)
./scripts/run_navigation.sh --map maps/lab_arena.yaml            # T2: Nav2 + RViz2
```

Chỉ xem robot trong RViz2 (không Gazebo): `ros2 launch robot_thi_nghiem_description display.launch.py stage:=1`.

## Nội dung

| Thành phần | Vị trí |
|------------|--------|
| URDF stage 1/2/3 (gz-sim) | `src/robot_thi_nghiem_description/urdf/` (sinh bởi `scripts/build_gz_urdf.py --all`) |
| World lab (sạch / vật cản) | `src/robot_thi_nghiem_description/worlds/*.sdf` (sinh bởi `scripts/build_world.py`) |
| Launch | `gazebo.launch.py`, `display.launch.py`, `mapping.launch.py`, `navigation.launch.py` |
| Cấu hình SLAM / Nav2 | `config/slam_toolbox.yaml`, `config/nav2_params.yaml` (RPP, mặc định), `config/nav2_params_dwb.yaml` (thử nghiệm) |
| RViz2 | `rviz/stage{1,2,3}.rviz`, `mapping.rviz`, `navigation.rviz` |
| Map GT | `maps/lab_arena_gt.{yaml,pgm}` |
| Script chạy | `scripts/run_stage.sh`, `run_mapping.sh`, `run_navigation.sh`, `run_teleop.sh`, `run_lab_nav.sh` |

## Lưu ý

- Mesh STL lưu bằng **Git LFS**: cần `git lfs pull` (setup script tự làm).
- Jazzy không có TEB → bài 5 dùng **RPP** (Regulated Pure Pursuit, chỉ đi tiến, thay TEB — đã kiểm thử). DWB (tương đương DWA) còn thử nghiệm.
- Gazebo Harmonic cần OpenGL; máy không GPU/màn hình xem mục "Xử lý sự cố" trong hướng dẫn.
- Đã kiểm thử tự động trong Docker `ros:jazzy` (headless): xem mục "Đã kiểm thử gì" trong hướng dẫn. Chưa thử trên máy 24.04 thật có màn hình/GPU.
- Nhánh `noetic` chứa thêm: encoder_sim, RealSense USB thật, script demo/quay video (chưa port sang Jazzy).
