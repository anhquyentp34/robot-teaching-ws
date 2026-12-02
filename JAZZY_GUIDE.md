# Guide: running robot-teaching-ws on Ubuntu 24.04 + ROS 2 Jazzy

The `jazzy` branch is a parallel version of the `noetic` branch (Ubuntu 20.04): the same CAD robot, the same 2×2 m lab arena,
and the same 5 labs. The difference is the technology stack: **Gazebo Harmonic (gz-sim)** replaces Gazebo Classic,
**slam_toolbox** replaces gmapping, and **Nav2** replaces move_base.

## 1. Installation (one time)

Requirements: Ubuntu **24.04**, ROS 2 **Jazzy** (with the ROS 2 apt source already added — see
<https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html>), plus `git` and `git-lfs`.

```bash
git clone -b jazzy https://github.com/anhquyentp34/robot-teaching-ws.git
cd robot-teaching-ws
./scripts/setup_jazzy.sh        # apt install + git lfs pull (STL meshes) + colcon build
```

Use `setup_jazzy.sh --skip-apt` if the packages are already installed, and `--regen` to regenerate the URDF/world files from the CAD / `arena.yaml`.
In every new terminal you **do not need to source anything** — the `run_*.sh` scripts source ROS + `install/` themselves.
(To type `ros2 ...` commands by hand: `source /opt/ros/jazzy/setup.bash && source install/setup.bash`.)

## 2. The five labs

| Lab | Content | Command |
|-----|---------|---------|
| 1 | CAD + caster (RViz, swivel caster wheel) | `./scripts/run_stage.sh 1` |
| 2 | + diff-drive, odom, TF | `./scripts/run_stage.sh 2`, then `./scripts/run_teleop.sh` in another terminal |
| 3 | + C1 lidar + D436 camera | `./scripts/run_stage.sh 3 --world lab_arena` |
| 4 | Mapping (slam_toolbox) | see 2.1 |
| 5 | Nav2 navigation (AMCL + A* + RPP, replaces TEB) | see 2.2 |

### 2.1 Lab 4 — Mapping (DiffBot model: T1 without RViz, T2 opens the RViz map)

```bash
# Terminal 1 — Gazebo with the CLEAN arena (no obstacles), do NOT open RViz
./scripts/run_stage.sh 3 --world lab_arena --no-rviz
# Terminal 2 — slam_toolbox + mapping RViz (Fixed Frame=map, Map=/map)
./scripts/run_mapping.sh
# Terminal 3 — drive the robot around the arena (keep this terminal focused when pressing keys)
./scripts/run_teleop.sh
# When the map looks good enough, Terminal 4 — save the map
mkdir -p maps && ros2 run nav2_map_server map_saver_cli -f maps/lab_arena
```

### 2.2 Lab 5 — Navigation (remember to STOP mapping and teleop)

```bash
# Terminal 1 — you can use the world with obstacles
./scripts/run_stage.sh 3 --world lab_arena_obstacles --no-rviz
# Terminal 2 — Nav2 with the map you just scanned (omit --map to use the GT map shipped in the package)
./scripts/run_navigation.sh --map maps/lab_arena.yaml
# Default controller = rpp (Regulated Pure Pursuit, forward-only — replaces Noetic's TEB).
# There is also dwb (equivalent to DWA), but it is experimental and may stand still when the robot faces away from the path:
./scripts/run_navigation.sh --map maps/lab_arena.yaml --controller dwb
```

In RViz: use the **2D Goal Pose** button to set the goal (Fixed Frame = `map`). To try it without RViz:

```bash
ros2 run robot_thi_nghiem_description send_nav_goal.py 1.45 1.325 0.0
```

One command for everything (Gazebo + Nav2 + RViz): `./scripts/run_lab_nav.sh [lab_arena|lab_arena_obstacles] [rpp|dwb]`.

Note for the `lab_arena_obstacles` world: the box `obs_small_4` sits at (1.55, 0.35) — do not place the goal inside the box (e.g. use goal (1.25, 0.33)).

## 3. The two lab worlds

| World | Configuration | Used for |
|-------|---------------|----------|
| `lab_arena` | `config/arena.yaml` (no obstacles) | lab 4 |
| `lab_arena_obstacles` | `config/arena_obstacles.yaml` (4 boxes of 0.15×0.15×0.50 m) | lab 5 |
| `default` | `worlds/floor.sdf` (floor + sample obstacles) | labs 1–3 |

To change the arena size, edit the yaml and then run `python3 src/robot_thi_nghiem_description/scripts/build_world.py`
(see `--help`; the generated `.sdf` files are committed, so users do not need to rerun this).

## 4. Differences from Noetic

| Noetic (20.04) | Jazzy (24.04) |
|----------------|---------------|
| Gazebo Classic + `libgazebo_ros_*` | gz-sim Harmonic + `ros_gz_bridge` (`gazebo.launch.py`) |
| `build_gazebo_urdf.py` (URDF + SDF) | `build_gz_urdf.py` (URDF only; gz-sim plugins: DiffDrive, JointStatePublisher, gpu_lidar, camera) |
| gmapping | slam_toolbox (`config/slam_toolbox.yaml`) |
| map_server + AMCL + move_base | Nav2 (`config/nav2_params.yaml` = RPP, `nav2_params_dwb.yaml` = DWB) |
| DWA / **TEB** | **RPP** (default, `allow_reversing=false`) or DWB (experimental) — Jazzy has no TEB |
| PAL RealSense camera plugin (color/depth/infra) | gz `camera` + `depth_camera` (color + depth + points), no infra |
| Lidar scans 0…2π | scans −π…π |
| `map_saver` | `nav2_map_server map_saver_cli` |

Main topics (same as Noetic): `/scan`, `/odom`, `/cmd_vel`, `/tf`, `/joint_states`,
`/camera/color/image_raw`, `/camera/depth/image_raw`, `/camera/depth/image_raw/points`.

## 5. What has been tested (and what has not)

Automated testing in Docker `ros:jazzy` (Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic 8.15, software rendering, **no GPU, no window viewing**):

- URDF stage 1/2/3 and the 3 worlds: `gz sdf -k` passes; stage 1/2/3 spawn successfully; the CAD meshes load correctly.
- Topics carry data: `/scan` (frame `lidar_link`), `/odom`, `/tf` (odom→base_link), `/joint_states` (6 joints), camera color + depth + points.
- Driving `/cmd_vel` at 0.2 m/s → the robot goes straight (y drift ≈ 0), the caster does not pull it off course.
- slam_toolbox produces `/map` (2 cm/cell) and the TF map→odom.
- Nav2 + RPP: goal (1.5, 0.33) in the lower corridor of `lab_arena` → **SUCCEEDED**; goal (1.25, 0.33) in `lab_arena_obstacles` → **SUCCEEDED**.
- RViz2: the 5 `.rviz` files load without plugin/YAML errors (on Xvfb).
- Not tested: the Gazebo GUI window + RViz2 on a real display, a real GPU, the apt step of `setup_jazzy.sh` (the script was only syntax-checked), and DWB is not yet stable.
  If you run into problems in these areas on your machine, please open a GitHub issue with the logs and your machine configuration.

## 6. Troubleshooting

| Symptom | Fix |
|---------|-----|
| `/opt/ros/jazzy not found` | Install ROS 2 Jazzy first (section 1) |
| White meshes / robot not shown, STL contains "version https://git-lfs" | `git lfs install && git lfs pull`, then rebuild |
| Gazebo/RViz window does not appear on Wayland | `export QT_QPA_PLATFORM=xcb` and run again, or log in with the "Ubuntu on Xorg" session |
| Machine without a GPU / running over SSH/Docker | `ros2 launch robot_thi_nghiem_description gazebo.launch.py stage:=3 world:=lab_arena gui:=false use_rviz:=false headless_rendering:=true` |
| Slow sim (low RTF), `/scan` ≪ 10 Hz | Software rendering (no GPU): the 640×480 camera is the heaviest part (measured in Docker: RTF ≈ 0.1 with the camera on, ≈ 1 with it off). With a GPU it is normal. The mapping/nav labs only need the lidar |
| RViz does not show the Map | Terminal 1 must use `--no-rviz`; Fixed Frame = `map`; wait for SLAM to create `/map` after the robot has moved a few tens of cm |
| Nav2 "Timed out waiting for transform" at startup | Normal for the first few seconds (waiting for AMCL to set the pose). If it persists: check that `slam_toolbox` is not running |
| Robot does not move while Nav2 is running | `run_teleop.sh` is running and overriding `/cmd_vel` — stop teleop |
| Want to see the raw gz topics | `gz topic -l`, `gz topic -e -t /scan` |
