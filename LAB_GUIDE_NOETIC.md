# Lab exercises guide — robot-teaching-ws (ROS Noetic)

Ubuntu 20.04 · ROS Noetic · Gazebo Classic · branch `noetic`.

Lesson design follows DiffBot: **one purpose-built RViz per step**; mapping/navigation **do not** share the stage RViz.

**CAD → robot workflow in use:** [`CAD_TO_ROBOT_WORKFLOW.md`](CAD_TO_ROBOT_WORKFLOW.md)  
(`./scripts/demo_cad_to_robot.sh` — prints the diagram + rebuilds stage 1/2/3)

---

## Cheat sheet — annotated commands

### 0. Setup (once per machine)

```bash
# Clone the correct Noetic branch (covers exercises 1→5)
git clone -b noetic https://github.com/anhquyentp34/robot-teaching-ws.git
cd robot-teaching-ws

# Install apt packages + clone navigation/gmapping/TEB into src/ + LFS meshes + catkin_make
./scripts/setup_noetic.sh --install

# Load ROS + workspace (required in every new terminal)
source env.sh
```

### Every time you open a new terminal

```bash
cd ~/robot-teaching-ws && source env.sh   # enter the repo + load the ROS environment
```

---

### Exercise 1 — CAD (no control yet)

```bash
./scripts/run_stage.sh 1
# → Gazebo + RViz stage1
# Has: model, casters, TF
# Does not have: /cmd_vel, /odom, /scan
```

---

### Exercise 2 — Differential drive + teleop

```bash
./scripts/run_stage.sh 2
# → Gazebo + RViz + keyboard teleop
# Has: /cmd_vel, /odom
# Drive: focus the teleop window — W/S forward/back, A/D rotate
```

---

### Exercise 3 — Lidar + camera (+ lab arena)

```bash
# Stage 3 on an empty floor (floor.world)
./scripts/run_stage.sh 3
# → provides /scan (C1 lidar) + depth camera

# Stage 3 in the 2×2 m lab arena, ~0.60 m corridors (NO obstacles — mapping exercise)
./scripts/run_stage.sh 3 --world lab_arena
# --world lab_arena: worlds/lab_arena.world (config/arena.yaml)

# Same arena + 4 obstacles 0.50 m tall (navigation exercise / TEB obstacle-avoidance demo)
./scripts/run_stage.sh 3 --world lab_arena_obstacles
# --world lab_arena_obstacles: worlds/lab_arena_obstacles.world
```

---

### Exercise 4 — Mapping (gmapping)

Following DiffBot: **T1 without RViz**, **only T2 opens the map RViz**.

```bash
# --- Terminal 1: simulation + driving (do NOT open RViz) ---
./scripts/run_stage.sh 3 --world lab_arena --no-rviz
# --world lab_arena: CLEAN arena (no obstacles) for building the map
# --no-rviz: avoids two RViz windows when T2 opens mapping.rviz
# Focus T1 to teleoperate (WASD)

# --- Terminal 2: SLAM + RViz showing /map ---
./scripts/run_mapping.sh
# Runs slam_gmapping + RViz mapping.rviz (Fixed Frame=map, Map=/map)
# Drive the robot around the arena in T1 until the map looks good

# --- Terminal 3: save the map ---
mkdir -p maps                              # local map directory (not committed)
rosrun map_server map_saver -f maps/lab_arena
# → maps/lab_arena.pgm + maps/lab_arena.yaml

# (Optional) auto-explore the arena
# rosrun robot_thi_nghiem_description auto_explore_arena.py
```

**Before exercise 5:** press `Ctrl+C` in Terminal 2 to stop gmapping (avoids a `map→odom` TF conflict with AMCL).

---

### Exercise 5 — Navigation (AMCL + A* + DWA/TEB)

Teleop **overrides** move_base's `/cmd_vel` → exercise 5 uses `--no-teleop`.

```bash
# --- Terminal 1: Gazebo, no RViz, no teleop ---
# Clean arena (same map as exercise 4):
./scripts/run_stage.sh 3 --world lab_arena --no-rviz --no-teleop
# Or arena + obstacles (seen by lidar/local costmap; the static map is still the exercise 4 map):
# ./scripts/run_stage.sh 3 --world lab_arena_obstacles --no-rviz --no-teleop
# --no-teleop: required when running move_base

# --- Terminal 2: navigation on the map you just scanned (DWA by default) ---
./scripts/run_navigation.sh --map maps/lab_arena.yaml
# --map: use the exercise 4 map (without it, the ground-truth map shipped in the package is used)
# AMCL + A* + DWA + RViz navigation.rviz
# RViz: Fixed Frame=map → toolbar "2D Nav Goal"

# --- Terminal 2 (alternative): use TEB instead of DWA ---
./scripts/run_navigation.sh --map maps/lab_arena.yaml --local-planner teb
# --local-planner teb: TEB trajectories (configured to prefer forward motion and limit reversing)

# Stable GT map (no need to scan in exercise 4)
# ./scripts/run_navigation.sh

# Send a goal from the command line (x y yaw_rad in the map frame)
# rosrun robot_thi_nghiem_description send_nav_goal.py 1.40 1.325 0
```

---

### One-command demo

```bash
./scripts/run_lab_nav.sh
# Gazebo lab_arena stage3 + AMCL + move_base (GT map) + RViz — quick demo
```

---

## Details per exercise

### 0. Setup

`--install` installs apt packages, clones the overlays (`navigation`, `gmapping`, `teb_local_planner`, …), generates the URDF/world/GT map, then runs `catkin_make`.

### Exercise 1

| Has | Does not have |
|-----|---------------|
| Model, static TF | `/cmd_vel`, `/odom`, `/scan` |

### Exercise 2

Focus the teleop window: `W/S` forward/back, `A/D` rotate, arrow keys do the same.

### Exercise 3

The arena is generated from `src/robot_thi_nghiem_description/config/arena.yaml` (`build_world.py` / setup).

Two lab worlds:

| World | Used for | Config |
|-------|----------|--------|
| `lab_arena` | Exercise 4 mapping (clean arena) | `arena.yaml` |
| `lab_arena_obstacles` | Exercise 5 / obstacle-avoidance demo | `arena_obstacles.yaml` |

Regenerate the world files:

```bash
python3 src/robot_thi_nghiem_description/scripts/build_world.py
python3 src/robot_thi_nghiem_description/scripts/build_world.py \
  --yaml src/robot_thi_nghiem_description/config/arena_obstacles.yaml \
  --out src/robot_thi_nghiem_description/worlds/lab_arena_obstacles.world
```

### Exercise 4

- T1: Gazebo + teleop, no RViz  
- T2: gmapping + `mapping.rviz`  
- T3: `map_saver`

### Exercise 5

- TF: `odom→base_link` from odometry; `map→odom` from **AMCL** + `/scan`
- Global: **A\*** · Local: **DWA** (default) or **TEB**
- TEB reverse avoidance: `allow_init_with_backwards_motion: false`, `max_vel_x_backwards: 0.0`, `weight_kinematics_forward_drive: 1000` in `config/teb_local_planner_params.yaml`

---

## Quick checks

| Topic / node | Expected |
|--------------|----------|
| `/scan` | ~10 Hz (stage 3) |
| `/odom` | pose changes while driving |
| `/map` (exercise 4) | published by gmapping |
| `/amcl_pose` (exercise 5) | near the spawn pose after the pose is set |
| `/move_base` | receives the 2D Nav Goal |
| No `robot_keyboard_teleop` during navigation | avoids overriding `/cmd_vel` |

---

## Common issues

| Symptom | Fix |
|---------|-----|
| Two RViz windows (mapping) | T1 uses `--no-rviz`; only T2 opens the mapping RViz |
| No map visible during SLAM | Fixed Frame=`map`, Map display topic=`/map` |
| `roslaunch` XML error "invalid token" | XML comments must **not** contain `--` |
| Robot does not move despite a Nav Goal | `rosnode kill /robot_keyboard_teleop` or run T1 with `--no-teleop` |
| TEB drives in reverse | Restart navigation with TEB (the yaml file already enforces forward driving); or use `rqt_reconfigure` |
| RViz black / TF stuck | Gazebo is paused → Unpause (Space) |
| Missing packages | `./scripts/setup_noetic.sh --install` |

---

## Main scripts

| Script | Role |
|--------|------|
| `scripts/setup_noetic.sh` | Install + build |
| `scripts/run_stage.sh` | Exercises 1–3 (`--world`, `--no-rviz`, `--no-teleop`) |
| `scripts/run_mapping.sh` | Exercise 4 gmapping + map RViz |
| `scripts/run_navigation.sh` | Exercise 5 AMCL + move_base (`--map`, `--local-planner`) |
| `scripts/run_lab_nav.sh` | One-command demo |

Main package: `src/robot_thi_nghiem_description/`.

---

## ROS 2 Jazzy (Ubuntu 24.04) — scaffold only

The `jazzy` branch does **not** yet have the full exercises 4–5. On a 24.04 machine:

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone -b jazzy https://github.com/anhquyentp34/robot-teaching-ws.git   # Jazzy branch
cd ~/ros2_ws
git -C src/robot-teaching-ws lfs pull   # fetch the STL meshes
source /opt/ros/jazzy/setup.bash        # load ROS 2 Jazzy
colcon build --symlink-install          # build the workspace
source install/setup.bash               # load the freshly built packages
ros2 launch robot_thi_nghiem_description display.launch.py stage:=1
# stage:=1|2|3 — mainly RViz2; the full gz-sim plugins are not ported yet
```
