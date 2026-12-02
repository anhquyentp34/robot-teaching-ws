# Demonstration workflow: from CAD → the robot model in use

Ubuntu 20.04 · ROS Noetic · package `robot_thi_nghiem_description`.

---

## Overview diagram

```text
  [SolidWorks / CAD]
           │  export URDF + STL meshes
           ▼
  urdf/robot_thi_nghiem.urdf          ← original CAD version (committed)
  meshes/base_link_*.stl             ← geometry (Git LFS)
           │
           │  python3 scripts/build_gazebo_urdf.py --all
           │  (setup_noetic.sh also runs this step)
           ▼
  ┌────────────────────────────────────────────────────┐
  │  Stage 1  CAD + caster (passive)                  │
  │    robot_thi_nghiem_gazebo_stage1.{urdf,sdf}       │
  │    → view the model, no /cmd_vel yet               │
  ├────────────────────────────────────────────────────┤
  │  Stage 2  + diff-drive plugin (odom, /cmd_vel)     │
  │    robot_thi_nghiem_gazebo_stage2.{urdf,sdf}       │
  │    → teleop, odometry                              │
  ├────────────────────────────────────────────────────┤
  │  Stage 3  + lidar C1 + camera D436                │
  │    robot_thi_nghiem_gazebo_stage3.{urdf,sdf}       │
  │    (+ copy → robot_thi_nghiem_gazebo.{urdf,sdf})   │
  │    → mapping / navigation (exercises 4–5)          │
  └────────────────────────────────────────────────────┘
           │
           ▼
  ./scripts/run_stage.sh 1|2|3
  → Gazebo spawns the SDF + RViz reads the URDF (same stage)
```

**Key idea:** the CAD only describes geometry. The build script **adds** the caster joints and the Gazebo plugins (motors, lidar, camera), which is what turns it into the simulated robot that actually runs.

---

## Key files

| Role | Path |
|---------|-----------|
| Original CAD | `src/robot_thi_nghiem_description/urdf/robot_thi_nghiem.urdf` |
| Mesh | `src/robot_thi_nghiem_description/meshes/*.stl` |
| Conversion script | `src/robot_thi_nghiem_description/scripts/build_gazebo_urdf.py` |
| Stage 1 / 2 / 3 | `…/urdf/robot_thi_nghiem_gazebo_stage{1,2,3}.{urdf,sdf}` |
| Run the simulation | `./scripts/run_stage.sh <1\|2\|3>` |

The `*_gazebo_stage*` files are **not committed** (gitignored) — each machine regenerates them with the script / `setup_noetic.sh`.

---

## Step-by-step demonstration (in class)

### Step A — View the original CAD (geometry only)

```bash
cd ~/robot-teaching-ws && source env.sh

# Open the CAD URDF in RViz (no Gazebo) — optional:
roslaunch robot_thi_nghiem_description gazebo.launch stage:=1 gui:=false use_rviz:=true start_teleop:=false
# Or simply run stage 1 (already CAD + casters after the build):
./scripts/run_stage.sh 1
```

**Tell the students:** this is the mesh from CAD; the casters have been split into joints so they can swivel; there is **no** motor / lidar plugin yet.

### Step B — Regenerate the 3 stages from CAD (shows the “pipeline”)

```bash
cd ~/robot-teaching-ws && source env.sh

# From CAD → write 3 URDF+SDF sets (+ the stage 3 encoder variant)
python3 src/robot_thi_nghiem_description/scripts/build_gazebo_urdf.py --all

# Check the files that were just created
ls -la src/robot_thi_nghiem_description/urdf/robot_thi_nghiem_gazebo_stage*.{urdf,sdf}
```

**What each stage adds:**

| Stage | Added relative to CAD |
|-------|-----------------|
| 1 | Passive caster (swivel + auxiliary wheel) |
| 2 | Plugin diff-drive → `/cmd_vel`, `/odom`, TF `odom→base_link` |
| 3 | Plugin lidar → `/scan`; depth camera → `/camera/...` |

### Step C — Run the 3 stages one after another (demonstrates the “robot in use”)

```bash
# Use a new terminal each time (or press Ctrl+C and continue)

./scripts/run_stage.sh 1
# Observe: the model stays still; teleop is absent / unusable

./scripts/run_stage.sh 2
# Observe: WASD → the robot moves, /odom changes

./scripts/run_stage.sh 3 --world lab_arena
# Observe: LaserScan in RViz, camera; lab arena
```

### Step D — (Optional) Automated demo via script

```bash
./scripts/demo_cad_to_robot.sh
# Prints the diagram + rebuilds with --all + suggests the commands to run stage 1→3
```

---

## Relation to the lab exercises

| Lab exercise | Stage / file in use |
|---------|-------------------------|
| Exercise 1 | Stage 1 |
| Exercise 2 | Stage 2 |
| Exercises 3–5 | Stage 3 (+ world `lab_arena` / `lab_arena_obstacles`) |

Mapping & navigation do **not** read the CAD directly — they use the **stage 3** robot, which already provides `/scan` and `/odom`.

---

## Teaching notes

1. **URDF** → RViz / `robot_state_publisher` (TF, mesh colors).  
2. **SDF** → Gazebo spawn (physics + sensor plugins; ambient/diffuse colors kept from the URDF).  
3. The lidar/camera positions in the script are **assumed from the CAD bounding box** (mounts not yet checked against STEP) — state this clearly when asked about “real measurements”.  
4. Changing the CAD: replace `robot_thi_nghiem.urdf` + meshes → re-run `build_gazebo_urdf.py --all` → `run_stage.sh`.  
5. **Camera:**  
   - **Sim (stage 3 default):** PAL Gazebo plugin `librealsense_gazebo_plugin.so` → topics `/camera/color/...`, `/camera/depth/...` (openni is no longer used). Requires building the `realsense_gazebo_plugin` package with `catkin_make` in the workspace.  
   - **Real USB camera:** `./scripts/run_realsense.sh` or `./scripts/run_stage.sh 3 --use-realsense` (model `*_realsense`). The D436 needs librealsense ≥ 2.57.7; apt on Noetic usually ships 2.50 (fine for D435/D435i).
