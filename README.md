# Robot teaching workspace — ROS Noetic

Ubuntu 20.04 + ROS Noetic + Gazebo Classic. Experimental robot: `robot_thi_nghiem_description`.

## Quick start

```bash
git clone -b noetic https://github.com/anhquyentp34/robot-teaching-ws.git
cd robot-teaching-ws
./scripts/setup_noetic.sh          # add --install to apt-install missing deps
source env.sh
./scripts/run_stage.sh 3           # Gazebo + RViz, full sensors
```

Requirements: Ubuntu 20.04, ROS Noetic under `/opt/ros/noetic`, Git LFS for meshes.

## Stages

| Stage | Content |
|-------|---------|
| **1** | CAD + casters in RViz/Gazebo (no `/cmd_vel`, `/odom`, `/scan`) |
| **2** | + differential drive (`/cmd_vel`, `/odom`) |
| **3** | + lidar C1 + depth camera D436 + obstacle world (default) |

```bash
./scripts/run_stage.sh 1
./scripts/run_stage.sh 2
./scripts/run_stage.sh 3
./scripts/run_demo.sh              # forward/back/spin + circle R=1 m
```

**Note:** lidar/camera mounts in the URDF are **assumed** placements; they are **not** yet cross-checked against the mechanical STEP.

## Common issues

| Symptom | Fix |
|---------|-----|
| RViz “không lên” / cửa sổ biến mất | Config cũ đặt cửa sổ ở `X=3840` (màn 3). Bản hiện tại đã đưa về màn chính. Nếu vẫn lệch: Alt+Tab tìm **rviz**, hoặc mở lại: `rviz -d $(rospack find robot_thi_nghiem_description)/rviz/stage3.rviz` |
| RViz black / TF stuck | Gazebo **Space = pause** stops `/clock`. Unpause. |
| Gazebo hangs at startup | `export GAZEBO_MODEL_DATABASE_URI=""` (set by `env.sh`) |
| `rospack` / launch cannot find package | Re-run `./scripts/setup_noetic.sh` and `source env.sh` |
| Meshes tiny / “version https://git-lfs…” | Install `git-lfs`, then `git lfs pull --include='*.stl'` (setup does this) |
| Missing apt packages | Setup prints `sudo apt install ...`, or `./scripts/setup_noetic.sh --install` |
| No GPU / bad GL | `export LIBGL_ALWAYS_SOFTWARE=1` before `run_stage.sh` |

## Packages under `src/`

| Package | Role |
|---------|------|
| `robot_thi_nghiem_description` | Experimental robot (stages 1–3) |
| `teaching_robot_teleop` | Keyboard teleop |
| `teaching_robot_gazebo` | Shared worlds/helpers |
| `robot_description` | Diff-drive demo |
| `x_omni4wd_description` / `x_omni4wd_control` | Omni 4WD demo |

ROS 2 Jazzy: branch [`jazzy`](https://github.com/anhquyentp34/robot-teaching-ws/tree/jazzy).  
Index: branch [`main`](https://github.com/anhquyentp34/robot-teaching-ws).
