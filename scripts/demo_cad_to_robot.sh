#!/usr/bin/env bash
# Demonstrates the workflow: CAD URDF → build stage 1/2/3 → suggests commands to run the robot.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"
PKG="$REPO_ROOT/src/robot_thi_nghiem_description"
BUILD_PY="$PKG/scripts/build_gazebo_urdf.py"
CAD="$PKG/urdf/robot_thi_nghiem.urdf"

if [[ -f "$REPO_ROOT/env.sh" ]]; then
  # shellcheck source=/dev/null
  source "$REPO_ROOT/env.sh"
fi

cat <<'EOF'
============================================================
  WORKFLOW: CAD  -->  GAZEBO ROBOT (stage 1 / 2 / 3)
============================================================

  [CAD]  urdf/robot_thi_nghiem.urdf  +  meshes/*.stl
           |
           |  build_gazebo_urdf.py --all
           v
  Stage 1  CAD + caster          (no /cmd_vel yet)
  Stage 2  + diff-drive          (/cmd_vel, /odom)
  Stage 3  + lidar + camera      (/scan, /camera)  <-- exercises 3-5
           |
           v
  ./scripts/run_stage.sh 1|2|3

  Details: CAD_TO_ROBOT_WORKFLOW.md
============================================================
EOF

if [[ ! -f "$CAD" ]]; then
  echo "Missing CAD: $CAD" >&2
  exit 1
fi
echo "[1/3] Original CAD: $CAD ($(wc -c <"$CAD") bytes)"

if [[ ! -f "$BUILD_PY" ]]; then
  echo "Missing script: $BUILD_PY" >&2
  exit 1
fi

echo "[2/3] Generating stage 1,2,3 (+ encoder) from CAD ..."
python3 "$BUILD_PY" --all

echo
echo "[3/3] Robot files in use:"
ls -la "$PKG"/urdf/robot_thi_nghiem_gazebo_stage{1,2,3}.urdf \
       "$PKG"/urdf/robot_thi_nghiem_gazebo_stage{1,2,3}.sdf 2>/dev/null || true

cat <<'EOF'

------------------------------------------------------------
Demo run (one command per terminal; Ctrl-C, then switch stage):

  source env.sh
  ./scripts/run_stage.sh 1                 # CAD + casters only
  ./scripts/run_stage.sh 2                 # + control
  ./scripts/run_stage.sh 3 --world lab_arena   # + sensors + lab arena

Exercise 4 mapping (clean arena):
  ./scripts/run_stage.sh 3 --world lab_arena --no-rviz

Exercise 5 + obstacles:
  ./scripts/run_stage.sh 3 --world lab_arena_obstacles --no-rviz --no-teleop
------------------------------------------------------------
EOF
