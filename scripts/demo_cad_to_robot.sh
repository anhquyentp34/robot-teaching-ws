#!/usr/bin/env bash
# Minh họa quy trình: CAD URDF → build stage 1/2/3 → gợi ý chạy robot đang dùng.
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
  QUY TRINH: CAD  -->  ROBOT GAZEBO (stage 1 / 2 / 3)
============================================================

  [CAD]  urdf/robot_thi_nghiem.urdf  +  meshes/*.stl
           |
           |  build_gazebo_urdf.py --all
           v
  Stage 1  CAD + caster          (chua /cmd_vel)
  Stage 2  + diff-drive          (/cmd_vel, /odom)
  Stage 3  + lidar + camera      (/scan, /camera)  <-- bai 3-5
           |
           v
  ./scripts/run_stage.sh 1|2|3

  Chi tiet: HUONG_DAN_QUY_TRINH_CAD_SANG_ROBOT.md
============================================================
EOF

if [[ ! -f "$CAD" ]]; then
  echo "Thieu CAD: $CAD" >&2
  exit 1
fi
echo "[1/3] CAD goc: $CAD ($(wc -c <"$CAD") bytes)"

if [[ ! -f "$BUILD_PY" ]]; then
  echo "Thieu script: $BUILD_PY" >&2
  exit 1
fi

echo "[2/3] Sinh stage 1,2,3 (+ encoder) tu CAD ..."
python3 "$BUILD_PY" --all

echo
echo "[3/3] File robot dang dung:"
ls -la "$PKG"/urdf/robot_thi_nghiem_gazebo_stage{1,2,3}.urdf \
       "$PKG"/urdf/robot_thi_nghiem_gazebo_stage{1,2,3}.sdf 2>/dev/null || true

cat <<'EOF'

------------------------------------------------------------
Chay minh hoa (moi lenh 1 terminal, Ctrl-C roi chuyen stage):

  source env.sh
  ./scripts/run_stage.sh 1                 # chi CAD + caster
  ./scripts/run_stage.sh 2                 # + dieu khien
  ./scripts/run_stage.sh 3 --world lab_arena   # + sensor + san lab

Bai 4 mapping (san sach):
  ./scripts/run_stage.sh 3 --world lab_arena --no-rviz

Bai 5 + vat can:
  ./scripts/run_stage.sh 3 --world lab_arena_obstacles --no-rviz --no-teleop
------------------------------------------------------------
EOF
