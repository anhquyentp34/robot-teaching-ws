#!/usr/bin/env bash
# Lái robot bằng bàn phím (publish /cmd_vel). Focus terminal này khi bấm phím.
set -euo pipefail
SELF="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "$SELF/_env.sh"
# 0.3 m/s, 1.0 rad/s: chậm cho sân 2x2 m. Phím: i , j l k (xem hướng dẫn trong terminal).
exec ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -p speed:=0.3 -p turn:=1.0 -p use_sim_time:=true
