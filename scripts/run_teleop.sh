#!/usr/bin/env bash
# Drive the robot from the keyboard (publishes /cmd_vel). Keep this terminal focused while pressing keys.
set -euo pipefail
SELF="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "$SELF/_env.sh"
# 0.3 m/s, 1.0 rad/s: slow, suited to the 2x2 m arena. Keys: i , j l k (see the on-screen help in the terminal).
exec ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -p speed:=0.3 -p turn:=1.0 -p use_sim_time:=true
