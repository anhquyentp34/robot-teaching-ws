#!/usr/bin/env bash
# Ghi demo Gazebo + RViz sensors (ROS1/Noetic) thành một MP4 ghép ngang.
set -Eeuo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
PKG="robot_thi_nghiem_description"
OUT_DIR="${ROOT}/videos"
OUT="${OUT_DIR}/sensors_demo_$(date +%Y%m%d_%H%M%S).mp4"
LAUNCH_PID=""
RVIZ_PID=""
FFMPEG_PID=""

need() { command -v "$1" >/dev/null 2>&1 || { echo "Thiếu lệnh: $1" >&2; exit 1; }; }
for c in roslaunch rostopic ffmpeg xdotool xrandr; do need "$c"; done
# wmctrl tùy chọn — không có thì dùng xdotool
HAS_WMCTRL=0
command -v wmctrl >/dev/null 2>&1 && HAS_WMCTRL=1
[[ -n "${DISPLAY:-}" ]] || { echo "DISPLAY chưa được đặt" >&2; exit 1; }
# Cho phép chạy chưa catkin_make: thêm src vào ROS_PACKAGE_PATH
export ROS_PACKAGE_PATH="${ROOT}/src:${ROS_PACKAGE_PATH:-/opt/ros/noetic/share}"
mkdir -p "$OUT_DIR"

cleanup() {
  set +e
  [[ -n "$FFMPEG_PID" ]] && kill -INT "$FFMPEG_PID" 2>/dev/null
  [[ -n "$FFMPEG_PID" ]] && wait "$FFMPEG_PID" 2>/dev/null
  [[ -n "$RVIZ_PID" ]] && kill "$RVIZ_PID" 2>/dev/null
  [[ -n "$LAUNCH_PID" ]] && kill -INT "$LAUNCH_PID" 2>/dev/null
  wait 2>/dev/null
}
trap cleanup EXIT INT TERM

# Không để các RViz cũ che hình hoặc làm lẫn topic/view.
if pgrep -x rviz >/dev/null 2>&1; then
  echo "Đóng các RViz đang chạy..."
  pkill -TERM -x rviz || true
  for _ in {1..20}; do pgrep -x rviz >/dev/null 2>&1 || break; sleep .25; done
fi

# Gazebo không tự mở RViz; script tự mở đúng một RViz với config demo.
echo "Khởi động Gazebo..."
roslaunch "$PKG" gazebo.launch gui:=true use_rviz:=false start_teleop:=false paused:=false >"$OUT_DIR/record_sensors_demo.roslaunch.log" 2>&1 &
LAUNCH_PID=$!

wait_topic() {
  local topic="$1" timeout_s="${2:-30}" now
  now=$(date +%s)
  while (( $(date +%s) - now < timeout_s )); do
    if rostopic echo -n 1 "$topic" >/dev/null 2>&1; then return 0; fi
    sleep 1
  done
  echo "Timeout: không nhận được $topic" >&2
  return 1
}

# Chờ clock trước để RViz không bị đen khi Gazebo còn pause; rồi chờ LiDAR.
echo "Chờ /clock và /scan..."
wait_topic /clock 45
wait_topic /scan 45

RVIZ_CFG="$(rospack find "$PKG")/rviz/robot_thi_nghiem_sensors_demo.rviz"
# Bản clean: bỏ QMainWindow State lỗi (dock ẩn / viewport đen như video 184550).
RVIZ_CLEAN="${OUT_DIR}/.sensors_demo_clean.rviz"
python3 - "$RVIZ_CFG" "$RVIZ_CLEAN" <<'PY'
import re, sys
from pathlib import Path
text = Path(sys.argv[1]).read_text()
text = text.replace(
    "      Yaw: 4.72818660736084\n        Saved:\n      DemoVideo:",
    "      Yaw: 4.72818660736084\n      Saved:\n        DemoVideo:",
)
idx = text.find("Window Geometry:")
if idx >= 0:
    text = text[:idx] + (
        "Window Geometry:\n"
        "  Height: 1000\n"
        "  Width: 1600\n"
        "  X: 3840\n"
        "  Y: 0\n"
        "  Hide Left Dock: false\n"
        "  Hide Right Dock: false\n"
    )
Path(sys.argv[2]).write_text(text)
print(sys.argv[2])
PY
echo "Mở RViz: $RVIZ_CLEAN"
export OGRE_RTT_MODE="${OGRE_RTT_MODE:-Copy}"
export QT_X11_NO_MITSHM=1
rviz -d "$RVIZ_CLEAN" >"$OUT_DIR/record_sensors_demo.rviz.log" 2>&1 &
RVIZ_PID=$!
# Đợi RViz kịp load RobotModel/LaserScan (tránh ghi lúc viewport còn đen).
for _ in {1..30}; do
  if xdotool search --onlyvisible --name 'RViz' >/dev/null 2>&1; then break; fi
  sleep 0.5
done
sleep 4

find_window() {
  local pattern="$1" id
  for _ in {1..40}; do
    id="$(xdotool search --onlyvisible --name "$pattern" 2>/dev/null | tail -n1 || true)"
    [[ -n "$id" ]] && { echo "$id"; return 0; }
    sleep .25
  done
  return 1
}

GAZEBO_WIN="$(find_window '^Gazebo$' || true)"
RVIZ_WIN="$(find_window 'RViz' || true)"
[[ -n "$GAZEBO_WIN" && -n "$RVIZ_WIN" ]] || { echo "Không tìm thấy cửa sổ Gazebo/RViz" >&2; exit 1; }

# Layout 3 màn (laptop): trái +0, giữa(primary) +1920, phải +3840 — mỗi cái 1920x1080.
# Lần quay tốt trong chat: Gazebo màn trái, RViz màn phải, ffmpeg dual-grab + hstack.
# Không nhét cả hai vào primary (Gazebo sẽ phủ full và che RViz).
mapfile -t MONS < <(xrandr | awk '
  / connected/ {
    geom=""
    if (match($0, /[0-9]+x[0-9]+\+[0-9]+\+[0-9]+/)) geom=substr($0, RSTART, RLENGTH)
    if (geom=="") next
    split(geom, a, /[x+]/)
    # w h x y
    print a[1], a[2], a[3], a[4]
  }')
if (( ${#MONS[@]} >= 3 )); then
  read -r LW LH LX LY <<< "${MONS[1]}"  # thường +0+0 (trái) — xrandr order: phải, trái, primary? kiểm tra theo X
  # Chọn màn X nhỏ nhất = trái, X lớn nhất = phải
  LEFT_W=1920; LEFT_H=1080; LEFT_X=0; LEFT_Y=0
  RIGHT_W=1920; RIGHT_H=1080; RIGHT_X=3840; RIGHT_Y=0
  minx=99999; maxx=-1
  for line in "${MONS[@]}"; do
    read -r w h x y <<< "$line"
    if (( x < minx )); then minx=$x; LEFT_W=$w; LEFT_H=$h; LEFT_X=$x; LEFT_Y=$y; fi
    if (( x > maxx )); then maxx=$x; RIGHT_W=$w; RIGHT_H=$h; RIGHT_X=$x; RIGHT_Y=$y; fi
  done
else
  # Fallback 1 màn: chia đôi
  read -r SW SH < <(xrandr | awk '/ connected primary/ {if (match($0,/[0-9]+x[0-9]+/)) {s=substr($0,RSTART,RLENGTH); split(s,b,"x"); print b[1],b[2]; exit}}')
  LEFT_W=$((SW/2)); LEFT_H=$SH; LEFT_X=0; LEFT_Y=0
  RIGHT_W=$((SW-LEFT_W)); RIGHT_H=$SH; RIGHT_X=$LEFT_W; RIGHT_Y=0
fi
# Clamp chiều cao trong virtual screen; even dims cho yuv420p
ROOT_H=$(xdpyinfo | awk '/dimensions:/ {split($2,a,"x"); print a[2]}')
ROOT_W=$(xdpyinfo | awk '/dimensions:/ {split($2,a,"x"); print a[1]}')
clamp_h() { local y=$1 h=$2; if (( y+h > ROOT_H )); then echo $((ROOT_H-y)); else echo "$h"; fi; }
LEFT_H=$(clamp_h "$LEFT_Y" "$LEFT_H"); RIGHT_H=$(clamp_h "$RIGHT_Y" "$RIGHT_H")
LEFT_W=$((LEFT_W/2*2)); LEFT_H=$((LEFT_H/2*2))
RIGHT_W=$((RIGHT_W/2*2)); RIGHT_H=$((RIGHT_H/2*2))

place_win() {
  local id="$1" x="$2" y="$3" w="$4" h="$5"
  # Bỏ maximized/fullscreen nếu có, nếu không resize sẽ bị bỏ qua.
  if [[ "$HAS_WMCTRL" -eq 1 ]]; then
    wmctrl -ir "$id" -b remove,maximized_vert,maximized_horz,fullscreen 2>/dev/null || true
    wmctrl -ir "$id" -e "0,$x,$y,$w,$h"
  else
    xdotool windowactivate --sync "$id" 2>/dev/null || true
    xdotool windowstate --remove MAXIMIZED_VERT --remove MAXIMIZED_HORZ "$id" 2>/dev/null || true
    xdotool windowmove "$id" "$x" "$y"
    xdotool windowsize "$id" "$w" "$h"
  fi
}
echo "Layout: Gazebo ${LEFT_W}x${LEFT_H}+${LEFT_X}+${LEFT_Y} | RViz ${RIGHT_W}x${RIGHT_H}+${RIGHT_X}+${RIGHT_Y}"
place_win "$GAZEBO_WIN" "$LEFT_X" "$LEFT_Y" "$LEFT_W" "$LEFT_H"
place_win "$RVIZ_WIN" "$RIGHT_X" "$RIGHT_Y" "$RIGHT_W" "$RIGHT_H"
# Khôi phục camera Gazebo demo nếu có script
RESTORE="$(rospack find "$PKG")/scripts/restore_demo_views.sh"
[[ -x "$RESTORE" ]] && bash "$RESTORE" || true
sleep 2
# Xác nhận RViz còn visible và không bị Gazebo đè cùng chỗ
RVIZ_CHECK="$(xdotool search --onlyvisible --name 'RViz' 2>/dev/null | tail -n1 || true)"
[[ -n "$RVIZ_CHECK" ]] || { echo "RViz không còn cửa sổ visible sau khi xếp" >&2; exit 1; }
eval "$(xdotool getwindowgeometry --shell "$RVIZ_CHECK")"
echo "RViz geometry: ${WIDTH}x${HEIGHT}+${X}+${Y}"
if (( X < LEFT_X + LEFT_W - 100 )); then
  echo "CẢNH BÁO: RViz vẫn gần màn trái — ép lại màn phải" >&2
  place_win "$RVIZ_CHECK" "$RIGHT_X" "$RIGHT_Y" "$RIGHT_W" "$RIGHT_H"
  sleep 1
fi

# Dual x11grab rồi hstack — giống lần quay tốt (Gazebo|RViz), không grab primary bị che.
echo "Ghi dual-grab -> $OUT"
ffmpeg -y -loglevel error \
  -f x11grab -framerate 15 -video_size "${LEFT_W}x${LEFT_H}" -i "${DISPLAY}+${LEFT_X},${LEFT_Y}" \
  -f x11grab -framerate 15 -video_size "${RIGHT_W}x${RIGHT_H}" -i "${DISPLAY}+${RIGHT_X},${RIGHT_Y}" \
  -filter_complex "[0:v]scale=960:540:force_original_aspect_ratio=decrease,pad=960:540:(ow-iw)/2:(oh-ih)/2,setsar=1[g];[1:v]scale=960:540:force_original_aspect_ratio=decrease,pad=960:540:(ow-iw)/2:(oh-ih)/2,setsar=1[r];[g][r]hstack=inputs=2[v]" \
  -map '[v]' -c:v libx264 -pix_fmt yuv420p -preset ultrafast -movflags +faststart "$OUT" \
  >"$OUT_DIR/record_sensors_demo.ffmpeg.log" 2>&1 &
FFMPEG_PID=$!
sleep 2
kill -0 "$FFMPEG_PID" 2>/dev/null || { echo "ffmpeg chết ngay — xem $OUT_DIR/record_sensors_demo.ffmpeg.log" >&2; exit 1; }

# Chạy chuyển động trong lúc ffmpeg đang ghi; lệnh kết thúc thì dừng ghi.
MOTION="$(rospack find "$PKG")/scripts/demo_motion_script.py"
python3 "$MOTION"
kill -INT "$FFMPEG_PID" 2>/dev/null || true
wait "$FFMPEG_PID" || true
FFMPEG_PID=""

[[ -s "$OUT" ]] || { echo "FFmpeg không tạo được MP4: $OUT" >&2; exit 1; }
ffprobe -v error -show_entries format=duration -of default=nw=1:nk=1 "$OUT" || true
echo "Đã tạo: $OUT"
