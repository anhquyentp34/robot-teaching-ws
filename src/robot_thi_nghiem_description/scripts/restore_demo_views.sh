#!/usr/bin/env bash
# Restore the video-recording view: publish the saved Gazebo camera pose.
set -euo pipefail
CFG="$(rospack find robot_thi_nghiem_description)/config/demo_video_views.yaml"
POSE_TOPIC="/gazebo/robot_thi_nghiem_floor/user_camera/pose"
# Extract numbers via python
python3 - "$CFG" "$POSE_TOPIC" <<'PY'
import sys, subprocess, signal, time
from pathlib import Path
cfg = Path(sys.argv[1]).read_text()
topic = sys.argv[2]
# crude parse
import re
def grab(key):
    m=re.search(rf'{key}:\s*([-+eE0-9.]+)', cfg)
    return float(m.group(1))
px,py,pz = grab('x'), None, None
# better: position block
pos=re.search(r'position:\s*\{x:\s*([^,]+),\s*y:\s*([^,]+),\s*z:\s*([^}]+)\}', cfg)
ori=re.search(r'orientation:\s*\{x:\s*([^,]+),\s*y:\s*([^,]+),\s*z:\s*([^,]+),\s*w:\s*([^}]+)\}', cfg)
px,py,pz=map(float, pos.groups())
qx,qy,qz,qw=map(float, ori.groups())
msg=f"""pose {{
  position {{
    x: {px}
    y: {py}
    z: {pz}
  }}
  orientation {{
    x: {qx}
    y: {qy}
    z: {qz}
    w: {qw}
  }}
}}
"""
# gz topic -p often blocks; run briefly then kill
p=subprocess.Popen(['gz','topic','-p',topic,'-m',msg], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
time.sleep(0.8)
p.send_signal(signal.SIGINT)
try:
    p.wait(timeout=1)
except Exception:
    p.kill()
print(f'restored Gazebo user_camera -> ({px:.3f},{py:.3f},{pz:.3f})')
print('RViz: open robot_thi_nghiem_sensors.rviz (Views > DemoVideo) or use the default launch.')
PY
