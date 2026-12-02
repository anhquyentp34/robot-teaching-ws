#!/usr/bin/env python3
"""Exercise 1 measurement: straight drive at 0.30 m/s × 6 s. Prints caster ωy/Fn/continuity and drive-wheel Fn."""
import math
import re
import subprocess
import threading
import time
from collections import defaultdict

import rospy
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import (
    GetLinkState,
    SetModelConfiguration,
    SetModelConfigurationRequest,
    SetModelState,
    SetModelStateRequest,
)
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_srvs.srv import Empty

TOPIC = "/gazebo/robot_thi_nghiem_floor/physics/contacts"
FLOAT = r"[+-]?(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?"
KEYS = [
    ("front_caster_wheel", "front_caster"),
    ("rear_caster_wheel", "rear_caster"),
    ("left_wheel_link", "left_drive"),
    ("right_wheel_link", "right_drive"),
]


def main():
    label = rospy.myargv()[1] if len(rospy.myargv()) > 1 else "run"
    rospy.init_node("measure_caster_straight", anonymous=True)
    pause = rospy.ServiceProxy("/gazebo/pause_physics", Empty)
    unpause = rospy.ServiceProxy("/gazebo/unpause_physics", Empty)
    set_state = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
    set_cfg = rospy.ServiceProxy("/gazebo/set_model_configuration", SetModelConfiguration)
    get_link = rospy.ServiceProxy("/gazebo/get_link_state", GetLinkState)
    for s in [
        "/gazebo/pause_physics",
        "/gazebo/unpause_physics",
        "/gazebo/set_model_state",
        "/gazebo/set_model_configuration",
        "/gazebo/get_link_state",
    ]:
        rospy.wait_for_service(s)

    js_box = [None]
    od_box = [None]
    rospy.Subscriber("/joint_states", JointState, lambda m: js_box.__setitem__(0, m), queue_size=1)
    rospy.Subscriber("/odom", Odometry, lambda m: od_box.__setitem__(0, m), queue_size=1)
    pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
    time.sleep(0.5)
    t0 = time.time()
    while js_box[0] is None and time.time() - t0 < 15:
        time.sleep(0.05)
    if js_box[0] is None:
        raise SystemExit("no joint_states")

    pause()
    ms = SetModelStateRequest()
    ms.model_state = ModelState()
    ms.model_state.model_name = "robot_thi_nghiem"
    ms.model_state.pose.position.z = 0.0325
    ms.model_state.pose.orientation.w = 1.0
    ms.model_state.reference_frame = "world"
    set_state(ms)
    req = SetModelConfigurationRequest()
    req.model_name = "robot_thi_nghiem"
    req.urdf_param_name = "robot_description"
    req.joint_names = [
        "front_caster_swivel_joint",
        "rear_caster_swivel_joint",
        "front_caster_wheel_joint",
        "rear_caster_wheel_joint",
        "left_wheel_joint",
        "right_wheel_joint",
    ]
    req.joint_positions = [3.14159, 0.0, 0.0, 0.0, 0.0, 0.0]
    set_cfg(req)
    unpause()
    time.sleep(1.2)

    wy = {"front": [], "rear": []}
    raw = []
    stop = threading.Event()

    def cap():
        p = subprocess.Popen(
            ["gz", "topic", "-e", TOPIC],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            bufsize=1,
        )
        while not stop.is_set():
            line = p.stdout.readline()
            if not line:
                if p.poll() is not None:
                    break
                continue
            raw.append(line)
            if len(raw) > 350000:
                break
        try:
            p.terminate()
        except Exception:
            pass

    th = threading.Thread(target=cap, daemon=True)
    th.start()
    time.sleep(0.4)
    tw = Twist()
    tw.linear.x = 0.30
    t0 = time.time()
    while time.time() - t0 < 6.0 and not rospy.is_shutdown():
        pub.publish(tw)
        if time.time() - t0 >= 4.0:
            for side, name in (
                ("front", "front_caster_wheel_link"),
                ("rear", "rear_caster_wheel_link"),
            ):
                st = get_link(f"robot_thi_nghiem::{name}", "world")
                wy[side].append(st.link_state.twist.angular.y)
        time.sleep(0.025)
    pub.publish(Twist())
    stop.set()
    time.sleep(0.8)
    text = "".join(raw)

    msgs = re.split(r"\n(?=time \{)", text)
    if msgs and not msgs[0].startswith("time"):
        msgs = msgs[1:]
    per = defaultdict(list)
    presence = defaultdict(int)
    for msg in msgs:
        local = defaultdict(float)
        hit = set()
        for block in re.findall(r"contact \{\n(.*?)\n\}", msg, re.S):
            c1 = re.search(r'collision1: "([^"]+)"', block)
            c2 = re.search(r'collision2: "([^"]+)"', block)
            if not c1:
                continue
            cols = c1.group(1) + (" " + c2.group(1) if c2 else "")
            b1 = re.findall(
                r"body_1_wrench \{\n\s*force \{\n\s*x: ("
                + FLOAT
                + r")\n\s*y: ("
                + FLOAT
                + r")\n\s*z: ("
                + FLOAT
                + r")\n",
                block,
            )
            for pat, key in KEYS:
                if pat in cols:
                    hit.add(key)
                    if b1:
                        local[key] += sum(abs(float(z)) for _, _, z in b1)
        for key in hit:
            presence[key] += 1
            per[key].append(local.get(key, 0.0))
    nmsg = len(msgs) or 1

    print(f"=== {label} ===")
    print(f"contact_bytes={len(text)} nmsg={nmsg}")
    for side in ("front", "rear"):
        arr = wy[side]
        if arr:
            mean = sum(arr) / len(arr)
            print(f"{side}_ωy_mean_last2s={mean:.6f} n={len(arr)} vs=15.789474 ratio={mean/15.789474:.6f}")
        else:
            print(f"{side}_ωy=not measured")
    for _, key in KEYS:
        arr = per[key]
        if arr:
            fn = sum(arr) / len(arr)
            cont = presence[key] / nmsg
            note = ""
            if key.endswith("drive") and fn < 5.0:
                note = " drive wheel under-loaded"
            print(
                f"{key}: continuity={cont:.6f} ({presence[key]}/{nmsg}) Fn_mean={fn:.6f}{note}"
            )
        else:
            print(f"{key}: continuity=0 Fn=not measured")


if __name__ == "__main__":
    main()
