#!/usr/bin/env python3
"""Run demo_motion (including the circle) and measure radius / roll-pitch / loop closure. No video recording."""
import math
import os
import subprocess
import sys
import time

import rospy
from gazebo_msgs.msg import ContactsState, ModelStates
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../.."))
PKG_SCRIPTS = os.path.dirname(os.path.abspath(__file__))
CIRCLE_R = 1.0
CX = CY = 0.0


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def roll_pitch(q):
    # roll (x), pitch (y)
    sinr = 2.0 * (q.w * q.x + q.y * q.z)
    cosr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr, cosr)
    sinp = 2.0 * (q.w * q.y - q.z * q.x)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)
    return roll, pitch


class Recorder:
    def __init__(self):
        self.odom = []
        self.scan_n = 0
        self.contact_hits = 0
        self.models = {}
        rospy.Subscriber("/odom", Odometry, self.on_odom, queue_size=200)
        rospy.Subscriber("/scan", LaserScan, self.on_scan, queue_size=10)
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.on_models, queue_size=5)
        # contacts optional
        for t in (
            "/gazebo/default/physics/contacts",
            "/robot_thi_nghiem/bumper_states",
        ):
            try:
                rospy.Subscriber(t, ContactsState, self.on_contact, queue_size=10)
            except Exception:
                pass

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = yaw_from_quat(q)
        roll, pitch = roll_pitch(q)
        self.odom.append(
            {
                "t": msg.header.stamp.to_sec(),
                "x": p.x,
                "y": p.y,
                "z": p.z,
                "yaw": yaw,
                "roll": roll,
                "pitch": pitch,
                "r": math.hypot(p.x - CX, p.y - CY),
            }
        )

    def on_scan(self, _msg):
        self.scan_n += 1

    def on_models(self, msg):
        for name, pose in zip(msg.name, msg.pose):
            self.models[name] = (pose.position.x, pose.position.y, pose.position.z)

    def on_contact(self, msg):
        if msg.states:
            self.contact_hits += len(msg.states)


def analyze(samples, label):
    if len(samples) < 10:
        return {"label": label, "error": "too_few_samples", "n": len(samples)}

    # Circle segment = where the polar angle θ around (0,0) is actually sweeping (excludes the spin-in-place phase).
    n = len(samples)
    thetas = [math.atan2(s["y"] - CY, s["x"] - CX) for s in samples]
    start_i = None
    # ~2 s window (odom ~50 Hz → 100 samples): θ changes > 0.4 rad → trajectory starts
    win = 100
    for i in range(max(0, int(n * 0.3)), n - win):
        d = thetas[i + win] - thetas[i]
        while d > math.pi:
            d -= 2 * math.pi
        while d < -math.pi:
            d += 2 * math.pi
        if d > 0.4 and 0.7 <= samples[i]["r"] <= 1.3:
            start_i = i
            break
    if start_i is None:
        start_i = int(n * 0.55)

    traveled = 0.0
    prev = thetas[start_i]
    end_i = start_i
    for i in range(start_i + 1, n):
        th = thetas[i]
        d = th - prev
        while d > math.pi:
            d -= 2 * math.pi
        while d < -math.pi:
            d += 2 * math.pi
        traveled += d
        prev = th
        end_i = i
        if traveled >= 2.0 * math.pi - 0.08:
            break

    seg = samples[start_i : end_i + 1]
    errs = [abs(s["r"] - CIRCLE_R) for s in seg]
    mean_err = sum(errs) / len(errs)
    max_err = max(errs)
    s0, s1 = seg[0], seg[-1]
    close = math.hypot(s1["x"] - s0["x"], s1["y"] - s0["y"])
    max_roll = max(abs(s["roll"]) for s in samples)
    max_pitch = max(abs(s["pitch"]) for s in samples)
    max_z = max(s["z"] for s in samples)
    min_z = min(s["z"] for s in samples)

    return {
        "label": label,
        "n_odom": n,
        "n_circle": len(seg),
        "start_xy": (s0["x"], s0["y"]),
        "start_r": s0["r"],
        "end_xy": (s1["x"], s1["y"]),
        "end_r": s1["r"],
        "delta_theta_deg": math.degrees(traveled),
        "mean_err_mm": mean_err * 1000.0,
        "max_err_mm": max_err * 1000.0,
        "close_loop_m": close,
        "max_roll_deg": math.degrees(max_roll),
        "max_pitch_deg": math.degrees(max_pitch),
        "z_range": (min_z, max_z),
    }


def obstacle_clearance(models):
    out = []
    for name, (x, y, z) in sorted(models.items()):
        if not name.startswith("obstacle"):
            continue
        r = math.hypot(x, y)
        out.append((name, x, y, z, r))
    return out


def main():
    label = sys.argv[1] if len(sys.argv) > 1 else "run"
    rospy.init_node(f"eval_circle_{label}", anonymous=True)
    rec = Recorder()
    time.sleep(1.0)

    # Print the current model positions (world ≈ odom at spawn (0,0))
    t0 = time.time()
    while time.time() - t0 < 5.0 and "robot_thi_nghiem" not in rec.models:
        time.sleep(0.2)

    print("=== MODELS (Gazebo world; odom≈world if spawned at (0,0) and before loop closure) ===")
    print(f"odom origin (frame): (0,0,0) — matches the world spawn if the map TF has not drifted")
    for name, x, y, z, r in obstacle_clearance(rec.models):
        print(f"  {name}: world=({x:.3f},{y:.3f},{z:.3f}) r_xy={r:.3f}")
    if "robot_thi_nghiem" in rec.models:
        rx, ry, rz = rec.models["robot_thi_nghiem"]
        print(f"  robot_thi_nghiem: world=({rx:.3f},{ry:.3f},{rz:.3f})")

    env = os.environ.copy()
    motion = os.path.join(PKG_SCRIPTS, "demo_motion_script.py")
    print(f"=== RUNNING {motion} ({label}) ===")
    # Run it in this process via import? Use a subprocess so it gets its own node.
    # Same master: rosrun-like python3
    p = subprocess.Popen([sys.executable, motion], env=env)
    p.wait()
    time.sleep(0.5)

    stats = analyze(rec.odom, label)
    stats["scan_msgs"] = rec.scan_n
    stats["contact_hits"] = rec.contact_hits
    # Collision proxy: robot too close to an obstacle (center < 1.35) during the circle segment
    min_obs = 999.0
    hit_proxy = False
    for s in rec.odom:
        for name, x, y, z, r in obstacle_clearance(rec.models):
            d = math.hypot(s["x"] - x, s["y"] - y)
            min_obs = min(min_obs, d)
            # box ~0.25 half + robot ~0.2 → rough threshold 0.45
            if d < 0.45:
                hit_proxy = True
    stats["min_obstacle_dist_m"] = min_obs if min_obs < 900 else None
    stats["hit_proxy"] = hit_proxy

    tip = stats.get("max_roll_deg", 0) > 25 or stats.get("max_pitch_deg", 0) > 25
    rad_ok = stats.get("max_err_mm", 9999) < 100.0
    loop_ok = stats.get("close_loop_m", 999) < 0.35
    passed = rad_ok and (not tip) and (not hit_proxy) and stats.get("delta_theta_deg", 0) > 300
    stats["tip"] = tip
    stats["pass"] = passed

    print("=== RESULTS ===")
    for k, v in stats.items():
        print(f"  {k}: {v}")
    return 0 if passed else 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except rospy.ROSInterruptException:
        sys.exit(2)
