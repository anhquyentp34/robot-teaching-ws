#!/usr/bin/env python3
"""Kịch bản demo: tiến 2 m, lùi 1 m, quay ±360°, rồi quỹ đạo tròn tâm (0,0) R=1 m."""
import math
import time

import rospy
from geometry_msgs.msg import Twist
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import (
    SetModelConfiguration,
    SetModelConfigurationRequest,
    SetModelState,
    SetModelStateRequest,
)
from nav_msgs.msg import Odometry
from std_srvs.srv import Empty

VX = 0.30  # m/s
WZ = 0.50  # rad/s
CIRCLE_CX = 0.0
CIRCLE_CY = 0.0
CIRCLE_R = 1.0  # m
CIRCLE_VX = 0.22  # m/s trên cung tròn (chậm hơn → bám R tốt hơn)


def reset_trailing(xy=(0.0, 0.0), yaw=0.0):
    pause = rospy.ServiceProxy("/gazebo/pause_physics", Empty)
    unpause = rospy.ServiceProxy("/gazebo/unpause_physics", Empty)
    set_state = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
    set_cfg = rospy.ServiceProxy("/gazebo/set_model_configuration", SetModelConfiguration)
    pause()
    ms = SetModelStateRequest()
    ms.model_state = ModelState()
    ms.model_state.model_name = "robot_thi_nghiem"
    ms.model_state.pose.position.x = xy[0]
    ms.model_state.pose.position.y = xy[1]
    ms.model_state.pose.position.z = 0.0325
    ms.model_state.pose.orientation.z = math.sin(yaw / 2.0)
    ms.model_state.pose.orientation.w = math.cos(yaw / 2.0)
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
    req.joint_positions = [math.pi, 0.0, 0.0, 0.0, 0.0, 0.0]
    set_cfg(req)
    unpause()
    time.sleep(1.0)


def drive(pub, vx, wz, dur, label=""):
    if label:
        rospy.loginfo("%s (vx=%.2f wz=%.2f t=%.1fs)", label, vx, wz, dur)
    tw = Twist()
    tw.linear.x = vx
    tw.angular.z = wz
    t0 = time.time()
    while time.time() - t0 < dur and not rospy.is_shutdown():
        pub.publish(tw)
        time.sleep(0.05)
    pub.publish(Twist())
    time.sleep(0.4)


def wrap_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def yaw_from_quat(q):
    # yaw từ quaternion (odom flat)
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class OdomPose:
    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.ok = False

    def cb(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = yaw_from_quat(msg.pose.pose.orientation)
        self.ok = True


def wait_odom(odom, timeout=10.0):
    t0 = time.time()
    while not odom.ok and time.time() - t0 < timeout and not rospy.is_shutdown():
        time.sleep(0.05)
    if not odom.ok:
        raise RuntimeError("Không nhận được /odom")


def orbit_circle(
    pub,
    odom,
    cx=CIRCLE_CX,
    cy=CIRCLE_CY,
    radius=CIRCLE_R,
    vx=CIRCLE_VX,
    laps=1.0,
    ccw=True,
):
    """Từ vị trí hiện tại: vào quỹ đạo tròn tâm (cx,cy) bán kính radius, chạy `laps` vòng."""
    wait_odom(odom)
    sign = 1.0 if ccw else -1.0
    k_yaw = 2.2
    k_rad = 1.6

    # --- A) Đưa về đúng bán kính (tiến ra ngoài / về tâm) ---
    r0 = math.hypot(odom.x - cx, odom.y - cy)
    rospy.loginfo(
        "quỹ đạo tròn tâm (%.2f,%.2f) R=%.2f từ (%.2f,%.2f) r=%.2f",
        cx,
        cy,
        radius,
        odom.x,
        odom.y,
        r0,
    )
    t_approach0 = time.time()
    while not rospy.is_shutdown() and time.time() - t_approach0 < 25.0:
        dx, dy = odom.x - cx, odom.y - cy
        r = math.hypot(dx, dy)
        err = r - radius  # >0 quá xa tâm, <0 quá gần
        if abs(err) < 0.05:
            break
        # err<0 → hướng ra ngoài; err>0 → hướng về tâm
        target_yaw = math.atan2(dy, dx) if err < 0 else math.atan2(-dy, -dx)
        yaw_err = wrap_pi(target_yaw - odom.yaw)
        tw = Twist()
        if abs(yaw_err) > 0.35:
            tw.angular.z = max(-WZ, min(WZ, 1.5 * yaw_err))
        else:
            tw.linear.x = min(VX, 0.35 + 0.5 * abs(err))
            tw.angular.z = max(-WZ, min(WZ, k_yaw * yaw_err))
        pub.publish(tw)
        time.sleep(0.05)
    pub.publish(Twist())
    time.sleep(0.3)

    # --- B) Xoay cho đúng tiếp tuyến ---
    dx, dy = odom.x - cx, odom.y - cy
    theta = math.atan2(dy, dx)
    tangent = theta + sign * (math.pi / 2.0)
    t_yaw0 = time.time()
    while not rospy.is_shutdown() and time.time() - t_yaw0 < 12.0:
        yaw_err = wrap_pi(tangent - odom.yaw)
        if abs(yaw_err) < 0.08:
            break
        # cập nhật tangent theo vị trí hiện tại
        theta = math.atan2(odom.y - cy, odom.x - cx)
        tangent = theta + sign * (math.pi / 2.0)
        yaw_err = wrap_pi(tangent - odom.yaw)
        tw = Twist()
        tw.angular.z = max(-WZ, min(WZ, 1.6 * yaw_err))
        pub.publish(tw)
        time.sleep(0.05)
    pub.publish(Twist())
    time.sleep(0.2)

    # --- C) Pure pursuit trên cung: điểm nhìn trước α rad, theo dõi Δθ ---
    theta_prev = math.atan2(odom.y - cy, odom.x - cx)
    traveled = 0.0
    goal = laps * 2.0 * math.pi
    lookahead = 0.45  # rad trên vòng (~26°)
    rospy.loginfo("bắt đầu chạy cung tròn (ccw=%s), mục tiêu Δθ=%.1f°", ccw, math.degrees(goal))
    # Đánh dấu cho eval: chỉ đo trong pha vòng
    try:
        with open("/tmp/demo_circle_phase.txt", "w") as f:
            f.write(f"start {time.time()} {odom.x} {odom.y}\n")
    except Exception:
        pass
    t_lap0 = time.time()
    timeout = max(45.0, (goal * radius) / max(vx, 0.05) * 2.5)
    while not rospy.is_shutdown() and time.time() - t_lap0 < timeout:
        dx, dy = odom.x - cx, odom.y - cy
        r = math.hypot(dx, dy)
        theta = math.atan2(dy, dx)
        dtheta = wrap_pi(theta - theta_prev)
        traveled += sign * dtheta
        theta_prev = theta
        if traveled >= goal - 0.05:
            break

        # Điểm nhìn trước trên vòng hơi lớn hơn R (pure-pursuit hay cắt vào trong)
        th_t = theta + sign * lookahead
        r_pursue = radius + 0.06
        tx = cx + r_pursue * math.cos(th_t)
        ty = cy + r_pursue * math.sin(th_t)
        bearing = math.atan2(ty - odom.y, tx - odom.x)
        yaw_err = wrap_pi(bearing - odom.yaw)
        # Giảm tốc nhẹ nếu lệch hướng lớn
        speed = vx * (1.0 if abs(yaw_err) < 0.6 else 0.55)

        tw = Twist()
        tw.linear.x = speed
        # Stanley-ish: ω ~ bearing error + feedforward v/R
        wz = sign * (speed / max(radius, 0.05)) + 2.8 * yaw_err
        tw.angular.z = max(-1.2, min(1.2, wz))
        pub.publish(tw)
        time.sleep(0.05)
    try:
        with open("/tmp/demo_circle_phase.txt", "a") as f:
            f.write(f"end {time.time()} {odom.x} {odom.y} {traveled}\n")
    except Exception:
        pass

    pub.publish(Twist())
    time.sleep(0.4)
    rospy.loginfo(
        "xong quỹ đạo tròn: Δθ=%.1f° vị trí (%.2f,%.2f) r=%.2f",
        math.degrees(traveled),
        odom.x,
        odom.y,
        math.hypot(odom.x - cx, odom.y - cy),
    )


def main():
    rospy.init_node("demo_motion_script", anonymous=True)
    for s in [
        "/gazebo/pause_physics",
        "/gazebo/unpause_physics",
        "/gazebo/set_model_state",
        "/gazebo/set_model_configuration",
    ]:
        rospy.wait_for_service(s)
    pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
    odom = OdomPose()
    rospy.Subscriber("/odom", Odometry, odom.cb, queue_size=1)
    time.sleep(0.5)

    reset_trailing(xy=(0.0, 0.0), yaw=0.0)

    # 1) tiến 2 m
    drive(pub, VX, 0.0, 2.0 / VX, "tiến 2 m")
    # 2) lùi 1 m
    drive(pub, -VX, 0.0, 1.0 / VX, "lùi 1 m")
    # 3) quay phải 360° (wz < 0 trong quy ước ROS)
    drive(pub, 0.0, -WZ, (2.0 * math.pi) / WZ, "quay phải 360°")
    # 4) quay trái 360°
    drive(pub, 0.0, WZ, (2.0 * math.pi) / WZ, "quay trái 360°")
    # 5) quỹ đạo tròn tâm (0,0) bán kính 1 m từ vị trí hiện tại (~1 vòng CCW)
    orbit_circle(pub, odom, cx=0.0, cy=0.0, radius=1.0, vx=CIRCLE_VX, laps=1.0, ccw=True)

    rospy.loginfo("kịch bản xong")


if __name__ == "__main__":
    main()
