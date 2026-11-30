#!/usr/bin/env python3
"""
ROS node to convert cmd_vel (geometry_msgs/Twist) to wheel angular velocity commands
for 4-wheel omni/X-drive robot using ros_control.

Jacobian chuẩn (REP-103: +x forward, +y left, +w CCW):

  [w_fl]   1   [  K  -K  -R ] [vx ]
  [w_rl] = -   [  K   K  -R ] [vy ]
  [w_rr]   r   [ -K   K  -R ] [wz ]
  [w_fr]       [ -K  -K  -R ]

  K = 1/sqrt(2) ~ 0.7071, R = tâm robot -> tâm bánh (m), r = bán kính bánh.

Khớp MSD_H20_OMNI_Bridge.ino và robot thật (VXYW qua arduino_interface_omni).

URDF: 4 khớp bánh chủ dùng axis +X (đã sửa từ -X SolidWorks) để ω dương trong
Gazebo/ros_control cùng quy ước với Jacobian này — không cần đảo dấu trong code.

Mapping: LF→FL, RF→FR, LB→RL, RB→RR
"""

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64

# 1/sqrt(2) — dùng hằng 0.7071 theo yêu cầu
K_LIN = 0.7071


class CmdVelToOmniWheels:
    def __init__(self):
        rospy.init_node('cmd_vel_to_omni_wheels', anonymous=True)

        self.R = rospy.get_param('~R', 0.2505)  # m
        self.r = rospy.get_param('~wheel_radius', 0.0635)  # m
        # 65% trần phần cứng ~76.37 rad/s (729 rpm sau hộp số 19.2) → ~50 rad/s
        self.max_wheel_speed = rospy.get_param('~max_wheel_speed', 50.0)  # rad/s
        self.cmd_timeout = rospy.get_param('~cmd_timeout', 0.5)  # s

        self.last_cmd_time = rospy.Time.now()

        self.pub_fl = rospy.Publisher(
            '/x_omni4wd/front_left_wheel_velocity_controller/command',
            Float64, queue_size=1)
        self.pub_rl = rospy.Publisher(
            '/x_omni4wd/rear_left_wheel_velocity_controller/command',
            Float64, queue_size=1)
        self.pub_rr = rospy.Publisher(
            '/x_omni4wd/rear_right_wheel_velocity_controller/command',
            Float64, queue_size=1)
        self.pub_fr = rospy.Publisher(
            '/x_omni4wd/front_right_wheel_velocity_controller/command',
            Float64, queue_size=1)

        rospy.Subscriber('/cmd_vel', Twist, self.cmd_vel_callback)

        rospy.loginfo("cmd_vel_to_omni_wheels (Jacobian chuẩn X-drive):")
        rospy.loginfo("  K_LIN = %.4f, R = %.5f m, r = %.5f m", K_LIN, self.R, self.r)
        rospy.loginfo("  w_FL=(K*vx-K*vy-R*w)/r, w_RL=(K*vx+K*vy-R*w)/r, ...")

    def cmd_vel_callback(self, msg):
        self.last_cmd_time = rospy.Time.now()

        vx = msg.linear.x
        vy = msg.linear.y
        wz = msg.angular.z

        k = K_LIN
        w_fl = (k * vx - k * vy - self.R * wz) / self.r
        w_rl = (k * vx + k * vy - self.R * wz) / self.r
        w_rr = (-k * vx + k * vy - self.R * wz) / self.r
        w_fr = (-k * vx - k * vy - self.R * wz) / self.r

        w_fl = max(-self.max_wheel_speed, min(self.max_wheel_speed, w_fl))
        w_rl = max(-self.max_wheel_speed, min(self.max_wheel_speed, w_rl))
        w_rr = max(-self.max_wheel_speed, min(self.max_wheel_speed, w_rr))
        w_fr = max(-self.max_wheel_speed, min(self.max_wheel_speed, w_fr))

        self.pub_fl.publish(Float64(w_fl))
        self.pub_rl.publish(Float64(w_rl))
        self.pub_rr.publish(Float64(w_rr))
        self.pub_fr.publish(Float64(w_fr))

    def run(self):
        rate = rospy.Rate(50)

        while not rospy.is_shutdown():
            elapsed = (rospy.Time.now() - self.last_cmd_time).to_sec()
            if elapsed > self.cmd_timeout:
                self.pub_fl.publish(Float64(0.0))
                self.pub_rl.publish(Float64(0.0))
                self.pub_rr.publish(Float64(0.0))
                self.pub_fr.publish(Float64(0.0))

                if elapsed > self.cmd_timeout + 0.1:
                    rospy.logwarn_throttle(
                        1.0, "cmd_vel timeout (%.2f s), sending zero velocities", elapsed)

            rate.sleep()


if __name__ == '__main__':
    try:
        node = CmdVelToOmniWheels()
        node.run()
    except rospy.ROSInterruptException:
        pass
