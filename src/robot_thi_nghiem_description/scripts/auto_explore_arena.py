#!/usr/bin/env python3
"""Drive the robot around lab_arena automatically via /cmd_vel (no keyboard needed) so gmapping gets data.

Uses odom feedback. Open-ended trajectory: sweep the upper room → go down the corridor via the left entrance → sweep the corridor → come back up.
"""
from __future__ import annotations

import math
import sys

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class Explorer:
    def __init__(self) -> None:
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self._have_odom = False
        rospy.Subscriber("/odom", Odometry, self._odom_cb, queue_size=1)
        self.pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)

    def _odom_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        # yaw from quaternion
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.x, self.y, self.yaw = p.x, p.y, math.atan2(siny, cosy)
        self._have_odom = True

    def wait_odom(self, timeout: float = 30.0) -> None:
        t0 = rospy.Time.now()
        rate = rospy.Rate(20)
        while not rospy.is_shutdown() and not self._have_odom:
            if (rospy.Time.now() - t0).to_sec() > timeout:
                raise RuntimeError("timeout waiting /odom")
            rate.sleep()

    def stop(self) -> None:
        self.pub.publish(Twist())

    def drive(self, vx: float, wz: float, duration: float) -> None:
        twist = Twist()
        twist.linear.x = vx
        twist.angular.z = wz
        t0 = rospy.Time.now()
        rate = rospy.Rate(20)
        while not rospy.is_shutdown() and (rospy.Time.now() - t0).to_sec() < duration:
            self.pub.publish(twist)
            rate.sleep()
        self.stop()
        rospy.sleep(0.3)

    def turn_to(self, yaw_target: float, w: float = 0.6, tol: float = 0.08) -> None:
        rate = rospy.Rate(20)
        t0 = rospy.Time.now()
        while not rospy.is_shutdown():
            err = math.atan2(
                math.sin(yaw_target - self.yaw), math.cos(yaw_target - self.yaw)
            )
            if abs(err) < tol:
                break
            if (rospy.Time.now() - t0).to_sec() > 20.0:
                break
            twist = Twist()
            twist.angular.z = w if err > 0 else -w
            self.pub.publish(twist)
            rate.sleep()
        self.stop()
        rospy.sleep(0.2)

    def go_to(self, x: float, y: float, vx: float = 0.18, tol: float = 0.08) -> None:
        rate = rospy.Rate(20)
        t0 = rospy.Time.now()
        while not rospy.is_shutdown():
            dx, dy = x - self.x, y - self.y
            dist = math.hypot(dx, dy)
            if dist < tol:
                break
            if (rospy.Time.now() - t0).to_sec() > 40.0:
                rospy.logwarn("go_to timeout toward (%.2f,%.2f) at (%.2f,%.2f)", x, y, self.x, self.y)
                break
            desire = math.atan2(dy, dx)
            err = math.atan2(math.sin(desire - self.yaw), math.cos(desire - self.yaw))
            twist = Twist()
            twist.angular.z = max(-0.8, min(0.8, 1.8 * err))
            # slow down when the heading error is large
            twist.linear.x = vx * max(0.0, 1.0 - abs(err) / 1.2)
            self.pub.publish(twist)
            rate.sleep()
        self.stop()
        rospy.sleep(0.3)


def main() -> int:
    rospy.init_node("auto_explore_arena")
    ex = Explorer()
    rospy.loginfo("waiting /odom ...")
    ex.wait_odom()
    rospy.loginfo("start pose x=%.3f y=%.3f yaw=%.3f", ex.x, ex.y, ex.yaw)

    # Upper room + corridor — matches the 2×2 m arena with a 0.60 corridor (spawn ~1.0, 1.325)
    waypoints = [
        (1.60, 1.325),
        (1.60, 1.70),
        (0.35, 1.70),
        (0.28, 1.325),  # near the entrance
        (0.28, 0.30),   # down into the corridor
        (1.60, 0.30),   # along the corridor
        (0.28, 0.30),
        (0.28, 1.325),  # back up
        (1.00, 1.325),  # back to the middle of the upper room
        (1.50, 1.70),
        (0.40, 1.70),
        (1.00, 1.325),
    ]

    for i, (gx, gy) in enumerate(waypoints):
        if rospy.is_shutdown():
            break
        rospy.loginfo("wp %d/%d -> (%.2f, %.2f) from (%.2f, %.2f)", i + 1, len(waypoints), gx, gy, ex.x, ex.y)
        ex.go_to(gx, gy)

    # Spin in place so the lidar covers all angles
    rospy.loginfo("spin in place for coverage")
    ex.drive(0.0, 0.5, 8.0)
    ex.stop()
    rospy.loginfo("done explore. pose x=%.3f y=%.3f yaw=%.3f", ex.x, ex.y, ex.yaw)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except rospy.ROSInterruptException:
        sys.exit(0)
