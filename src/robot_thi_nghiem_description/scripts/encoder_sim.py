#!/usr/bin/env python3
"""Two-wheel encoder simulation → /odom_encoder + TF odom→base_link.

Reads /joint_states and quantizes by ppr/gear (ASSUMED in encoder.yaml);
can optionally add tick noise + a slip factor. Does not use Gazebo ground truth.
"""
from __future__ import annotations

import math

import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from tf.transformations import quaternion_from_euler


class EncoderSim:
    def __init__(self) -> None:
        p = rospy.get_param
        self.r = float(p("~wheel_radius", 0.0325))
        self.b = float(p("~wheel_separation", 0.173))
        self.gear = float(p("~gear_ratio", 1.0))
        self.ppr = float(p("~ppr", 360))
        mode = str(p("~count_mode", "x4")).lower()
        self.mult = {"x1": 1.0, "x2": 2.0, "x4": 4.0}.get(mode, 4.0)
        self.left_name = str(p("~left_joint", "left_wheel_joint"))
        self.right_name = str(p("~right_joint", "right_wheel_joint"))
        self.tick_noise = float(p("~tick_noise_std", 0.0))
        self.slip_l = float(p("~slip_left", 1.0))
        self.slip_r = float(p("~slip_right", 1.0))
        self.publish_tf = bool(p("~publish_tf", True))
        self.odom_frame = str(p("~odom_frame", "odom"))
        self.base_frame = str(p("~base_frame", "base_link"))
        topic = str(p("~odom_topic", "/odom_encoder"))
        rate_hz = float(p("~rate", 50.0))

        self.counts_per_rev = self.ppr * self.gear * self.mult
        self.rad_per_tick = (2.0 * math.pi) / self.counts_per_rev if self.counts_per_rev else 0.0

        self._left_tick = None
        self._right_tick = None
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self._last_t = None

        self.pub = rospy.Publisher(topic, Odometry, queue_size=20)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster() if self.publish_tf else None
        rospy.Subscriber("/joint_states", JointState, self._js_cb, queue_size=50)
        self.timer = rospy.Timer(rospy.Duration(1.0 / rate_hz), self._tick)
        rospy.loginfo(
            "encoder_sim: r=%.4f b=%.4f ppr=%.0f gear=%.2f mode=%s → %s (ASSUMED)",
            self.r,
            self.b,
            self.ppr,
            self.gear,
            mode,
            topic,
        )

    def _angle_to_tick(self, angle: float) -> float:
        if self.rad_per_tick <= 0:
            return 0.0
        raw = angle / self.rad_per_tick
        if self.tick_noise > 0:
            import random

            raw += random.gauss(0.0, self.tick_noise)
        return math.floor(raw + 0.5)

    def _js_cb(self, msg: JointState) -> None:
        name_to_pos = dict(zip(msg.name, msg.position))
        if self.left_name in name_to_pos and self.right_name in name_to_pos:
            self._left_tick = self._angle_to_tick(name_to_pos[self.left_name])
            self._right_tick = self._angle_to_tick(name_to_pos[self.right_name])

    def _tick(self, _evt) -> None:
        if self._left_tick is None or self._right_tick is None:
            return
        now = rospy.Time.now()
        if self._last_t is None:
            self._last_left = self._left_tick
            self._last_right = self._right_tick
            self._last_t = now
            return
        dt = (now - self._last_t).to_sec()
        if dt <= 0:
            return
        dl_tick = self._left_tick - self._last_left
        dr_tick = self._right_tick - self._last_right
        self._last_left = self._left_tick
        self._last_right = self._right_tick
        self._last_t = now

        dl = dl_tick * self.rad_per_tick * self.r * self.slip_l
        dr = dr_tick * self.rad_per_tick * self.r * self.slip_r
        dist = 0.5 * (dl + dr)
        dyaw = (dr - dl) / self.b if self.b > 0 else 0.0
        self.yaw = math.atan2(math.sin(self.yaw + dyaw), math.cos(self.yaw + dyaw))
        self.x += dist * math.cos(self.yaw)
        self.y += dist * math.sin(self.yaw)

        q = quaternion_from_euler(0, 0, self.yaw)
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.x = q[0]
        odom.pose.pose.orientation.y = q[1]
        odom.pose.pose.orientation.z = q[2]
        odom.pose.pose.orientation.w = q[3]
        if dt > 0:
            odom.twist.twist.linear.x = dist / dt
            odom.twist.twist.angular.z = dyaw / dt
        self.pub.publish(odom)

        if self.tf_broadcaster is not None:
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.rotation.x = q[0]
            t.transform.rotation.y = q[1]
            t.transform.rotation.z = q[2]
            t.transform.rotation.w = q[3]
            self.tf_broadcaster.sendTransform(t)


def main() -> None:
    rospy.init_node("encoder_sim")
    EncoderSim()
    rospy.spin()


if __name__ == "__main__":
    main()
