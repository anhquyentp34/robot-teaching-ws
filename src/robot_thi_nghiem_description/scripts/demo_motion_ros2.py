#!/usr/bin/env python3
"""ROS 2 Jazzy motion demo: forward/reverse/rotate + R=1 m circular path.

  ros2 run robot_thi_nghiem_description demo_motion_ros2.py
  # or: ros2 run ... demo_motion_ros2.py --ros-args -p circle_only:=true

Note: this does not call Gazebo Classic /gazebo/set_model_state.
Reset pose on gz-sim using the GUI or `gz service` (see the Jazzy README).
"""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

VX = 0.30
WZ = 0.50
CIRCLE_CX = 0.0
CIRCLE_CY = 0.0
CIRCLE_R = 1.0
CIRCLE_VX = 0.22


def wrap_pi(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class DemoMotion(Node):
    def __init__(self):
        super().__init__("demo_motion_ros2")
        self.declare_parameter("circle_only", False)
        self.pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.odom = None
        self.create_subscription(Odometry, "odom", self._on_odom, 10)

    def _on_odom(self, msg: Odometry):
        self.odom = msg

    def drive(self, vx: float, wz: float, dur: float, label: str = ""):
        if label:
            self.get_logger().info(f"{label} (vx={vx:.2f} wz={wz:.2f} t={dur:.1f}s)")
        tw = Twist()
        tw.linear.x = vx
        tw.angular.z = wz
        t0 = time.time()
        while time.time() - t0 < dur and rclpy.ok():
            self.pub.publish(tw)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.pub.publish(Twist())
        time.sleep(0.4)

    def wait_odom(self, timeout=10.0):
        t0 = time.time()
        while self.odom is None and time.time() - t0 < timeout and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.odom is not None

    def circle_once(self):
        """Pure pursuit around (0,0) with R=1."""
        self.get_logger().info(f"Circle R={CIRCLE_R} m around ({CIRCLE_CX},{CIRCLE_CY})")
        if not self.wait_odom():
            self.get_logger().warn("No /odom yet; running estimated open-loop motion")
            # open-loop: omega = v/R
            self.drive(CIRCLE_VX, CIRCLE_VX / CIRCLE_R, 2.0 * math.pi * CIRCLE_R / CIRCLE_VX, "circle open-loop")
            return

        t0 = time.time()
        # ~1 lap plus buffer
        deadline = t0 + (2.0 * math.pi * CIRCLE_R / CIRCLE_VX) * 1.35
        while time.time() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.odom is None:
                continue
            p = self.odom.pose.pose.position
            q = self.odom.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            dx = CIRCLE_CX - p.x
            dy = CIRCLE_CY - p.y
            # Target point on the arc: tangent heading.
            ang_to_c = math.atan2(dy, dx)
            # Tangent (perpendicular) in CCW direction.
            tgt_yaw = wrap_pi(ang_to_c + math.pi / 2.0)
            # Hold radius: adjust yaw based on radial error.
            r = math.hypot(p.x - CIRCLE_CX, p.y - CIRCLE_CY)
            err_r = r - CIRCLE_R
            yaw_cmd = wrap_pi(tgt_yaw - 0.8 * err_r)
            err_yaw = wrap_pi(yaw_cmd - yaw)
            wz = 1.8 * err_yaw + CIRCLE_VX / max(CIRCLE_R, 0.05)
            tw = Twist()
            tw.linear.x = CIRCLE_VX
            tw.angular.z = max(-1.2, min(1.2, wz))
            self.pub.publish(tw)
        self.pub.publish(Twist())

    def run(self):
        circle_only = self.get_parameter("circle_only").get_parameter_value().bool_value
        time.sleep(1.0)
        if not circle_only:
            self.drive(VX, 0.0, 2.0 / VX, "Forward ~2 m")
            self.drive(-VX, 0.0, 1.0 / VX, "Reverse ~1 m")
            self.drive(0.0, WZ, 2.0 * math.pi / WZ, "Rotate +360 deg")
            self.drive(0.0, -WZ, 2.0 * math.pi / WZ, "Rotate -360 deg")
        self.circle_once()
        self.get_logger().info("demo_motion_ros2 complete")


def main():
    rclpy.init()
    node = DemoMotion()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
