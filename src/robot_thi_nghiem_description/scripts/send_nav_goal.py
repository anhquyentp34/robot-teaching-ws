#!/usr/bin/env python3
"""Send a NavigateToPose goal (map frame) to Nav2 — try A* + the controller without RViz.

  ros2 run robot_thi_nghiem_description send_nav_goal.py 1.4 1.3 0.0
"""
import argparse
import math
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from action_msgs.msg import GoalStatus


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("x", type=float, nargs="?", default=1.1)
    ap.add_argument("y", type=float, nargs="?", default=0.25)
    ap.add_argument("yaw", type=float, nargs="?", default=0.0, help="rad")
    ap.add_argument("--timeout", type=float, default=120.0)
    args, ros_args = ap.parse_known_args()

    rclpy.init(args=ros_args)
    node = Node("send_nav_goal", parameter_overrides=[])
    node.set_parameters([rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
    client = ActionClient(node, NavigateToPose, "navigate_to_pose")
    node.get_logger().info("waiting navigate_to_pose ...")
    if not client.wait_for_server(timeout_sec=30.0):
        node.get_logger().error("navigate_to_pose server not available")
        return 1

    goal = NavigateToPose.Goal()
    goal.pose = PoseStamped()
    goal.pose.header.frame_id = "map"
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x = args.x
    goal.pose.pose.position.y = args.y
    goal.pose.pose.orientation.z = math.sin(args.yaw / 2.0)
    goal.pose.pose.orientation.w = math.cos(args.yaw / 2.0)
    node.get_logger().info(f"goal map ({args.x:.3f}, {args.y:.3f}, yaw={args.yaw:.3f})")

    fut = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
    handle = fut.result()
    if handle is None or not handle.accepted:
        node.get_logger().error("goal rejected")
        return 3
    res_fut = handle.get_result_async()
    rclpy.spin_until_future_complete(node, res_fut, timeout_sec=args.timeout)
    if not res_fut.done():
        handle.cancel_goal_async()
        node.get_logger().error("timeout")
        return 2
    status = res_fut.result().status
    node.get_logger().info(f"result status={status} (4=SUCCEEDED)")
    return 0 if status == GoalStatus.STATUS_SUCCEEDED else 3


if __name__ == "__main__":
    sys.exit(main())
