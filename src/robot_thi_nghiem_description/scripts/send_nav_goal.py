#!/usr/bin/env python3
"""Gửi một Navigate goal (frame map) tới move_base — dùng thử A*+TEB không cần RViz."""
from __future__ import annotations

import argparse
import sys

import actionlib
import rospy
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from geometry_msgs.msg import Quaternion
import tf.transformations as tft


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("x", type=float, nargs="?", default=1.1)
    p.add_argument("y", type=float, nargs="?", default=0.25)
    p.add_argument("yaw", type=float, nargs="?", default=0.0, help="rad")
    p.add_argument("--timeout", type=float, default=120.0)
    args = p.parse_args()

    rospy.init_node("send_nav_goal")
    client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
    rospy.loginfo("waiting move_base ...")
    if not client.wait_for_server(rospy.Duration(30.0)):
        rospy.logerr("move_base server not available")
        return 1

    goal = MoveBaseGoal()
    goal.target_pose.header.frame_id = "map"
    goal.target_pose.header.stamp = rospy.Time.now()
    goal.target_pose.pose.position.x = args.x
    goal.target_pose.pose.position.y = args.y
    q = tft.quaternion_from_euler(0, 0, args.yaw)
    goal.target_pose.pose.orientation = Quaternion(*q)

    rospy.loginfo("goal map (%.3f, %.3f, yaw=%.3f)", args.x, args.y, args.yaw)
    client.send_goal(goal)
    finished = client.wait_for_result(rospy.Duration(args.timeout))
    if not finished:
        client.cancel_goal()
        rospy.logerr("timeout")
        return 2
    state = client.get_state()
    rospy.loginfo("result state=%s", state)
    # 3 = SUCCEEDED
    return 0 if state == 3 else 3


if __name__ == "__main__":
    try:
        sys.exit(main())
    except rospy.ROSInterruptException:
        sys.exit(0)
