#!/usr/bin/env python3
"""Spawn a URDF into Gazebo after a delay; copy the source param -> robot_description (for gazebo_ros_control)."""
from __future__ import annotations

import subprocess
import sys
import time

import rospy


def main() -> int:
    if len(sys.argv) < 9:
        print(
            "Usage: spawn_urdf_delayed.py DELAY_SEC SRC_PARAM MODEL_NAME X Y Z YAW",
            file=sys.stderr,
        )
        return 1

    delay = float(sys.argv[1])
    src_param = sys.argv[2]
    model_name = sys.argv[3]
    x, y, z, yaw = sys.argv[4:8]

    rospy.init_node("spawn_urdf_delayed", anonymous=True)
    time.sleep(delay)

    urdf = rospy.get_param(src_param)
    rospy.set_param("robot_description", urdf)

    cmd = [
        "rosrun",
        "gazebo_ros",
        "spawn_model",
        "-urdf",
        "-model",
        model_name,
        "-param",
        "robot_description",
        "-x",
        x,
        "-y",
        y,
        "-z",
        z,
        "-Y",
        yaw,
    ]
    rospy.loginfo("spawn_urdf_delayed: %s (from %s)", model_name, src_param)
    return subprocess.call(cmd)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except rospy.ROSInterruptException:
        sys.exit(0)
