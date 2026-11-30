"""RViz2 + robot_state_publisher without Gazebo.

  source install/setup.bash
  ros2 launch robot_thi_nghiem_description display.launch.py stage:=1
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context, *args, **kwargs):
    stage = context.launch_configurations.get("stage", "3")
    use_jsp = context.launch_configurations.get("use_joint_state_publisher", "true")
    use_rviz = context.launch_configurations.get("use_rviz", "true")

    share = Path(get_package_share_directory("robot_thi_nghiem_description"))
    urdf_path = share / "urdf" / f"robot_thi_nghiem_stage{stage}.urdf"
    if not urdf_path.is_file():
        raise FileNotFoundError(f"Missing URDF: {urdf_path}")

    robot_description = urdf_path.read_text(encoding="utf-8")
    rviz_cfg = share / "rviz" / f"stage{stage}.rviz"

    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description, "use_sim_time": False}],
        ),
    ]
    if use_jsp.lower() in ("1", "true", "yes"):
        nodes.append(
            Node(
                package="joint_state_publisher",
                executable="joint_state_publisher",
            )
        )
    if use_rviz.lower() in ("1", "true", "yes") and rviz_cfg.is_file():
        nodes.append(
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", str(rviz_cfg)],
            )
        )
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("stage", default_value="3", description="1|2|3"),
            DeclareLaunchArgument("use_joint_state_publisher", default_value="true"),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            OpaqueFunction(function=_setup),
        ]
    )
