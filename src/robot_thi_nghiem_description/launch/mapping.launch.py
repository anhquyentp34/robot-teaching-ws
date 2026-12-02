"""SLAM slam_toolbox (online async) on the experimental robot — lab 4 (mapping).

Prerequisite: Gazebo is running stage 3 (/scan, /odom, TF odom->base_link available).
Following the DiffBot pattern: T1 = Gazebo WITHOUT RViz (gazebo.launch.py use_rviz:=false),
T2 = this launch file (opens RViz2 mapping.rviz itself: Fixed Frame=map, Map=/map).

  ros2 launch robot_thi_nghiem_description mapping.launch.py
  # save the map:
  ros2 run nav2_map_server map_saver_cli -f maps/lab_arena
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = "robot_thi_nghiem_description"


def generate_launch_description():
    share = Path(get_package_share_directory(PKG))
    slam_share = Path(get_package_share_directory("slam_toolbox"))

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(slam_share / "launch" / "online_async_launch.py")),
        launch_arguments={
            "slam_params_file": str(share / "config" / "slam_toolbox.yaml"),
            "use_sim_time": "true",
        }.items(),
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz_mapping",
        arguments=["-d", LaunchConfiguration("rviz_config")],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        output="screen",
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument(
                "rviz_config", default_value=str(share / "rviz" / "mapping.rviz")
            ),
            slam,
            rviz,
        ]
    )
