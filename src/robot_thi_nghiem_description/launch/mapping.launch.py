"""SLAM slam_toolbox (online async) trên robot thí nghiệm — bài 4 (mapping).

Điều kiện: Gazebo đang chạy stage 3 (có /scan, /odom, TF odom->base_link).
Theo mẫu DiffBot: T1 = Gazebo KHÔNG RViz (gazebo.launch.py use_rviz:=false),
T2 = launch này (tự mở RViz2 mapping.rviz: Fixed Frame=map, Map=/map).

  ros2 launch robot_thi_nghiem_description mapping.launch.py
  # lưu map:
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
