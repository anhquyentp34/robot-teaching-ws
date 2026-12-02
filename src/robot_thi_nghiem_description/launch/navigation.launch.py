"""Nav2 (map_server + AMCL + NavFn A* + RPP/DWB) for the experimental robot — lab 5.

Prerequisite: Gazebo stage 3 is running (/scan, /odom, TF odom->base_link), slam_toolbox is OFF.
Do not run teleop at the same time (teleop overrides Nav2's /cmd_vel).

  ros2 launch robot_thi_nghiem_description navigation.launch.py \
      map:=maps/lab_arena.yaml controller:=rpp

  controller:=rpp|dwb     rpp = replaces TEB (forward-only, default, tested);
                          dwb = equivalent to Noetic's DWA (experimental)
  map:=...                default: maps/lab_arena_gt.yaml in the package
  initial_pose_x/y/yaw    default = lab spawn (1.0, 1.325, 0.0)
"""
import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

PKG = "robot_thi_nghiem_description"


def _truthy(v):
    return str(v).lower() in ("1", "true", "yes", "on")


def _setup(context, *args, **kwargs):
    cfg = context.launch_configurations
    share = Path(get_package_share_directory(PKG))
    nav2_share = Path(get_package_share_directory("nav2_bringup"))

    controller = cfg.get("controller", "rpp")
    if controller not in ("dwb", "rpp"):
        raise RuntimeError("controller must be dwb|rpp")
    params_name = "nav2_params.yaml" if controller == "rpp" else "nav2_params_dwb.yaml"
    params = yaml.safe_load((share / "config" / params_name).read_text(encoding="utf-8"))
    ip = params["amcl"]["ros__parameters"]["initial_pose"]
    for key, arg in (("x", "initial_pose_x"), ("y", "initial_pose_y"), ("yaw", "initial_pose_yaw")):
        if cfg.get(arg):
            ip[key] = float(cfg[arg])
    tmp = Path(tempfile.mkdtemp(prefix="nav2_params_")) / params_name
    tmp.write_text(yaml.safe_dump(params, sort_keys=False), encoding="utf-8")

    map_file = cfg.get("map") or str(share / "maps" / "lab_arena_gt.yaml")
    map_path = Path(map_file).expanduser().resolve()
    if not map_path.is_file():
        raise FileNotFoundError(f"Map not found: {map_path}")

    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav2_share / "launch" / "bringup_launch.py")),
            launch_arguments={
                "map": str(map_path),
                "params_file": str(tmp),
                "use_sim_time": "true",
                "autostart": "true",
                "use_composition": "False",
            }.items(),
        )
    ]
    if _truthy(cfg.get("use_rviz", "true")):
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz_navigation",
                arguments=["-d", str(share / "rviz" / "navigation.rviz")],
                parameters=[{"use_sim_time": True}],
                output="screen",
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("map", default_value=""),
            DeclareLaunchArgument("controller", default_value="rpp"),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument("initial_pose_x", default_value=""),
            DeclareLaunchArgument("initial_pose_y", default_value=""),
            DeclareLaunchArgument("initial_pose_yaw", default_value=""),
            OpaqueFunction(function=_setup),
        ]
    )
