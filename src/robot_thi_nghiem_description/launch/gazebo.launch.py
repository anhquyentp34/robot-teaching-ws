"""Gazebo Harmonic (gz-sim) + ros_gz_bridge + RViz2 + experimental robot (CAD meshes).

  ros2 launch robot_thi_nghiem_description gazebo.launch.py stage:=3 world:=lab_arena

Parameters:
  stage:=1|2|3        1=CAD+caster, 2=+diff drive, 3=+lidar C1 +camera D436 (default 3)
  world:=default|lab_arena|lab_arena_obstacles   (default = floor.sdf)
  use_rviz:=true|false
  gui:=true|false     false = gz server only (no Gazebo window)
  headless_rendering:=true   (server without GPU/display, e.g. Docker/CI)
  spawn_x/spawn_y/spawn_yaw   default: lab_* = (1.0, 1.325, 0.0), default = (0, 0, 0)

Drive the robot (in another terminal):  ros2 run teleop_twist_keyboard teleop_twist_keyboard
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

PKG = "robot_thi_nghiem_description"
WORLDS = {
    "default": "floor.sdf",
    "lab_arena": "lab_arena.sdf",
    "lab_arena_obstacles": "lab_arena_obstacles.sdf",
}
# <world name=...> in each SDF file (gz names the joint_state topic after it).
GZ_WORLD_NAMES = {
    "default": "robot_thi_nghiem_floor",
    "lab_arena": "lab_arena",
    "lab_arena_obstacles": "lab_arena_obstacles",
}
LAB_SPAWN = ("1.0", "1.325", "0.0")


def _truthy(value):
    return str(value).lower() in ("1", "true", "yes", "on")


def _bridge_args(stage, gz_world):
    args = ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"]
    if stage >= 2:
        args += [
            "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
            "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            "/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
            f"/world/{gz_world}/model/robot_thi_nghiem/joint_state"
            "@sensor_msgs/msg/JointState[gz.msgs.Model",
        ]
    if stage >= 3:
        args += [
            "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
            "/camera/color/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
            "/camera/color/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            "/camera/depth/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
            "/camera/depth/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            "/camera/depth/image_raw/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked",
        ]
    return args


def _setup(context, *args, **kwargs):
    cfg = context.launch_configurations
    stage = int(cfg.get("stage", "3"))
    world = cfg.get("world", "default")
    if world not in WORLDS:
        raise RuntimeError(f"world must be one of {sorted(WORLDS)}, got '{world}'")
    use_rviz = _truthy(cfg.get("use_rviz", "true"))
    gui = _truthy(cfg.get("gui", "true"))

    is_lab = world != "default"
    sx = cfg.get("spawn_x") or (LAB_SPAWN[0] if is_lab else "0.0")
    sy = cfg.get("spawn_y") or (LAB_SPAWN[1] if is_lab else "0.0")
    syaw = cfg.get("spawn_yaw") or (LAB_SPAWN[2] if is_lab else "0.0")

    share = Path(get_package_share_directory(PKG))
    urdf_path = share / "urdf" / f"robot_thi_nghiem_stage{stage}.urdf"
    if not urdf_path.is_file():
        raise FileNotFoundError(f"Missing URDF: {urdf_path} (run scripts/build_gz_urdf.py --all)")
    robot_description = urdf_path.read_text(encoding="utf-8")
    # Gazebo needs absolute file:// paths for meshes; RViz/robot_state_publisher keep package://.
    gz_urdf = robot_description.replace(f"package://{PKG}", f"file://{share}")

    world_file = share / "worlds" / WORLDS[world]
    rviz_cfg = share / "rviz" / f"stage{stage}.rviz"
    gz_launch = Path(get_package_share_directory("ros_gz_sim")) / "launch" / "gz_sim.launch.py"

    gz_args = f"-r -v 2 {world_file}" if gui else f"-r -s -v 2 {world_file}"
    if _truthy(cfg.get("headless_rendering", "false")):
        # Machine without display/GPU (CI, Docker): render sensors with EGL.
        gz_args += " --headless-rendering"

    actions = [
        SetEnvironmentVariable(
            name="GZ_SIM_RESOURCE_PATH",
            value=str(share.parent) + ":" + str(share),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz_launch)),
            launch_arguments={"gz_args": gz_args}.items(),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description, "use_sim_time": True}],
            output="screen",
        ),
        Node(
            package="ros_gz_sim",
            executable="create",
            arguments=[
                "-name", "robot_thi_nghiem",
                "-string", gz_urdf,
                "-x", sx, "-y", sy, "-z", "0.0325", "-Y", syaw,
            ],
            output="screen",
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=_bridge_args(stage, GZ_WORLD_NAMES[world]),
            parameters=[{"use_sim_time": True}],
            remappings=[
                (f"/world/{GZ_WORLD_NAMES[world]}/model/robot_thi_nghiem/joint_state", "/joint_states"),
            ],
            output="screen",
        ),
    ]

    if stage == 1:
        actions.append(
            Node(
                package="joint_state_publisher",
                executable="joint_state_publisher",
                parameters=[{"use_sim_time": True}],
            )
        )

    if use_rviz and rviz_cfg.is_file():
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", str(rviz_cfg)],
                parameters=[{"use_sim_time": True}],
                output="screen",
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("stage", default_value="3", description="1|2|3"),
            DeclareLaunchArgument(
                "world",
                default_value="default",
                description="default | lab_arena | lab_arena_obstacles",
            ),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("headless_rendering", default_value="false"),
            DeclareLaunchArgument("spawn_x", default_value=""),
            DeclareLaunchArgument("spawn_y", default_value=""),
            DeclareLaunchArgument("spawn_yaw", default_value=""),
            OpaqueFunction(function=_setup),
        ]
    )
