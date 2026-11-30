"""Gazebo Harmonic (ros_gz) + RViz2 + robot_state_publisher.

  # Requires: ros-jazzy-ros-gz-sim, ros-jazzy-ros-gz-bridge
  source /opt/ros/jazzy/setup.bash
  cd ~/ros2_ws && colcon build --symlink-install
  source install/setup.bash
  ros2 launch robot_thi_nghiem_description gazebo.launch.py stage:=3

Note: URDF stages 2/3 use Gazebo Classic plugins (libgazebo_ros_*).
On Jazzy they need to be converted to gz-sim plugins / bridges. This scaffold
spawns the model from URDF and bridges basic topics; students add gz plugins.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context, *args, **kwargs):
    stage = context.launch_configurations.get("stage", "3")
    use_rviz = context.launch_configurations.get("use_rviz", "true")
    world_name = context.launch_configurations.get("world", "floor.sdf")

    share = Path(get_package_share_directory("robot_thi_nghiem_description"))
    urdf_path = share / "urdf" / f"robot_thi_nghiem_stage{stage}.urdf"
    if not urdf_path.is_file():
        raise FileNotFoundError(f"Missing URDF: {urdf_path}")

    robot_description = urdf_path.read_text(encoding="utf-8")
    world = share / "worlds" / world_name
    rviz_cfg = share / "rviz" / f"stage{stage}.rviz"
    gz_launch = Path(get_package_share_directory("ros_gz_sim")) / "launch" / "gz_sim.launch.py"

    actions = [
        SetEnvironmentVariable(
            name="GZ_SIM_RESOURCE_PATH",
            value=str(share.parent) + ":" + str(share),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz_launch)),
            launch_arguments={"gz_args": f"-r {world}"}.items(),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description, "use_sim_time": True}],
        ),
        Node(
            package="ros_gz_sim",
            executable="create",
            arguments=[
                "-name", "robot_thi_nghiem",
                "-topic", "robot_description",
                "-z", "0.05",
            ],
            output="screen",
        ),
        # Minimal bridge: clock + cmd_vel + odom + scan; students extend it for sensors.
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=[
                "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
                "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
            ],
            parameters=[{"use_sim_time": True}],
            output="screen",
        ),
    ]

    if stage == "1":
        actions.append(
            Node(
                package="joint_state_publisher",
                executable="joint_state_publisher",
                parameters=[{"use_sim_time": True}],
            )
        )

    if use_rviz.lower() in ("1", "true", "yes") and rviz_cfg.is_file():
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", str(rviz_cfg)],
                parameters=[{"use_sim_time": True}],
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("stage", default_value="3", description="1|2|3"),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument("world", default_value="floor.sdf"),
            OpaqueFunction(function=_setup),
        ]
    )
