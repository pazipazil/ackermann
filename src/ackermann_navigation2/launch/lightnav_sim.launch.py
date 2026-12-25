from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from pathlib import Path


def generate_launch_description():
    robot = Path(get_package_share_directory("ackermann_robot"))
    navigation = Path(get_package_share_directory("ackermann_navigation2"))
    nav2 = Path(get_package_share_directory("nav2_bringup"))
    return LaunchDescription([
        DeclareLaunchArgument("server_url", default_value="ws://127.0.0.1:8050"),
        DeclareLaunchArgument("camera_topic", default_value="/depth_camera/image_raw"),
        DeclareLaunchArgument("world", default_value=str(robot / "worlds/lightnav_demo.world")),
        DeclareLaunchArgument("map", default_value=str(navigation / "maps/lightnav_demo.yaml")),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(robot / "launch/gazebo_ekf.launch.py")),
            launch_arguments={"world": LaunchConfiguration("world")}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav2 / "launch/bringup_launch.py")),
            launch_arguments={
                "map": LaunchConfiguration("map"),
                "params_file": str(navigation / "params/param_top_akm_bs_ekf.yaml"),
                "use_sim_time": "true",
            }.items(),
        ),
        Node(
            package="ackermann_navigation2",
            executable="lightnav_bridge",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "server_url": LaunchConfiguration("server_url"),
                "camera_topic": LaunchConfiguration("camera_topic"),
                "behavior_tree": str(navigation / "config/lightnav_nav_to_pose.xml"),
            }],
        ),
    ])
