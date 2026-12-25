import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    start_rviz = LaunchConfiguration('start_rviz', default='true')

    pkg_robot = get_package_share_directory('ackermann_robot')
    pkg_mapping = get_package_share_directory('ackermann_mapping')

    gazebo_3d_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_robot, 'launch', 'gazebo_3d.launch.py')
        )
    )

    cartographer_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_mapping, 'launch', 'cartographer_3d.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            # SLAM+导航场景下直接开启 2D 栅格投影，供 Nav2 使用
            'start_occupancy_grid': 'true'
        }.items(),
    )

    rviz_config = os.path.join(pkg_mapping, 'rviz', '3d_submaps.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
        condition=IfCondition(start_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('start_rviz', default_value='true'),
        gazebo_3d_launch,
        cartographer_launch,
        rviz_node,
    ])
