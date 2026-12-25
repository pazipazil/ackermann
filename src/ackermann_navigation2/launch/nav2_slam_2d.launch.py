import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # 1. Define Package Directories
    # We assume 'nav2_slam.launch.py' and 'cartographer_mapping.launch.py' are in this package
    pkg_nav2_dir = get_package_share_directory('ackermann_navigation2')
    pkg_map_dir = get_package_share_directory('ackermann_mapping')
    pkg_robot_dir = get_package_share_directory('ackermann_robot')
    pkg_nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    # 2. Configuration Variables
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    
    # Path to your nav2_params.yaml (ensure this file exists in /params folder)
    nav2_params_path = os.path.join(pkg_nav2_dir, 'params', 'param_top_akm_bs_ekf.yaml')


    # 4. Include Cartographer (SLAM)
    # We look for this file in CURRENT package 'ackermann_navigation2'
    cartographer_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_map_dir, 'launch', 'cartographer_2d.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    # 5. Include Nav2 (Navigation ONLY - No AMCL, No Map Server)
    # We use navigation_launch.py which launches planner, controller, behavior server, etc.
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup_dir, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': nav2_params_path,
            'autostart': 'true'
        }.items()
    )

    # 6. RViz
    rviz_config_path = os.path.join(pkg_nav2_bringup_dir, 'rviz', 'nav2_default_view.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_path],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    return LaunchDescription([
        cartographer_launch,
        nav2_launch,
        rviz_node
    ])
