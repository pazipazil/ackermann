import os
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # 包名
    package_name = 'ackermann_mapping' 
    
    # 获取配置路径
    pkg_share = get_package_share_directory(package_name)
    cartographer_config_dir = os.path.join(pkg_share, 'config')
    
    # 使用刚才创建的 3D lua 文件
    configuration_basename = 'ackermann_3d.lua'

    # 可选：是否发布 2D 栅格地图（默认 false，保持纯 3D 建图）
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    start_occupancy_grid = LaunchConfiguration('start_occupancy_grid', default='false')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('start_occupancy_grid', default_value='false'),
        
        # 1. Cartographer Node (3D)
        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=[
                '-configuration_directory', cartographer_config_dir,
                '-configuration_basename', configuration_basename
            ],
            remappings=[
                # points2 是 Cartographer 默认的点云输入话题
                # /points_raw 是我们在 sensors.xacro 中配置的输出话题
                ('points2', '/points_raw'), 
                ('odom', '/odom_combined'),
                ('imu', '/imu/data'),
            ]
        ),

        # 2. Occupancy Grid Node (可选 2D 栅格投影，用于 Nav2；默认关闭)
        Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            name='cartographer_occupancy_grid_node',
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time},
                {'resolution': 0.05}
            ],
            condition=IfCondition(start_occupancy_grid),
        ),
    ])
