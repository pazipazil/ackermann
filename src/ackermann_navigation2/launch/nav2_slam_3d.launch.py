import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.conditions import IfCondition

def generate_launch_description():
    # 1. 定义包路径
    pkg_nav2_dir = get_package_share_directory('ackermann_navigation2')
    pkg_map_dir = get_package_share_directory('ackermann_mapping')
    pkg_robot_dir = get_package_share_directory('ackermann_robot')
    pkg_nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    # 2. 声明配置参数
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_robot_dir, 'launch', 'gazebo_3d.launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('simulation')),
    )

    # [关键] 指向刚才修改过的支持 3D 点云的参数文件
    nav2_params_path = os.path.join(pkg_nav2_dir, 'params', 'nav2_params_3d.yaml')

    # 3. 包含 Cartographer 3D 建图 (SLAM)
    # 这会启动 cartographer_node (3D) 和 occupancy_grid_node (3D转2D栅格)
    # 引用自你提供的
    cartographer_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_map_dir, 'launch', 'cartographer_3d.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            # 开启 2D 栅格投影，供 Nav2 代价地图/规划使用
            'start_occupancy_grid': 'true'
        }.items()
    )

    # 4. 使用 nav2_bringup 自带的 navigation_launch.py，节点集合保持默认导航栈
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup_dir, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': nav2_params_path,
            'autostart': 'true',
            'use_composition': 'False',
            'container_name': 'nav2_container'
        }.items()
    )

    # 5. RViz (使用 3D 导航专用的配置)
    # 建议保存一个新的 rviz 配置，包含 PointCloud2 显示
    rviz_config_path = os.path.join(pkg_nav2_dir, 'rviz', 'nav2_3d_view.rviz')
    
    # 如果没有专用配置，暂时使用默认的，启动后记得手动添加 PointCloud2
    if not os.path.exists(rviz_config_path):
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
        DeclareLaunchArgument('simulation', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        simulation,
        cartographer_launch,
        nav2_launch,
        rviz_node
    ])
