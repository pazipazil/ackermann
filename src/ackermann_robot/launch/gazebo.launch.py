# gazebo.launch.py
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution, Command, LaunchConfiguration
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory, get_package_prefix

def generate_launch_description():
    package_name = 'ackermann_robot'
    pkg_share = get_package_share_directory(package_name)

    # 1. 解析 URDF (XACRO)
    xacro_file = os.path.join(pkg_share, 'xacro', 'robot.xacro')
    robot_description_content = ParameterValue(
        Command(['xacro ', xacro_file]),
        value_type=str
    )

    world_default = os.path.join(pkg_share, 'worlds', 'obstacle_course.world')
    world = LaunchConfiguration('world')

    # 设置 GAZEBO_MODEL_PATH
    pkg_share_env = os.pathsep + os.path.join(get_package_prefix(package_name), 'share')
    if 'GAZEBO_MODEL_PATH' in os.environ:
        os.environ['GAZEBO_MODEL_PATH'] += pkg_share_env
    else:
        os.environ['GAZEBO_MODEL_PATH'] = "/usr/share/gazebo-11/models" + pkg_share_env

    # 2. 启动 Robot State Publisher (发布 TF)
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_description': robot_description_content
        }]
    )
    
    # 3. 启动 Gazebo
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('gazebo_ros'),
                'launch',
                'gazebo.launch.py'
            ])
        ]),
        launch_arguments={
            'world': world,
            'verbose': 'true',
            'pause': 'false'
        }.items()
    )
    
    # 4. 在 Gazebo 中生成模型 (Spawn Entity)
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'ackermann_robot',
            '-topic', 'robot_description',
            '-x', '0.0',
            '-y', '0.0', 
            '-z', '0.1',
            '-Y', '0.0'
        ],
        output='screen'
    )

    # 5. 加载 ROS 2 Controllers
    load_joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen"
    )

    load_ackermann_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["ackermann_steering_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    # ================= 启动 cmd_vel_stamper 节点 =================
    cmd_vel_stamper_node = Node(
        package='ackermann_robot',
        executable='cmd_vel_stamper.py', # 如果报错找不到，请检查 CMakeLists.txt 是否安装了此脚本
        name='cmd_vel_stamper',
        output='screen',
        parameters=[{'use_sim_time': True}] # 关键：让节点使用仿真时间，保证时间戳与 Gazebo 同步
    )
    # ===================================================================
    # ================= 返回 Launch Description =================
    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=world_default,
            description='Path to the Gazebo world file'
        ),
        robot_state_publisher,
        gazebo_launch,
        spawn_entity,
        
        # 立即启动转换节点，不需要等待其他事件
        cmd_vel_stamper_node,

        # 注册事件：当 spawn_entity 退出(完成)后，再加载 joint_state_broadcaster
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=spawn_entity,
                on_exit=[load_joint_state_broadcaster],
            )
        ),
        
        # 注册事件：当 joint_state_broadcaster 加载完成后，再加载 ackermann_controller
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=load_joint_state_broadcaster,
                on_exit=[load_ackermann_controller],
            )
        ),
    ])
