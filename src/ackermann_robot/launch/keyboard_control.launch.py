# keyboard_control.launch.py
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    
    # 键盘控制节点
    keyboard_control = Node(
        package='teleop_twist_keyboard',
        executable='teleop_twist_keyboard',
        name='teleop_twist_keyboard',
        output='screen',
        prefix='xterm -e',  # 在新终端窗口中运行
    )
    
    ld = LaunchDescription()
    ld.add_action(keyboard_control)
    
    return ld