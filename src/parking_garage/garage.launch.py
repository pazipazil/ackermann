import importlib.util
from pathlib import Path

from launch.actions import TimerAction
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parent


def generate_launch_description():
    filename = ROOT.parent / "ackermann_robot/launch/gazebo_3d.launch.py"
    spec = importlib.util.spec_from_file_location("car_3d", filename)
    car = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(car)
    desc = car.generate_launch_description()
    desc.add_action(
        TimerAction(
            period=8.0,
            actions=[
                Node(
                    package="cartographer_ros",
                    executable="cartographer_node",
                    parameters=[{"use_sim_time": True}],
                    output="screen",
                    arguments=[
                        "-configuration_directory",
                        str(ROOT),
                        "-configuration_basename",
                        "garage.lua",
                    ],
                    remappings=[("points2", "/points_raw"), ("imu", "/imu/data")],
                )
            ],
        )
    )
    return desc
