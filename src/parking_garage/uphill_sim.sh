#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
source ./env.sh
exec ros2 launch "$root/../ackermann_robot/launch/gazebo_3d.launch.py" world:="$root/garage.world" gui:="${1:-false}" spawn_x:=30.0 spawn_z:=-2.60 spawn_yaw:=3.14159265
