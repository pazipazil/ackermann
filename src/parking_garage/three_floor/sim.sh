#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
source ./env.sh
exec ros2 launch "$here/../../ackermann_robot/launch/gazebo_3d.launch.py" world:="$here/three.world" gui:="${1:-false}" spawn_y:=0.30449 spawn_yaw:=1.57079632679
