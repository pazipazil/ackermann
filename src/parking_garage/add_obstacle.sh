#!/bin/bash
set -e
cd "$(dirname "$0")"
source ./env.sh
ros2 run gazebo_ros spawn_entity.py -entity temporary_crate -file "$root/obstacle.sdf" -x 15 -y 0 -z -1.12 -P 0.14889
