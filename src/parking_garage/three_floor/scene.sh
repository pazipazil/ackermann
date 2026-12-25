#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=92
export GAZEBO_MODEL_PATH="$PWD:/usr/share/gazebo-11/models:$GAZEBO_MODEL_PATH"
export GAZEBO_MODEL_DATABASE_URI=""
export GAZEBO_MASTER_URI=http://localhost:11689
exec gazebo --verbose three.world
