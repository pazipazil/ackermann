#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
export GARAGE_DOMAIN=${UPHILL_DOMAIN:-88}
source ./env.sh
timeout 5 ros2 topic pub --once /garage/cancel std_msgs/msg/Empty '{}'
