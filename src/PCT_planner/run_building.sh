#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
source pct_env.sh
export ROS_DOMAIN_ID="${PCT_DOMAIN_ID:-89}"
python -u run_ros2_interactive.py --scene Building --skip-tomo &
planner_pid=$!
trap 'kill "$planner_pid" 2>/dev/null || true' EXIT
if [[ ${1:-} != --manual ]]; then
    python verify_building.py
fi
rviz2 -d "$PWD/rsc/rviz/building.rviz"
