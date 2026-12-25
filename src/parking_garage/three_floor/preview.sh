#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
source ../../PCT_planner/pct_env.sh
export ROS_DOMAIN_ID=92
config=three.rviz
if [[ $# -gt 0 ]]; then config=live.rviz; fi
python preview.py "$@" &
pid=$!
trap 'kill -TERM "$pid" 2>/dev/null || true' EXIT
rviz2 -d "$PWD/$config"
