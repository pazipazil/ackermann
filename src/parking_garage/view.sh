#!/bin/bash
set -e
cd "$(dirname "$0")"
source ./env.sh
source ../PCT_planner/pct_env.sh
python display.py &
pid=$!
trap 'kill -TERM "$pid" 2>/dev/null || true' EXIT
rviz2 -d "$root/garage.rviz"
