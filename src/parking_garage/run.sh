#!/bin/bash
set -e
cd "$(dirname "$0")"
source ./env.sh
exec ros2 launch "$root/garage.launch.py" world:="$root/garage.world" gui:="${1:-true}"
