#!/usr/bin/env bash
# Start an isolated simulation, the lidar navigator and an interactive RViz.
set -e
cd "$(dirname "$0")"
export GARAGE_DOMAIN=${UPHILL_DOMAIN:-88} GARAGE_PORT=${UPHILL_PORT:-11488}
source ./env.sh
exec 9>"/tmp/garage-uphill-$GARAGE_PORT.lock"
flock -n 9 || { echo "Uphill simulation already running"; exit 1; }
gui=false
obstacle=true
rviz=true
for option in "$@"; do
  case "$option" in
    --gazebo) gui=true ;;
    --clear) obstacle=false ;;
    --no-rviz) rviz=false ;;
    *) echo "Usage: ./uphill.sh [--gazebo] [--clear] [--no-rviz]"; exit 2 ;;
  esac
done
pids=()
cleanup() {
    trap - INT TERM EXIT
    for pid in "${pids[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
    for attempt in {1..30}; do
        if ! kill -0 "${pids[@]}" 2>/dev/null; then break; fi
        sleep .1
    done
    for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
    wait || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
setsid ./uphill_sim.sh "$gui" >data/simulation.log 2>&1 &
pids+=("$!")
if "$obstacle"; then
    ./add_obstacle.sh || { tail -20 data/simulation.log; exit 1; }
fi
if "$rviz"; then
    setsid rviz2 -d "$root/uphill.rviz" &
    pids+=("$!")
fi
source ../PCT_planner/pct_env.sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
setsid python -u navigate.py &
pids+=("$!")
wait -n "${pids[@]}"
