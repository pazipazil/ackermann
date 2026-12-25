#!/usr/bin/env bash
# Plan from the original cloud, drive in a fresh simulator, then verify the run.
set -eo pipefail
cd "$(dirname "$0")"
source ./env.sh
case "${1:-turns}" in
    turns|crate) flags=(); prefix="" ;;
    cross) flags=(--cross); prefix=cross_ ;;
    goal) [[ $# == 5 ]] || { echo "Usage: $0 goal FLOOR X Y YAW_DEG" >&2; exit 2; } ;;
    pick) [[ $# == 2 ]] || { echo "Usage: $0 pick FLOOR" >&2; exit 2; } ;;
    *) echo "Usage: $0 turns|cross|crate|pick FLOOR|goal FLOOR X Y YAW_DEG" >&2; exit 2 ;;
esac
mode=${1:-turns}
exec 9>"/tmp/ackermann-three-$ROS_DOMAIN_ID.lock"
flock -n 9 || { echo "ROS domain $ROS_DOMAIN_ID already running" >&2; exit 1; }
if (echo >/dev/tcp/localhost/"$GARAGE_PORT") 2>/dev/null; then
    echo "Gazebo port $GARAGE_PORT already in use" >&2
    exit 1
fi
out="runs/$(date +%Y%m%d-%H%M%S)-$mode"
mkdir -p runs
mkdir "$out"
echo "Logs: $here/$out"
if [[ "$mode" == goal || "$mode" == pick ]]; then
    python -u goal.py "$out" "${@:2}" | tee "$out/pct.log"
else
    ./test.sh "${flags[@]}" >"$out/pct.log" 2>&1 || { tail -20 "$out/pct.log"; exit 1; }
    python route.py "${flags[@]}"
    cp "${prefix}drive.csv" "$out/drive.csv"
    cp "${prefix}candidate.csv" "$out/candidate.csv"
fi
setsid ./sim.sh "${GUI:-false}" >"$out/gazebo.log" 2>&1 &
sim=$!
cleanup() {
    if [[ -n "$observer" ]]; then kill "$observer" 2>/dev/null || true; fi
    kill -INT -- "-$sim" 2>/dev/null || true
    wait "$sim" || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
for i in {1..60}; do
    kill -0 "$sim"
    if grep -q 'activated .*ackermann_steering_controller' "$out/gazebo.log"; then break; fi
    sleep 1
done
grep -q 'activated .*ackermann_steering_controller' "$out/gazebo.log" || { tail -20 "$out/gazebo.log"; exit 1; }
if [[ "$mode" == crate ]]; then
    ros2 run gazebo_ros spawn_entity.py -entity temporary_crate -file "$root/obstacle.sdf" -x -3.89 -y 4.31 -z .38
    touch "$out/crate"
fi
python audit.py >"$out/truth.csv" &
observer=$!
sleep 1
echo "Driving. For live RViz run ./preview.sh $out"
python drive.py "$out/drive.csv" >"$out/tracking.csv"
sleep 1
kill "$observer"
wait "$observer" || true
observer=""
python verify.py "$out"
