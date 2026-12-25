root=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source /opt/ros/humble/setup.bash
source "$root/../../install/setup.bash"
export ROS_DOMAIN_ID=${GARAGE_DOMAIN:-87}
export GAZEBO_MASTER_URI=http://localhost:${GARAGE_PORT:-11487}
export GAZEBO_MODEL_DATABASE_URI=""
export GAZEBO_MODEL_PATH="/usr/share/gazebo-11/models:$GAZEBO_MODEL_PATH"
