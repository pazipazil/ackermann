here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
export GARAGE_DOMAIN=${THREE_DOMAIN:-94} GARAGE_PORT=${THREE_PORT:-11694}
source "$here/../env.sh"
export GAZEBO_MODEL_PATH="$here:$GAZEBO_MODEL_PATH"
source "$here/../../PCT_planner/pct_env.sh"
export OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1
