source /opt/ros/humble/setup.bash
source "$HOME/.venvs/pct/bin/activate"
pct_cuda="$VIRTUAL_ENV/lib/python3.10/site-packages/nvidia"
export LD_LIBRARY_PATH="$pct_cuda/cuda_nvrtc/lib:$pct_cuda/cuda_runtime/lib:$LD_LIBRARY_PATH"
unset pct_cuda
pct_root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export LD_LIBRARY_PATH="$pct_root/planner/lib/3rdparty/gtsam-4.1.1/install/lib:$LD_LIBRARY_PATH"
unset pct_root
