#!/usr/bin/env bash
set -eo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
root=$(dirname "$here")
umask 077
export PYTHONDONTWRITEBYTECODE=1
source "$root/drivers/install/setup.bash"
source "$root/Terminal_Control/install/local_setup.bash"
source "$root/scripts/control_scheduling.sh"
export ROS_HOME="$here/.run/ros" ROS_LOG_DIR="$here/.run/ros/log" XDG_CACHE_HOME="$here/.cache"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
mkdir -p "$ROS_LOG_DIR"
r1_control_exec /usr/bin/python3 -B -u "$here/teleop.py" "$@"
