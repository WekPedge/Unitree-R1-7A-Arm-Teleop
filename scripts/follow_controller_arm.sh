#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
source "$root/drivers/install/setup.bash"
source "$root/Terminal_Control/install/local_setup.bash"
source "$root/scripts/control_scheduling.sh"
# The seven-axis mapper uses tiny linear systems. Avoid spinning up a pool
# of worker threads on systems linked against multithreaded BLAS.
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
r1_control_exec /usr/bin/python3 -B "$root/Controller_Arm/follow.py" "$@"
