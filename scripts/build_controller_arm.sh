#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
project="$root/Controller_Arm"
cmake -S "$project" -B "$project/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$project/build" --parallel 2
