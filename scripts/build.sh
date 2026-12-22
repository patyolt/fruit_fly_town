#!/usr/bin/env bash
# Build, then run the tests:  bash scripts/build.sh [dev|headless|sanitize] [--no-tests]
# --no-tests builds only the programs (what the setup scripts do).
set -euo pipefail
cd "$(dirname "$0")/.."
preset=dev; tests=1
for arg in "$@"; do
  if [[ "$arg" == --no-tests ]]; then tests=0; else preset="$arg"; fi
done
# All cores, but at most one compile job per 2 GB of memory. Override: JOBS=4 bash scripts/build.sh
memory_gb=$(awk '/MemTotal/ {print int($2 / 1048576)}' /proc/meminfo)
jobs=$(nproc); (( jobs > memory_gb / 2 )) && jobs=$(( memory_gb / 2 ))
jobs="${JOBS:-$(( jobs > 1 ? jobs : 1 ))}"
cmake --preset "$preset"
if [[ $tests == 0 ]]; then
  cmake --build --preset "$preset" --parallel "$jobs" --target programs
else
  cmake --build --preset "$preset" --parallel "$jobs"
  ctest --preset "$preset"
fi
