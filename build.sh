#!/bin/sh
# Set EIGEN3_INCLUDE_DIR to a directory containing Eigen/Core if needed.
set -eu
cd "$(dirname "$0")"
target="${CTRV_BUILD:-build}"
if [ -z "${EIGEN3_INCLUDE_DIR:-}" ]; then
  for path in /opt/homebrew/include/eigen3 /usr/include/eigen3 /usr/local/include/eigen3 /opt/anaconda3/envs/*/lib/python*/site-packages/tensorflow/include; do
    if [ -r "$path/Eigen/Core" ]; then
      export EIGEN3_INCLUDE_DIR="$path"
      break
    fi
  done
fi
cmake -S . -B "$target" -DCMAKE_BUILD_TYPE=Release
cmake --build "$target" -j "${JOBS:-3}"
ctest --test-dir "$target" --output-on-failure
