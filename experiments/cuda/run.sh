#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
: "${CPY:?Set CPY to the control environment interpreter}" "${REVISION:?Specify Git revision}"
input=${1:?Supply recovery trace .npz}
output=${2:?Supply a new output directory}
export OMP_DYNAMIC=false OMP_WAIT_POLICY=PASSIVE
export LD_LIBRARY_PATH="$PWD/build:${LD_LIBRARY_PATH:-}"
experiments/cuda/build.sh
"$CPY" -u experiments/cuda/benchmark.py "$input" "$output" --repeats 20
{
  date -u
  nvcc --version
  g++ --version
  nvidia-smi --query-gpu=name,power.draw,temperature.gpu,driver_version --format=csv
} > "$output/toolchain.txt"
"$CPY" -u experiments/cuda/feedback.py "$output/feedback.json"
