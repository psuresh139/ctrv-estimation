# Source inside ComputeLab WSL. No changes to login files or the shared venv.
export CTRV_HOME="$HOME/computelab/ctrv-lab"
export CTRV_RUNS="$CTRV_HOME/runs"
export EIGEN3_INCLUDE_DIR="$CTRV_HOME/deps/eigen/usr/include/eigen3"
export PY="$HOME/computelab/envs/gpu/bin/python"
export CUDA_HOME=/usr/local/cuda
export PATH="$CUDA_HOME/bin:$(dirname "$PY"):$PATH"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
