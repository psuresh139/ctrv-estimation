#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/../.."
mkdir -p build
g++ -O3 -fPIC -std=c++17 -shared -Iinclude -I"$EIGEN3_INCLUDE_DIR" src/bicycle.cpp src/model.cpp -o build/libmoments_cpu.so
nvcc -O3 -std=c++17 -arch=sm_86 -Xcompiler=-fPIC,-fopenmp -shared experiments/cuda/moments.cu -Lbuild -lmoments_cpu -o build/libmoments_gpu.so
