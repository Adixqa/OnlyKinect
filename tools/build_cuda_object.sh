#!/bin/sh

set -e
out=$1
shift
mkdir -p "$out"
nvcc_bin=${NVCC:-$(command -v nvcc || true)}
if [ -z "$nvcc_bin" ] && [ -x /usr/local/cuda/bin/nvcc ]; then nvcc_bin=/usr/local/cuda/bin/nvcc; fi
if [ -z "$nvcc_bin" ]; then
    echo "nvcc not found: install the CUDA toolkit (Pop!_OS / Ubuntu: sudo apt install nvidia-cuda-toolkit) or set NVCC=/path/to/nvcc" >&2
    exit 1
fi
arch=${CUDA_ARCH:-75}
object="$out/CudaAccel_cu.o"
if [ ! -f "$object" ] || [ src/CudaAccel.cu -nt "$object" ] || [ include/CudaAccel.h -nt "$object" ] || [ "$0" -nt "$object" ]; then
    echo "nvcc: src/CudaAccel.cu -> $object (sm_$arch)"
    # --fmad=false: the distance test must round exactly like the CPU code
    "$nvcc_bin" -std=c++17 "$@" $NVCC_FLAGS --fmad=false -DONLYKINECT_CUDA -Iinclude -gencode arch=compute_$arch,code=sm_$arch -Xcompiler -fPIC -c src/CudaAccel.cu -o "$object"
fi
