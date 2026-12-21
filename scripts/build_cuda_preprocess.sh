#!/usr/bin/env bash
# Compile for the local Jetson only. Keep the CUDA runtime supplied by JetPack.
set -euo pipefail
cd "$(dirname "$0")/.."
nvcc="${NVCC:-/usr/local/cuda/bin/nvcc}"
[[ -x "$nvcc" ]] || { echo 'Set NVCC to JetPack nvcc.' >&2; exit 1; }
mkdir -p build
dest=$(mktemp -d build/preprocess-compile.XXXXXX)
trap 'rm -rf "$dest"' EXIT
"$nvcc" -std=c++17 -arch=native -O3 --shared --cudart shared -Xcompiler=-fPIC \
    native/cuda_preprocess.cu -o "$dest/cuda_preprocess.so"
sha256sum native/cuda_preprocess.cu scripts/build_cuda_preprocess.sh > "$dest/cuda_preprocess.sources"
mv "$dest/cuda_preprocess.so" build/cuda_preprocess.so
mv "$dest/cuda_preprocess.sources" build/cuda_preprocess.sources
