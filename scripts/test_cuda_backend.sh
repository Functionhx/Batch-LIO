#!/usr/bin/env bash
# Isolated numerical checks and KNN crossover probe. Run inside a CUDA devel container.
set -euo pipefail
cd "$(dirname "$0")/.."
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
nvcc -std=c++14 -O3 -arch="${CUDA_ARCH:-sm_89}" -Iinclude \
  src/cuda/cuda_representative_ivox.cu test/test_cuda_representative_ivox.cpp -o "$work/check"
"$work/check"
if [[ ${SANITIZE:-0} == 1 ]]; then
    compute-sanitizer --tool memcheck --error-exitcode=99 "$work/check"
fi
