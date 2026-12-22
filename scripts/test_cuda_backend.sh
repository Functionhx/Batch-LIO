#!/usr/bin/env bash
# Isolated numerical checks and KNN crossover probe. Run inside a CUDA devel container.
set -euo pipefail
cd "$(dirname "$0")/.."
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
arch=${CUDA_ARCH:-89}
nvcc -std=c++14 -O3 -arch="sm_${arch#sm_}" -Iinclude \
  src/cuda/cuda_representative_ivox.cu test/test_cuda_representative_ivox.cpp -o "$work/check"
"$work/check"
if [[ ${SANITIZE:-0} == 1 ]]; then
  for checker in memcheck initcheck racecheck; do
    compute-sanitizer --tool "$checker" --error-exitcode=99 "$work/check"
  done
fi
