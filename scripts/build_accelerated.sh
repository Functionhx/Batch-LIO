#!/usr/bin/env bash
# Run in a ROS 2 container with the Livox driver and CUDA Toolkit installed.
set -eo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
: "${CUDA_ARCH:?Set CUDA_ARCH to the target compute capability, e.g. 89}"
[[ $CUDA_ARCH =~ ^[0-9]+$ ]] || { echo "Expected CUDA_ARCH=89 or similar" >&2; exit 2; }
workspace=${ACCEL_WS:-/tmp/batch-lio-accelerated}
command -v nvcc
ros2 pkg prefix livox_ros_driver2
cmake -S "$root" -B "$workspace/build" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$workspace/install" -DBUILD_TESTING=ON \
  -DBATCH_LIO_ENABLE_CUDA=ON -DCMAKE_CUDA_ARCHITECTURES="$CUDA_ARCH"
cmake --build "$workspace/build" --parallel "${JOBS:-2}"
cmake --install "$workspace/build"
# Run the CUDA probe directly. With no GPU it exits 77, which must not be
# counted as a passing device test even when CTest would mark it skipped.
"$workspace/build/test_cuda_map" | tee "$workspace/crossover.log"
ctest --test-dir "$workspace/build" --output-on-failure -E 'smoke|cuda_map'
if [[ ${SANITIZE:-0} == 1 ]]; then
  for checker in memcheck initcheck racecheck; do
    compute-sanitizer --tool "$checker" --error-exitcode=99 "$workspace/build/test_cuda_map" \
      2>&1 | tee "$workspace/sanitizer-$checker.log"
  done
fi
echo "Use export AMENT_PREFIX_PATH=$workspace/install:\$AMENT_PREFIX_PATH before replay."
