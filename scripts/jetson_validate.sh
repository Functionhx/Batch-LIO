#!/usr/bin/env bash
# Run in the JetPack container. The GPU must be visible at runtime.
set -eo pipefail
model=/proc/device-tree/model
if [[ ! -r "$model" ]]; then model=/run/jetson/model; fi
if [[ "$(uname -m)" != aarch64 ]] || [[ ! -r "$model" ]]; then
  echo "Jetson device tree required. Mount the device model at /run/jetson/model." >&2
  exit 2
fi
if (( $# < 5 )); then
  echo "usage: $0 DATASET BAG TRUTH ENGINE OUT [jetson_soak.py options]" >&2
  exit 2
fi
out=$(realpath -m "$5")
mkdir "$out"
cd "${BATCH_LIO_WS:-/ws}"
PYTHONPATH=src/batch_lio/scripts python3 -c 'from jetson_soak import identify_board; print(identify_board())'
nvcc --version > "$out/cuda.txt"
cat "$model" > "$out/model.txt"
if command -v nvpmodel >/dev/null; then nvpmodel -q > "$out/power-mode.txt" || echo "Power mode unavailable" >&2; fi
ctest --test-dir build/batch_lio --output-on-failure -E 'smoke|cuda_map' | tee "$out/tests.txt"
build/batch_lio/test_cuda_map | tee "$out/crossover.log"
if [[ ${SANITIZE:-0} == 1 ]]; then
  for checker in memcheck initcheck racecheck; do
    compute-sanitizer --tool "$checker" --error-exitcode=99 build/batch_lio/test_cuda_map \
      2>&1 | tee "$out/sanitizer-$checker.log"
  done
fi
python3 src/batch_lio/scripts/jetson_soak.py "$1" "$2" "$3" "$4" "$out/replays" "${@:6}"
