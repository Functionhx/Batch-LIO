#!/usr/bin/env bash
# Run in a sourced ROS 2 workspace. The fifth (old source-directory) argument
# remains accepted so existing ablation commands can write to their own output.
set -eo pipefail
if (( $# < 3 )); then
  echo "usage: $0 CONFIG BAG OUTPUT [RATE] [LEGACY_SOURCE_DIR] ['-p name:=value ...']" >&2
  exit 2
fi
cfg=$1
bag=$2
out=$3
rate=${4:-1.0}
read -r -a overrides <<< "${6:-}"
[[ -f "$cfg" && -f "$bag/metadata.yaml" ]] || {
  echo "Missing config or rosbag2 metadata" >&2
  exit 2
}
if [[ -z ${AMENT_PREFIX_PATH:-} && -f "$HOME/batch_lio_ws/install/setup.bash" ]]; then
  source "$HOME/batch_lio_ws/install/setup.bash"
fi
set -u
prefix=$(ros2 pkg prefix batch_lio)
mkdir -p "$out"
out=$(realpath "$out")
if [[ -e "$out/node.log" || -e "$out/pos_log.txt" || -e "$out/odom" ]]; then
  echo "Choose a new output directory to preserve the existing run in $out" >&2
  exit 2
fi
mapper=''
recorder=''
player=''
cleanup() {
  for pid in "$player" "$recorder" "$mapper"; do
    if [[ -n "$pid" ]]; then
      kill -TERM "$pid" 2>/dev/null || true
      wait "$pid" 2>/dev/null || true
    fi
  done
}
trap cleanup EXIT
trap 'exit 130' INT TERM
"$prefix/lib/batch_lio/batchlio_mapping" --ros-args --params-file "$cfg" \
  "${overrides[@]}" -p "log_directory:=$out" >"$out/node.log" 2>&1 &
mapper=$!
sleep 1
kill -0 "$mapper"
if [[ ${RECORD_ODOM:-1} != 0 ]]; then
  ros2 bag record -o "$out/odom" /aft_mapped_to_init >"$out/record.log" 2>&1 &
  recorder=$!
  sleep 1
  kill -0 "$recorder"
fi
ros2 bag play --disable-keyboard-controls -r "$rate" "$bag" >"$out/play.log" 2>&1 &
player=$!
while kill -0 "$player" 2>/dev/null; do
  kill -0 "$mapper"
  if [[ -n "$recorder" ]]; then kill -0 "$recorder"; fi
  sleep 0.25
done
wait "$player"
player=''
sleep 1
kill -TERM "$mapper"
wait "$mapper"
mapper=''
if [[ -n "$recorder" ]]; then
  kill -TERM "$recorder"
  wait "$recorder"
  recorder=''
fi
echo "[run_lio] Finished $out"
