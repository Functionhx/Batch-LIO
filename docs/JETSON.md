# Batch-LIO on Jetson AGX Orin

[中文首页](../README.md) · [English overview](../README.en.md) · [Issue #8](https://github.com/Functionhx/Batch-LIO/issues/8) · [Desktop comparison](ACCELERATED.md)

The target was a 64 GB P3701-0005 module on an industrial carrier running JetPack 6.0, L4T 36.3, Ubuntu 22.04, ROS 2 Humble, CUDA 12.2 and TensorRT 8.6.2. The board remained in its existing MAXN mode. The measurements below used an isolated **native** workspace. The Dockerfile is an alternative for hosts with a compatible container runtime and has only been checked statically.

## Run with a dedicated GPU for perception

Apply the [CPU overlay](../config/jetson_cpu.yaml) **after** the sensor configuration. It selects the 1 ms serial representative map with a 150 m pruning radius, leaving the GPU available for TensorRT. Keep calibration, timestamps and topics in the sensor file.

```bash
CFG="$(ros2 pkg prefix --share batch_lio)/config"
ros2 run batch_lio batchlio_mapping --ros-args \
  --params-file "$CFG/avia.yaml" --params-file "$CFG/jetson_cpu.yaml"
```

## Choosing a dispatch threshold

**Use the CPU representative map for this recording.** In three independent nearest-neighbor probes the first sampled point count at which the GPU won was 192. No 1 ms window reached 192 points in the HILTI replay. The GPU map still has to mirror insertions even when the CPU handles every query.

| Points per query | CPU µs | GPU µs including transfers |
|---:|---:|---:|
| 128 | 52.79 | 72.07 |
| 192 | 89.66 | 77.31 |
| 256 | 124.39 | 79.98 |
| 512 | 275.15 | 92.71 |

These are medians of three run means. The crossover lies between the sampled sizes 128 and 192. It applies to the query workload, not the whole estimator. [All batch sizes and repetitions](benchmarks/jetson/crossover.csv)

The following three complete **3×** replays of HILTI 2021 UZH run 2 used the same binary, representative map and IMU initialization. All 889 poses matched ground truth in each run.

| Mode | Windows on GPU | Mean frame ms | P50 / P95 / P99 ms | ATE / RPE m |
|---|---:|---:|---:|---:|
| CPU representative | 0 | 5.37 | 7.64 / 13.22 / 17.30 | 0.227 / 0.086 |
| GPU map, 192-point threshold | 0 | 5.77 | 7.49 / 13.19 / 17.41 | 0.227 / 0.086 |
| GPU map, 16-point threshold | 22,367 | 10.81 | 13.30 / 22.96 / 28.29 | 0.220 / 0.083 |

The percentiles measure LiDAR callback entry to odometry publication. Mean frame time covers the processing stage. ATE and 1 s RPE are translation RMSE. [Machine-readable dispatch results](benchmarks/jetson/dispatch.json) · [Alignment method](CPU_BENCHMARK.md)

## Concurrent inference

### Dedicated GPU for TensorRT

![CPU representative map and TensorRT on the same Jetson](assets/jetson.svg)

The deployment check used the representative CPU map with the same binary, sensor settings and 1 ms window. We ran the full bag once alone and once alongside the same TensorRT load at 1×. Both matched 889 reference poses. Only the mixed stress test below offloads LIO work to CUDA. The CPU-only mapper took 5.58 ms per frame alone and 5.87 ms alongside inference. P95 callback latency stayed below 29 ms in both replays. No thermal alert or overcurrent increment was sampled. Power refers to individual rails. GPU activity and rail power are averages over 94 one-second samples in each phase, including mapper startup and teardown.

| Workload | P50 / P95 / P99 ms | Peak RSS MiB | ATE / RPE m | GPU busy | GPU + SoC | CPU + CV | Peak TJ |
|---|---:|---:|---:|---:|---:|---:|---:|
| CPU LIO | 13.53 / 27.98 / 40.12 | 58.7 | 0.227 / 0.086 | 0.0% | 4.98 W | 2.04 W | 46.8 °C |
| CPU LIO + TensorRT | 13.59 / 28.37 / 40.78 | 62.8 | 0.227 / 0.086 | 97.0% | 31.21 W | 2.48 W | 49.2 °C |

[CPU deployment measurements](benchmarks/jetson/cpu/summary.json) · [Telemetry samples](benchmarks/jetson/cpu/samples.csv)

### Shared-GPU stress test

![Jetson AGX Orin replay and TensorRT contention](assets/jetson-shared.svg)

Before the CPU deployment check, we replayed HILTI 2021 UZH run 2 twice at 1× under each condition. Each replay started a fresh mapper, with a 1 ms window and a **16-point CUDA threshold** to force real GPU sharing. Both concurrency tests used continuous YOLO26s TensorRT inference after 10 seconds of warmup. The FP16 engine took synthetic 1×3×448×1344 inputs. TensorRT warned about engine portability across device models. The results describe contention with this specific engine, without evaluating perception accuracy.

| Run | Frames / matched | GPU windows | P50 / P95 / P99 ms | Mean frame ms | CPU % | Peak RSS MiB | ATE / RPE m |
|---|---:|---:|---:|---:|---:|---:|---:|
| LIO alone 1 | 889 / 889 | 22,367 | 18.29 / 36.54 / 47.37 | 11.46 | 10.2 | 78.7 | 0.220 / 0.083 |
| LIO alone 2 | 889 / 889 | 22,367 | 18.07 / 35.88 / 47.19 | 11.42 | 10.2 | 78.7 | 0.220 / 0.083 |
| LIO + TensorRT 1 | 889 / 889 | 22,367 | 725.75 / 3285.02 / 3773.04 | 71.59 | 12.0 | 93.2 | 2.859 / 0.870 |
| LIO + TensorRT 2 | 889 / 889 | 22,367 | 602.60 / 3229.99 / 3775.89 | 70.58 | 11.8 | 91.7 | 0.318 / 0.216 |

The median of the two per-run P95 callback latencies was **36.21 ms alone and 3257.50 ms with TensorRT**. Across all four runs the mapper matched all 889 reference poses, received the same timestamps and IMU initialization, and reported no GPU fallback. The process RSS excludes the separate TensorRT process. One occupied CPU core is 100%.

| Workload | Seconds | Samples | GPU busy | GPU + SoC | CPU + CV | System 5 V | Memory rail | Peak TJ |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| LIO alone | 190.9 | 189 | 5.6% | 5.07 W | 2.02 W | 5.64 W | 0.71 W | 43.1 °C |
| LIO + TensorRT | 191.0 | 189 | 97.6% | 27.81 W | 2.42 W | 8.78 W | 2.73 W | 48.9 °C |

Power values are means of the instantaneous rail readings sampled at 1 Hz across each pair, including mapper startup and teardown. Each column is a separate rail. No whole-board power is inferred. TJ is the junction temperature reported by tegrastats. The two conditions ran in sequence, so the second started on a warmer board.

The GPU clock read 1,300.5 MHz throughout both phases. All sampled CPU, GPU and SoC cooling and throttle-alert states remained zero. None of the three exposed overcurrent counters increased. We observed no throttling in these samples. A 1 Hz sample interval cannot rule out shorter transients.

**Avoid the 16-point setting under heavy inference load.** Frame processing P95 exceeded the 100 ms scan period in both concurrent runs. Queuing pushed callback P95 above 3 seconds and the first run’s ATE rose to 2.86 m. Matching all 889 frame timestamps did not guarantee a usable trajectory.

[Full measurements](benchmarks/jetson/summary.json) · [Power and temperature samples](benchmarks/jetson/samples.csv) · [Recreate this figure](../scripts/render_jetson.py)

## Reproduce in a native workspace

Start from the repository root on a JetPack development system with ROS 2 Humble, colcon, PCL, glog, Eigen, the ROS PCL conversions, MCAP plugin, Python NumPy and SciPy, and CUDA development tools installed. Pick an unused ROS domain. Build in a fresh workspace and set the domain before starting any ROS processes.

```bash
WS="$(mktemp -d /tmp/batch-lio-jetson.XXXXXXXX)"
mkdir -p "$WS/src/batch_lio" "$WS/home" "$WS/tmp"
git archive HEAD | tar xf - -C "$WS/src/batch_lio"
git clone https://github.com/SMBU-PolarBear-Robotics-Team/livox_ros_driver2.git "$WS/src/livox_ros_driver2"
git -C "$WS/src/livox_ros_driver2" checkout --detach 524e14a1ec714e427bde729a8f869bb7acd8507d
cd "$WS"
export HOME="$WS/home" TMPDIR="$WS/tmp" BATCH_LIO_WS="$WS"
export ROS_DOMAIN_ID=173 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 PYTHONNOUSERSITE=1
export PATH="/usr/local/cuda-12.2/bin:$PATH"
export LD_LIBRARY_PATH="/usr/local/cuda-12.2/lib64:${LD_LIBRARY_PATH:-}"
source /opt/ros/humble/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=4 MAKEFLAGS=-j4 colcon build --executor sequential --base-paths src \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  -DCMAKE_CUDA_ARCHITECTURES=87 -DBATCH_LIO_ENABLE_CUDA=ON
source install/setup.bash
```

Set `BAG`, `TRUTH` and `ENGINE` to absolute paths for the converted HILTI 2021 bag, IMU reference trajectory and a compatible TensorRT plan. The plan and bag are external inputs. Keep the output paths fresh for each trial.

```bash
for n in 1 2 3; do build/batch_lio/test_cuda_map > "probe-$n.log"; done
python3 src/batch_lio/scripts/cpu_benchmark.py hilti2021 "$BAG" "$TRUTH" "$WS/sweep" \
  --rate 3 --profiles representative cuda cuda_mixed --cuda-min-points 192
SANITIZE=1 bash src/batch_lio/scripts/jetson_validate.sh hilti2021 \
  "$BAG" "$TRUTH" "$ENGINE" "$WS/trial" --profile cuda_mixed --rounds 2 \
  --warmup 10 --trtexec /usr/src/tensorrt/bin/trtexec
python3 src/batch_lio/scripts/jetson_soak.py hilti2021 "$BAG" "$TRUTH" "$ENGINE" \
  "$WS/cpu-pair" --profile representative --rounds 1 --warmup 10 \
  --trtexec /usr/src/tensorrt/bin/trtexec
python3 src/batch_lio/scripts/render_jetson.py "$WS/cpu-pair" "$WS/jetson.svg"
```

All 12 non-replay CPU and telemetry CTest targets passed on the board. An independent CUDA probe matched 4,096 CPU queries and two 512-row reductions with fixed and estimated extrinsics. Compute Sanitizer reported zero errors for memcheck, initcheck and racecheck. [Checks](benchmarks/jetson/checks.txt)

## Alternative Docker build

Start with a native ARM64 image for the installed JetPack/L4T release. It needs ROS 2 with configured apt repositories, `ROS_DISTRO`, the CUDA development toolkit and TensorRT with `trtexec`. Set `JETSON_ROS_IMAGE` to that image and `CUDA_ARCH` to the board's compute capability as digits. The build pins the same Livox driver revision as the x86 project.

```bash
docker build -f docker/jetson.Dockerfile -t batch-lio:jetson \
  --build-arg JETSON_ROS_IMAGE="${JETSON_ROS_IMAGE:?set a board-matched ROS development image}" \
  --build-arg CUDA_ARCH="${CUDA_ARCH:?set the target CUDA architecture}" .
```

On an industrial carrier whose model string omits Jetson, mount both device tree files. The runner checks the P3701 module identifier and Tegra234 SoC together.

## Measure the board

Use a compatible perception engine built for the device. For the example, set `BAG` to the converted HILTI 2021 UZH run 2 directory, `TRUTH` to its timestamped IMU trajectory, and `ENGINE` to the TensorRT plan. Keep the device power mode and cooling setup fixed. The commands do not change either setting.

Run the [CUDA map probe](../test/test_cuda_representative_ivox.cpp) to check numerical agreement and retest the query crossover on your board.

```bash
docker run --rm --runtime nvidia --network none batch-lio:jetson \
  /ws/build/batch_lio/test_cuda_map
```

Run the same bag several times alone and with continuous TensorRT inference. The default mixed profile uses a low threshold of 16 points to exercise GPU dispatch. For a measured threshold, add `--profile cuda --cuda-min-points N` after the output path. The runner fails if the selected GPU mode processes no GPU batches. Use a separate output directory for each trial.

```bash
OUT="$(mktemp -d)"
docker run --rm --runtime nvidia --network none \
  -v /proc/device-tree/model:/run/jetson/model:ro \
  -v /proc/device-tree/compatible:/run/jetson/compatible:ro \
  -v "$(command -v tegrastats)":/usr/bin/tegrastats:ro \
  -v /etc/nv_tegra_release:/etc/nv_tegra_release:ro \
  -v "$BAG:/bag:ro" -v "$TRUTH:/truth.txt:ro" -v "$ENGINE:/engine.plan:ro" \
  -v "$OUT:/out" -e OPENBLAS_NUM_THREADS=1 batch-lio:jetson \
  bash src/batch_lio/scripts/jetson_validate.sh hilti2021 /bag /truth.txt /engine.plan \
  /out/trial --trtexec /usr/src/tensorrt/bin/trtexec --rounds 2
```

- Check that [tegrastats](https://docs.nvidia.com/jetson/archives/r36.4.4/DeveloperGuide/AT/JetsonLinuxDevelopmentTools/TegrastatsUtility.html) can read the board sensors in the container. The monitor records power by rail, temperature, RAM and clock samples. Review cooling-device state and overcurrent counters separately. Missing counters mean unknown throttling status. Clock changes alone are inconclusive.
- The [TensorRT load generator](https://docs.nvidia.com/deeplearning/tensorrt/latest/performance/benchmarking.html) uses synthetic engine inputs. Add `--trt-arg=--shapes=...` for dynamic shapes. The runner checks for the inference start message and verifies that the process stays alive through each replay. This measures resource contention, without assessing perception accuracy.
- `trial/replays/summary.json` records paired results. Each replay starts a new mapper. Inspect per-run P50/P95/P99, CPU, RSS, matched timestamps and the full raw logs. Compare the first and last replays for thermal effects. If cooling or power data is unavailable, document the gap before claiming target validation.
