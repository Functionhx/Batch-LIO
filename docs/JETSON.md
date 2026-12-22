# Jetson validation · hardware pending

[Issue #8](https://github.com/Functionhx/Batch-LIO/issues/8) · [Backend comparison](ACCELERATED.md)

The target must be a Jetson with a matching JetPack development environment. Only the parser, the non-Jetson rejection path and Dockerfile checks have run on x86. No board measurements are available yet.

## Build on the device

Start with a native ARM64 image for the installed JetPack/L4T release. It needs ROS 2 with configured apt repositories, `ROS_DISTRO`, the CUDA development toolkit and TensorRT with `trtexec`. Set `JETSON_ROS_IMAGE` to that image and `CUDA_ARCH` to the board's compute capability as digits. The build pins the same Livox driver revision as the x86 project.

```bash
docker build -f docker/jetson.Dockerfile -t batch-lio:jetson \
  --build-arg JETSON_ROS_IMAGE="${JETSON_ROS_IMAGE:?set a board-matched ROS development image}" \
  --build-arg CUDA_ARCH="${CUDA_ARCH:?set the target CUDA architecture}" .
```

On an industrial carrier whose model string omits Jetson, mount both device tree files. The runner checks the P3701 module identifier and Tegra234 SoC together.

## Measure the board

Use a compatible perception engine built for the device. For the example, set `BAG` to the converted HILTI 2021 UZH run 2 directory, `TRUTH` to its timestamped IMU trajectory, and `ENGINE` to the TensorRT plan. Keep the device power mode and cooling setup fixed. The commands do not change either setting.

Run the CUDA checks first and inspect the query crossover. On Jetson the CPU and GPU share memory, so retest the dispatch threshold. Use the independent [CUDA map probe](../test/test_cuda_representative_ivox.cpp) for a starting value. Then compare complete replays at multiple thresholds, including a low threshold that exercises the GPU.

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
  /out/trial --trtexec /usr/src/tensorrt/bin/trtexec --rounds 5
```

- Check that [tegrastats](https://docs.nvidia.com/jetson/archives/r36.4.4/DeveloperGuide/AT/JetsonLinuxDevelopmentTools/TegrastatsUtility.html) can read the board sensors in the container. The monitor records power by rail, temperature, RAM and clock samples. Review cooling-device state and overcurrent counters separately. Missing counters mean unknown throttling status. Clock changes alone are inconclusive.
- The [TensorRT load generator](https://docs.nvidia.com/deeplearning/tensorrt/latest/performance/benchmarking.html) uses synthetic engine inputs. Add `--trt-arg=--shapes=...` for dynamic shapes. The runner checks for the inference start message and verifies that the process stays alive through each replay. This measures resource contention, without assessing perception accuracy.
- `trial/replays/summary.json` records paired results. Each replay starts a new mapper. Inspect per-run P50/P95/P99, CPU, RSS, matched timestamps and the full raw logs. Compare the first and last replays for thermal effects. If cooling or power data is unavailable, document the gap before claiming target validation.
