# CPU comparison with ground truth

[中文首页](../README.md) · [English overview](../README.en.md) · [Protocol and results](#results)

The comparison uses one ROS 2 Jazzy executable in Docker. Each profile receives the same recording, calibration, initial sensor samples and publication settings. The point-wise control sets `batch_dt=0` in Batch-LIO. The default 1 ms profile and the control use the original iVox map. The representative profile changes the neighbors used in plane fitting.

![Matched poses on HILTI 2021 and average time per frame](assets/hilti.svg)

## Results

These are individual full replays. Compare profiles within a recording. Playback rates and sensor types differ across recordings. The host used an AMD Ryzen 9 9950X. All three sequence comparisons used the same mapper binary from the CPU integration build (`89e1af0`), before adding separate callback latency instrumentation. Each dataset has one run per listed profile, so small differences need repeated trials.

| Sequence | Mode | Frames / matched | Mean ms | P50 | P95 | P99 | CPU % | RSS MiB | ATE | RPE |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| HILTI 2021 (4×) | point | 889 / 889 | 7.98 | 7.36 | 13.88 | 15.28 | 32.3 | 68.9 | 0.228 | 0.099 |
| HILTI 2021 (4×) | batch | 889 / 889 | 6.39 | 5.89 | 11.71 | 13.10 | 26.3 | 69.1 | 0.207 | 0.093 |
| HILTI 2021 (4×) | representative | 889 / 889 | 1.86 | 1.89 | 2.83 | 3.37 | 9.3 | 70.0 | 0.217 | 0.084 |
| HILTI 2021 (4×) | serial | 889 / 889 | 6.91 | 6.39 | 12.41 | 13.78 | 28.1 | 69.8 | 0.212 | 0.090 |
| HILTI 2021 (4×) | information | 889 / 889 | 6.41 | 5.91 | 11.80 | 13.01 | 26.4 | 69.2 | 0.207 | 0.093 |
| HILTI 2021 (4×) | omp | 889 / 889 | 4.54 | 4.49 | 7.21 | 7.92 | 48.0 | 69.2 | 0.207 | 0.093 |
| HILTI 2022 (3×) | point | 737 / 687 | 4.69 | 5.31 | 8.55 | 9.51 | 18.3 | 87.3 | 0.109 | 0.091 |
| HILTI 2022 (3×) | batch | 737 / 687 | 4.13 | 4.43 | 8.33 | 8.67 | 16.8 | 87.4 | 0.173 | 0.103 |
| HILTI 2022 (3×) | representative | 737 / 687 | 1.21 | 1.22 | 2.01 | 2.27 | 8.4 | 84.6 | 0.103 | 0.078 |
| TIERS (1×) | point | 443 / 443 | 35.88 | 33.33 | 52.76 | 54.19 | 38.8 | 96.6 | 0.182 | 0.089 |
| TIERS (1×) | batch | 443 / 443 | 32.48 | 30.37 | 47.90 | 49.52 | 34.0 | 98.8 | 0.187 | 0.094 |
| TIERS (1×) | representative | 443 / 443 | 7.31 | 7.26 | 8.05 | 8.82 | 11.5 | 100.4 | 0.185 | 0.093 |

Source data · [HILTI 2021](benchmarks/hilti2021.json) · [HILTI 2022](benchmarks/hilti2022.json) · [TIERS](benchmarks/tiers_ouster.json)

**Trade-offs.** The representative map reduced mean frame time on all three sequences. Its TIERS ATE increased from 0.182 m to 0.185 m. The standard 1 ms map increased HILTI 2022 ATE from 0.109 m to 0.173 m. The 0.2 ms window was slower than 1 ms on HILTI 2021. The fixed-size update showed no clear gain there. OpenMP lowered frame latency but used more CPU. Keep the point-wise control for comparisons on your own sensor.

### LiDAR callback to odometry publication

A separate instrumented replay (`7f73c0f`) on HILTI 2021 used the same configuration at 4×. The timer starts at LiDAR callback entry and ends after the mapper publishes the frame pose. It includes preprocessing, IMU synchronization and estimator work. Driver delays before the callback and downstream transport are outside this interval.

| Mode | P50 ms | P95 ms | P99 ms | CPU % | RSS MiB | ATE m | RPE m |
|---|---:|---:|---:|---:|---:|---:|---:|
| point | 9.61 | 15.66 | 19.81 | 32.1 | 69.7 | 0.228 | 0.099 |
| batch | 8.07 | 13.35 | 19.37 | 26.1 | 69.2 | 0.207 | 0.093 |
| representative | 3.81 | 7.51 | 10.44 | 9.3 | 70.3 | 0.217 | 0.084 |
| uncached | 8.20 | 13.76 | 18.85 | 26.6 | 69.2 | 0.207 | 0.093 |
| information | 8.08 | 13.48 | 18.83 | 26.0 | 69.1 | 0.207 | 0.093 |

[Latency data](benchmarks/latency.json) · The uncached profile disables candidate workspace reuse. All five profiles matched the same 889 timestamps and initialization sequence. Use the command below with `--profiles point batch representative uncached information` to collect this breakdown.


- **Frame time** in milliseconds measures the mapper’s internal processing including downsampling, matching, filtering and map insertion. Sensor transport, message queues and most logging are outside that timer. Scan and path publication were off.
- **CPU** is the mapper’s user and system CPU time divided by elapsed time, sampled after resume through a one-second drain. One busy logical core is 100%. RSS is the Linux process high-water mark in MiB.
- **Accuracy** uses position RMSE after a rigid SE(3) alignment with no rescaling. RPE uses one-second relative motion. Both are in metres. The nearest reference timestamp must be within 55 ms. Pose logs use scan-start timestamps. Only the matched trajectory segment enters the score.
- **Controls** include point-wise, 1 ms batch, shorter 0.2 ms windows, two OpenMP workers, fixed-size information accumulation on large batches and the representative map. The default remains 1 ms with OpenMP off. Accuracy is measured independently for each run.

## Reproduce a comparison

Build the [Jazzy image](../docker/README.md) from this checkout. Supply a converted bag directory and a ground-truth file with columns `timestamp tx ty tz qx qy qz qw` in the IMU frame. Raw data is external. Use the same cut and time origin listed in [the runner](../scripts/cpu_benchmark.py).

| Dataset argument | Sequence | Bag topics | Truth file |
|---|---|---|---|
| `hilti2021` | HILTI 2021 UZH tracking area run 2 | /livox/lidar, /alphasense/imu | uzh_tracking_area_run2_imu.txt |
| `hilti2022` | HILTI 2022 exp14 basement 2 | /hesai/pandar, /alphasense/imu | exp14_basement_2_imu.txt |
| `tiers_ouster` | TIERS OutdoorRoad cut 1 | /ouster/points, /ouster/imu | OutdoorRoad_cut1_gnss_pose.txt |

The TIERS setup uses a GNSS-derived reference and an approximate identity LiDAR-to-IMU transform. Treat its absolute accuracy separately from the indoor benchmarks.

```bash
BAG="$HOME/batch_lio_ws/bags/bench/hilti2021_uzh_run2"
TRUTH="$HOME/datasets/hilti-2021/ground_truth/uzh_tracking_area_run2_imu.txt"
OUT="$(mktemp -d)"
docker run --rm --network none -u "$(id -u):$(id -g)" -e HOME=/tmp -e OPENBLAS_NUM_THREADS=1 \
  -v "$BAG:/bag:ro" -v "$TRUTH:/truth.txt:ro" -v "$OUT:/out" \
  batch-lio:jazzy python3 src/batch_lio/scripts/cpu_benchmark.py \
  hilti2021 /bag /truth.txt /out/run --rate 4 \
  --profiles point batch representative serial information omp
cat "$OUT/run/summary.json"
```

The runner starts the bag paused, waits for both sensor endpoints, resumes and checks exit status, frame counts and trajectory coverage. Each run gets a fresh directory. Other dataset comparisons use the default three profiles. The renderer draws a plan view in metres after alignment. The white marker travels along the line at a constant visual rate.

```bash
docker run --rm --network none -u "$(id -u):$(id -g)" -e HOME=/tmp \
  -v "$TRUTH:/truth.txt:ro" -v "$OUT:/out" \
  batch-lio:jazzy python3 src/batch_lio/scripts/render_comparison.py \
  /out/run /truth.txt /out/comparison.svg
```

## CPU options

| Option | Default | Effect |
|---|---|---|
| `batch_omp` | false | Parallelize neighbor queries and plane fitting. Tune with `batch_omp_threads` (2) and `batch_omp_min_points` (8). |
| `batch_information_update` | false | Accumulate a 12×12 normal matrix and 12-vector once valid rows reach the state dimension. Smaller updates keep the measurement-space solver. |
| `mapping.ivox_reuse_candidates` | true | Reuse the original map’s per-thread nearest-neighbor workspace. Disable for an allocation control. |
| `event_driven` | true | Wake on sensor work. The polling control sleeps 2 ms when waiting for input. |
| `profiling_enable` | false | Report bounded stage timings including frame P50, P95 and P99. |
| `mapping.ivox_capacity` | 1000000 | Limit occupied voxels in the original map. |
| `map_backend` | original_cpu | Select `representative_cpu` to bound the number of points per voxel. |
| `representative_map_capacity` | 262144 | Maximum occupied representative voxels. Once full, new voxels are rejected until space is freed. |
| `representative_max_points_per_voxel` | 4 | Keep real points nearest each voxel center. |
| `representative_prune_radius` | 0 | Radius in metres around the robot. Benchmark uses 150 m and checks every 50 insertions or at capacity pressure. |
| `representative_preexpand_neighborhoods` | false | Cache neighboring voxels. Use `representative_verify_preexpanded` to compare results with direct lookup. |
| `representative_adaptive_density` | false | Retain fewer representatives in distant voxels. |
| `adaptive_residual_threshold_enabled` | false | Enable an adaptive residual gate. |
| `robust_cauchy_scale` | 0 | A positive value enables Cauchy weighting. |

The CPU experiments correspond to [#5](https://github.com/Functionhx/Batch-LIO/issues/5) and [#7](https://github.com/Functionhx/Batch-LIO/issues/7). The cache, adaptive density, adaptive gate and Cauchy weighting have separate unit coverage. The table measures the representative profile with all four off.
