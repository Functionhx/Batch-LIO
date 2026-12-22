# Batch-LIO 1.0.0

[中文首页](README.md) · [English overview](README.en.md) · [15-second flyover](docs/assets/batch-lio.mp4)

## What to try

- Launch Livox Avia in RViz2. Switch to the [outdoor preset](docker/README.md#outdoor-demo-view) to follow the return leg across the passage.
- Keep the standard CPU map or try `map_backend:=representative_cpu`. The optional map keeps real measurements close to each voxel center. It limits retained points and supports pruning around the robot.
- Compare the result against the point-wise control on a [ground-truth recording](docs/CPU_BENCHMARK.md).

## Changes for existing users

The default window stays at 1 ms with motion compensation enabled. OpenMP stays off. When enabled it now requests two workers and avoids small batches. The representative map has a separate minimum of 64 points for parallel queries. Use `batch_omp_threads` and `batch_omp_min_points` to tune the team and threshold.

The default RViz path keeps at most 4,096 poses and periodically removes the oldest half. Set `publish.path_max_poses:=0` to keep the full history. Sensor subscriptions use best effort by default, with deeper histories for IMU and LiDAR. The benchmark configurations request reliable playback.

Configuration errors are reported before mapping. Dynamic workspaces replace fixed arrays, including the old 100,000-point limit. A time rollback resets the map and sensor state. Runtime logs are opt-in. `log_directory` selects a writable output directory. The headless harness now stops only its own processes and refuses to overwrite previous runs.

## Scope

This release targets CPU execution on ROS 2 Humble and Jazzy. The [CUDA experiment](https://github.com/Functionhx/Batch-LIO/issues/6) and [Jetson validation](https://github.com/Functionhx/Batch-LIO/issues/8) remain separate. The representative map preserves point-to-plane matching. It does not implement sparse GICP or claim full FR-LIO or FAR-LIO compatibility.
