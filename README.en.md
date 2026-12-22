<p align="center">
  <a href="docs/assets/batch-lio.mp4"><img width="100%" src="docs/assets/outdoor-run.webp" alt="Batch-LIO tracks a run down a passage between buildings, turns at the far end and returns along the orange path."></a>
</p>

<p align="center">
  <a href="README.md">中文</a> · <b>English</b> · <a href="docs/assets/batch-lio.mp4">▶ Demo</a> · <a href="#quick-start">Quick start</a> · <a href="#performance">Results</a>
</p>

# One update per millisecond

Follow a Livox Avia down a passage between buildings, around a tight turn and back to the start. The blue cloud shows the registered laser returns. The orange line traces the trajectory estimated by **Batch-LIO**.

Batch-LIO runs LiDAR-inertial odometry on the CPU by default. It groups laser returns into 1 ms windows and runs a single filter update for each group. On an indoor HILTI 2021 run, the optional representative map cut mean frame time from **7.98 ms in point-wise mode to 1.86 ms**.

> **ROS 2 Humble / Jazzy** · [Jetson AGX Orin results](docs/JETSON.md) · **Livox Avia / Horizon · Ouster-64 · Velodyne-16** · [MIT](LICENSE)

## Performance

<img src="docs/assets/hilti.svg" width="100%" alt="All 889 poses matched ground truth on HILTI 2021 UZH Run 2. Point-wise, default batch and representative modes took 7.98, 6.39 and 1.86 ms per frame.">

**One route, three modes.** All three processed 889 frames on this 77 m indoor traverse. The right panel overlays the representative map trajectory in teal on ground truth in orange. A white dot indicates the direction of travel.

The default keeps the original map. The optional representative map retains a few measured points per voxel to speed up neighbor searches. The **4.3×** speedup compares mean frame time in representative and point-wise modes in one ROS 2 Jazzy Docker run at 4× playback.

[Ground-truth results and reproduction](docs/CPU_BENCHMARK.md) · [Release notes](CHANGELOG.md)

<details>
<summary><b>Earlier Avia benchmarks and ablations</b></summary>

<img src="docs/assets/speed-en.svg" width="100%" alt="Mean frame time fell from 2.56 to 0.54 ms on outdoor_run, 12.42 to 3.51 ms on quick-shack, and 16.21 to 4.56 ms on HKU_MB.">

Each pair of bars uses that sequence’s point-wise time as 100%. Shorter is faster. The first two runs used the same ROS 2 Humble binary in point-wise and 1 ms batch modes. The third used ROS 1. All ran on a 32-core x86_64 CPU.

- **Trajectory** · On the 103 m HKU_MB traverse, the batch and point-wise trajectories differed by 3.1 cm on average. These sequences have no external ground truth, so this measures agreement between modes.
- **Window size** · On quick-shack, 1–2 ms windows balanced speed and trajectory agreement. Longer windows can introduce drift under fast motion.
- **Threading** · On ROS 1 quick-shack, OpenMP cut 1 ms batch processing from 6.72 to 3.35 ms per frame. It slowed down point-wise processing.
- **Loop closure** · The reduction in start-to-end distance on ROS 1 outdoor_run did not consistently reproduce on ROS 2.

[ROS 2 results](docs/RESULTS_ROS2.md) · [ROS 1 results and ablations](docs/RESULTS.md) · [Scripts](scripts/)

</details>

### Odometry and perception on Jetson

On **Jetson AGX Orin 64 GB**, we ran odometry on the CPU and left the GPU to TensorRT. During a single real-time replay of HILTI 2021, GPU utilization averaged 97.0% and all 889 poses matched ground truth. P95 latency from LiDAR callback to pose publication was **28.0 ms** alone and **28.4 ms** with inference.

<img src="docs/assets/jetson.svg" width="100%" alt="AGX Orin latency, GPU and SoC rail power, peak junction temperature and measured power traces">

[Jetson CPU overlay](config/jetson_cpu.yaml) · [Board results and shared-GPU stress test](docs/JETSON.md)

## Inside a millisecond

<img src="docs/assets/timing.svg" width="100%" alt="Illustration of point-wise updates above and one joint update per 1 ms window below.">

Both rows show the same example stream of laser returns. Each orange tick marks a point-wise update. Each blue window groups returns for a joint update. Individual timestamps still drive motion compensation.

1. **Group** points by acquisition time and choose the end of the window as the reference.
2. **De-skew** each point to that reference using the IMU-propagated motion estimate.
3. **Update** the filter once with the stacked residuals. OpenMP can parallelize the neighbor searches and plane fits.

<details>
<summary>View the data flow</summary>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/assets/pipeline-dark.svg">
  <img src="docs/assets/pipeline-light.svg" width="100%" alt="Grouping, de-skew, neighborhood search, joint update and map insertion">
</picture>

</details>

## Quick start

**Watch without ROS** · [Download the demo](docs/assets/batch-lio.mp4). The accelerated flyover shows the odometry trace on the accumulated registered cloud from `outdoor_run`, colored by height.

**Have a ROS 2 bag?** Build from the repository root. The image builds Batch-LIO and a pinned Livox driver, then runs the CPU unit tests.

```bash
docker build -f docker/jazzy.Dockerfile -t batch-lio:jazzy .
```

Mount the Avia bag directory containing `metadata.yaml` to check registered points, path and odometry.

```bash
BAG="$HOME/batch_lio_ws/bags/quick-shack"
docker run --rm --network none -v "$BAG:/bag:ro" -e BATCH_LIO_BAG=/bag \
  batch-lio:jazzy bash -c 'colcon test --packages-select batch_lio --return-code-on-test-failure && colcon test-result --verbose'
```

[Docker guide and input requirements](docker/README.md) · [Outdoor RViz2 view](docker/README.md#outdoor-demo-view) · [ROS 1 bag converter](scripts/convert_bag.py)

<details>
<summary><b>Run RViz2 on ROS 2 Humble</b></summary>

Start with Ubuntu 22.04, ROS 2 Humble Desktop, PCL, Eigen, colcon and the ROS pcl_conversions package. From the repository root, run the following.

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/batch_lio_ws/src
ln -s "$PWD" ~/batch_lio_ws/src/batch_lio
cd ~/batch_lio_ws
git clone https://github.com/SMBU-PolarBear-Robotics-Team/livox_ros_driver2.git src/livox_ros_driver2
git -C src/livox_ros_driver2 checkout --detach 524e14a1ec714e427bde729a8f869bb7acd8507d
colcon build --symlink-install --packages-up-to batch_lio
source install/setup.bash
ros2 launch batch_lio mapping_avia.launch.py
```

In another terminal, play the bag.

```bash
source ~/batch_lio_ws/install/setup.bash
ros2 bag play ~/batch_lio_ws/bags/quick-shack --topics /livox/lidar /livox/imu
```

RViz2 displays colored scans from `/cloud_registered`, the yellow trail from `/path` and the current pose from `/aft_mapped_to_init`. If the view is empty, check the fixed frame `camera_init`, then the topics, extrinsics and IMU units in the [Avia config](config/avia.yaml).

</details>

### Switch modes

| Parameter | Default | Purpose |
|---|---:|---|
| `batch_dt` | `0.001` | Window in seconds. Use `0.0` for the point-wise control |
| `map_backend` | `original_cpu` | Try `representative_cpu` for up to four representative points per voxel by default |
| `batch_omp` | `false` | Enable OpenMP point matching |
| `batch_deskew` | `true` | Compensate for motion within each window |
| `publish.path_max_poses` | `4096` | Limit RViz path history. Use `0` to retain all poses |

Try the representative map in a sourced workspace. To enable OpenMP, add `-p batch_omp:=true`.

```bash
ros2 run batch_lio batchlio_mapping --ros-args \
  --params-file "$(ros2 pkg prefix batch_lio)/share/batch_lio/config/avia.yaml" \
  -p map_backend:=representative_cpu \
  -p representative_prune_radius:=150.0 -p representative_prune_interval:=50
```

## Development

[Release status](docs/ROADMAP.md) · [Roadmap #9](https://github.com/Functionhx/Batch-LIO/issues/9) · [CPU optimizations #5](https://github.com/Functionhx/Batch-LIO/issues/5) · [Mapping and matching #7](https://github.com/Functionhx/Batch-LIO/issues/7)

CPU remains the default and the recommended path for small windows. See the [optional CUDA and sparse GICP experiments](docs/ACCELERATED.md) and the [Jetson measurements with concurrent TensorRT inference](docs/JETSON.md). The ROS 1 release is archived at [ros1-noetic](https://github.com/Functionhx/Batch-LIO/tree/ros1-noetic).

## Credits and license

Batch-LIO builds on [Point-LIO](https://github.com/hku-mars/Point-LIO) from HKU MARS. The batch update comes from Haopeng Zhang’s undergraduate thesis at USTC, *高带宽轮式激光惯性里程计* (Point-LIWO). This project reproduces the LiDAR batching contribution and omits wheel odometry. Motion compensation follows FAST-LIO and sr_lio. Please cite Point-LIO and FAST-LIO in research use.

[MIT license](LICENSE). Portions derived from Point-LIO, LOAM and Livox retain their BSD-3 notices.
