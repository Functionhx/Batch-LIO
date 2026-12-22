# 代表点地图、稀疏匹配与 CUDA

[中文首页](../README.md) · [English](../README.en.md) · [Docker](../docker/README.md) · [Jetson 实机测试](JETSON.md)

**小时间窗优先用 CPU。** 本页记录 v1.0 发布后的实验。保持 `map_backend:=original_cpu` 可使用原始 CPU 地图，切换到 `representative_cpu` 可以减少每个体素存储的点数。以下功能均需显式开启。

## 稀疏 GICP

当地图仅返回 3 或 4 个邻点时，原有路径会跳过这次匹配。设置 `sparse_gicp:=true` 后，节点会尝试使用同一时间窗内的局部点与地图邻域构造两份协方差，按当前旋转对齐，再对三维残差与雅可比执行相同的白化变换。其原理参考 [Generalized-ICP](https://www.roboticsproceedings.org/rss05/p21.html)。

- 同一窗口内最多使用按时间相邻的 25 个点，源邻域半径为 1.5 m。共线、坍缩、非有限或距离过远的匹配会被丢弃。
- `sparse_gicp_max_distance` 控制最近关联距离，默认 0.3 m。`sparse_gicp_sigma` 控制正则化尺度，默认 0.05 m。
- 每个有效 GICP 匹配贡献三行量测，仍然在窗口内做一次联合更新。五邻点的点到平面路径保持原样。GICP 与自适应密度仅支持 CPU 后端。
- `gicp_matches` 在退出时显示实际补充的匹配数量。精度收益依赖数据，建议从关闭状态做单项对照。

```bash
ros2 run batch_lio batchlio_mapping --ros-args \
  --params-file "$(ros2 pkg prefix --share batch_lio)/config/avia.yaml" \
  -p map_backend:=representative_cpu -p sparse_gicp:=true
```

## CUDA 分流

`BATCH_LIO_ENABLE_CUDA` 默认关闭。启用后，选择 `map_backend:=representative_cuda` 会在显存维护代表点地图。达到 `cuda_min_batch_points` 的窗口在 GPU 完成点变换、查询、平面拟合、雅可比和 HᵀH / Hᵀz 归约。CPU 负责 IMU 传播和小矩阵滤波求解。每个窗口的归约结果和逐点地图插入标志传回 CPU。

小窗口直接查询 CPU 镜像。地图容量由 `representative_map_capacity` 限制。机器人中心裁剪实际移除体素时，程序从 CPU 镜像重建 GPU 表。设备不可用或 CUDA 调用失败时，节点继续使用 CPU 镜像。退出报告包含设备是否仍在工作、CPU/GPU 分流、重建、回退和容量计数。基准程序遇到意外回退会报错。

## Docker 验证

以下示例使用 x86_64 Linux、已配置的 NVIDIA Container Toolkit、CUDA 12.8 工具链和 RTX 4070 Ti SUPER。先在仓库根目录执行 [Jazzy 镜像构建](../docker/README.md)。修改 CUDA 目录和目标架构以匹配机器。宿主机工具链只读挂载，编译、测试和回放均在容器内执行。

```bash
BAG="$HOME/batch_lio_ws/bags/bench/hilti2021_uzh_run2"
TRUTH="$HOME/datasets/hilti-2021/ground_truth/uzh_tracking_area_run2_imu.txt"
OUT="$(mktemp -d)"
docker run --rm --gpus all --network none -u "$(id -u):$(id -g)" \
  -e HOME=/tmp -e OPENBLAS_NUM_THREADS=1 -e CUDA_ARCH=89 -e SANITIZE=1 \
  -e ACCEL_WS=/out/accelerated -v "$OUT:/out" \
  -v /usr/local/cuda-12.8:/usr/local/cuda-12.8:ro \
  -v "$BAG:/bag:ro" -v "$TRUTH:/truth.txt:ro" batch-lio:jazzy bash -ec '
    export PATH="/usr/local/cuda-12.8/bin:$PATH"
    export LD_LIBRARY_PATH="/usr/local/cuda-12.8/lib64:$LD_LIBRARY_PATH"
    cd /ws/src/batch_lio
    scripts/build_accelerated.sh
    export AMENT_PREFIX_PATH="$ACCEL_WS/install:$AMENT_PREFIX_PATH"
    python3 scripts/cpu_benchmark.py hilti2021 /bag /truth.txt /out/compare \
      --rate 4 --profiles sparse_gicp representative batch cuda_mixed cuda cuda_forced'
```

- `cuda` 默认门槛为 512 点，可用 `--cuda-min-points` 调整。`cuda_mixed` 使用 16 点，`cuda_forced` 使用 1 点。这两个低门槛用于验证设备路径。
- `cached`、`density`、`gate`、`cauchy`、`sparse_gicp` 分别只启用一种附加策略。对照档 `representative` 以 150 m 半径、每 50 批插入检查一次裁剪。
- 各组使用相同时间戳和 IMU 初始化记录。测试程序检查进程退出、真值匹配覆盖率、时间戳和实际后端计数。数据输入遵循 [CPU 评测协议](CPU_BENCHMARK.md)。

## 实测结果

平台为 Ryzen 9 9950X、RTX 4070 Ti SUPER、CUDA 12.8、ROS 2 Jazzy。每行代表一次完整回放。发布延迟从 LiDAR 回调入口量到帧位姿发布结束。帧均值只计节点内部的帧处理。CPU 100% 表示一个逻辑核，RSS 为进程内存峰值，不含显存。ATE 与 1 秒 RPE 均为平移 RMSE。

| 序列 | 模式 | 帧数 / 匹配 | 帧均值 ms | 发布 P50 / P95 / P99 ms | CPU % | RSS MiB | ATE / RPE m | GICP 匹配 | GPU 窗口 |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| HILTI 2021 (4×) | batch | 889 / 889 | 6.31 | 8.04 / 13.40 / 19.33 | 26.0 | 70.0 | 0.207 / 0.093 | — | — |
| HILTI 2021 (4×) | representative | 889 / 889 | 1.84 | 3.80 / 7.50 / 10.42 | 9.4 | 71.0 | 0.217 / 0.084 | — | — |
| HILTI 2021 (4×) | sparse_gicp | 889 / 889 | 1.87 | 3.75 / 7.37 / 10.62 | 9.4 | 70.2 | 0.221 / 0.085 | 2806 | — |
| HILTI 2021 (4×) | cuda | 889 / 889 | 1.87 | 3.78 / 7.42 / 10.48 | 9.4 | 162.7 | 0.217 / 0.084 | — | 0 |
| HILTI 2021 (4×) | cuda_mixed | 889 / 889 | 4.06 | 5.91 / 10.80 / 14.03 | 17.6 | 163.3 | 0.224 / 0.086 | — | 22367 |
| HILTI 2021 (4×) | cuda_forced | 889 / 889 | 8.80 | 10.56 / 14.94 / 19.92 | 35.3 | 162.7 | 0.224 / 0.086 | — | 85652 |
| HILTI 2022 (3×) | batch | 737 / 687 | 4.09 | 34.16 / 41.85 / 42.79 | 16.4 | 84.8 | 0.173 / 0.103 | — | — |
| HILTI 2022 (3×) | representative | 737 / 687 | 1.15 | 34.29 / 35.69 / 36.21 | 8.3 | 88.6 | 0.103 / 0.078 | — | — |
| HILTI 2022 (3×) | sparse_gicp | 737 / 687 | 1.18 | 34.21 / 35.69 / 36.42 | 8.4 | 88.5 | 0.132 / 0.073 | 725 | — |
| TIERS (1×) | representative | 443 / 443 | 7.19 | 8.84 / 9.56 / 10.24 | 10.6 | 99.8 | 0.185 / 0.093 | — | — |
| TIERS (1×) | sparse_gicp | 443 / 443 | 7.19 | 8.59 / 9.49 / 10.59 | 10.2 | 100.0 | 0.184 / 0.094 | 441 | — |
| TIERS (1×) | cuda | 443 / 443 | 7.86 | 9.00 / 9.90 / 10.82 | 11.5 | 193.7 | 0.185 / 0.093 | — | 0 |

三组共 12 次回放均通过程序退出、帧与时间戳对齐、初始化一致和轨迹覆盖检查，按这套条件观测到 0/12 次失败。每个组合只运行一次，不能据此推断长期失败率。

- **稀疏匹配** 在三个序列上均有实际贡献。HILTI 2022 的 RPE 从 0.078 m 降至 0.073 m，ATE 从 0.103 m 升至 0.132 m。默认保持关闭。
- **GPU 分流** 在 HILTI 2021 上，门槛为 512 时，GPU 维护地图，但所有量测仍由 CPU 处理。降至 16 后，22,367 个窗口走 GPU。强制所有窗口走 GPU 后平均耗时从代表点 CPU 的 1.84 ms 升到 8.80 ms。设备端使用独立的浮点平面求解器和信息归约，完整轨迹允许出现数值差异。
- **查询微基准** 在 256 点时 CPU / GPU 分别用时 36.15 / 43.59 µs，320 点为 47.70 / 43.87 µs，512 点为 94.28 / 46.98 µs。第一个 GPU 更快的采样点为 320。这里测量的是包含传输的邻域查询。全流程还有更新地图、同步、求解和数据搬运成本。
- **数值验证** 在同一组合成输入上，4,096 次邻域查询与 CPU 参考一致。固定和估计外参两种模式分别验证 512 行的 HᵀH 与 Hᵀz，额外的 initcheck 检查发现诊断行的对齐间隙未初始化。改为显式置零后，Compute Sanitizer 的 memcheck、initcheck、racecheck 均为 0 错误。
- **回退与容量** 隐藏 GPU 后，CUDA 版回退到 CPU 镜像，在 quick-shack 上写出 470 条状态记录。另一轮将裁剪半径缩至 4 m，触发 47 次重建，最终 CPU 与 GPU 各保留 1,135 个体素。两轮为功能检查，未用于速度对比。

原始记录 · [HILTI 2021](benchmarks/backends/hilti2021.json) · [HILTI 2022](benchmarks/backends/hilti2022.json) · [TIERS](benchmarks/backends/tiers_ouster.json) · [查询分流](benchmarks/backends/crossover.csv) · [数值与回退检查](benchmarks/backends/gpu-checks.txt) · [v1.0 其余策略消融](https://github.com/Functionhx/Batch-LIO/releases/download/v1.0/HILTI-2021-ablation.json)
