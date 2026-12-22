<p align="center">
  <a href="docs/assets/batch-lio.mp4"><img width="100%" src="docs/assets/outdoor-run.webp" alt="Batch-LIO 户外跑动实测。橙色轨迹穿过楼宇之间，在远端折返，回到起点。"></a>
</p>

<p align="center">
  <b>中文</b> · <a href="README.en.md">English</a> · <a href="docs/assets/batch-lio.mp4">▶ 演示</a> · <a href="#快速上手">快速上手</a> · <a href="#性能实测">性能实测</a>
</p>

# 1 毫秒，一次联合更新

带着 Livox Avia 跑过楼间通道，急转、折返，再回到起点。蓝色是沿途扫描的点云，橙色是 **Batch-LIO** 估计的运动轨迹。

Batch-LIO 是一套默认在 CPU 上运行的激光惯性里程计。它把 1 毫秒内的激光点合并到一次滤波更新里。在 HILTI 2021 室内实测中，开启可选的代表点地图后，平均每帧耗时从逐点模式的 **7.98 ms 降至 1.86 ms**。

> **ROS 2 Humble / Jazzy** · [Jetson AGX Orin 实测](docs/JETSON.md) · **Livox Avia / Horizon · Ouster-64 · Velodyne-16** · [MIT](LICENSE)

## 性能实测

<img src="docs/assets/hilti.svg" width="100%" alt="HILTI 2021 UZH Run 2 的 889 帧均匹配到真值。逐点、默认分批和代表点地图分别耗时 7.98、6.39 和 1.86 毫秒。">

**同一条路线，三种处理方式。** 在这段 77 米的室内行程中，三种模式都完成了 889 帧。右图将代表点模式的估计轨迹叠在真值上。橙色为真值，青色为估计轨迹，白点沿轨迹示意行进方向。

默认模式保留原始地图。代表点模式只在每个体素内保留少量实测点，缩短查找邻近点的时间。图中为 ROS 2 Jazzy 容器内一次 4 倍速回放，**4.3×** 指代表点模式相对逐点模式的帧处理加速。

[查看真值评测和复现命令](docs/CPU_BENCHMARK.md) · [版本说明](CHANGELOG.md)

<details>
<summary><b>早期版本的 Avia 回放与消融实验</b></summary>

<img src="docs/assets/speed-zh.svg" width="100%" alt="outdoor_run 从 2.56 降到 0.54 毫秒，quick-shack 从 12.42 降到 3.51 毫秒，HKU_MB 从 16.21 降到 4.56 毫秒。">

每组以该序列的逐点耗时为 100%，条形越短越快。测试平台为 32 核 x86_64。前两组使用 ROS 2 Humble，同一程序切换逐点和 1 ms 分批模式，第三组来自 ROS 1。

- **轨迹**　HKU_MB 全程约 103 m，分批轨迹与逐点基线平均相差 3.1 cm。这些序列没有外部真值，轨迹差异衡量两种模式的一致性。
- **窗口**　quick-shack 上的 1–2 ms 窗口兼顾速度和轨迹一致性。运动越快，越要留意长窗口带来的漂移。
- **多线程**　ROS 1 quick-shack 上，1 ms 分批开启 OpenMP 后，每帧从 6.72 ms 降到 3.35 ms。逐点模式开启 OpenMP 反而变慢。
- **闭环**　outdoor_run 在 ROS 1 上的首尾距离改善未在 ROS 2 上稳定复现。

[ROS 2 实验记录](docs/RESULTS_ROS2.md) · [ROS 1 对照与消融](docs/RESULTS.md) · [实验脚本](scripts/)

</details>

### Jetson 上的里程计与感知

在 **Jetson AGX Orin 64 GB** 上，用 CPU 计算里程计，把 GPU 留给 TensorRT。在一次 HILTI 2021 原速回放中，GPU 平均利用率为 97.0%，全部 889 帧都匹配到真值。从雷达回调到位姿发布，P95 延迟单跑为 **28.0 ms**，并发为 **28.4 ms**。

<img src="docs/assets/jetson.svg" width="100%" alt="AGX Orin 单跑与并发推理时的延迟、GPU 与 SoC 供电轨功耗、峰值结温和功耗曲线">

[使用 Jetson CPU 配置](config/jetson_cpu.yaml) · [实机测试与共享 GPU 压力对照](docs/JETSON.md)

## 这 1 毫秒里发生了什么

<img src="docs/assets/timing.svg" width="100%" alt="更新节奏示意图。上方按点时间戳更新，下方每个 1 毫秒窗口联合更新一次。">

上图演示同一串激光点的两种处理方式。上方每个橙色短线代表一次独立更新，下方蓝色区域把同一窗口内的点放在一起。点的时间戳仍然保留，用来补偿运动。

1. **分组**　按采样时间划分短窗口，把窗口末端作为共同参考时刻。
2. **运动补偿**　用 IMU 推算的运动状态，把每个点补偿到参考时刻。
3. **联合更新**　并行查找邻近点、拟合平面，合并有效残差，执行一次滤波更新。

<details>
<summary>展开数据流图</summary>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/assets/pipeline-dark.svg">
  <img src="docs/assets/pipeline-light.svg" width="100%" alt="点云分组、去畸变、邻域查询、联合更新与地图维护">
</picture>

</details>

## 快速上手

**只想看效果？** [下载演示短片](docs/assets/batch-lio.mp4)，无需安装 ROS。短片使用 `outdoor_run` 的累积配准点云和里程计轨迹，加速播放并按高度着色。

**已有 ROS 2 bag？** 在仓库根目录运行以下命令。镜像会构建 Batch-LIO、固定版本的 Livox 驱动，并运行 CPU 单元测试。

```bash
docker build -f docker/jazzy.Dockerfile -t batch-lio:jazzy .
```

把包含 `metadata.yaml` 的 Avia bag 目录挂载到容器，验证点云、轨迹和里程计输出。

```bash
BAG="$HOME/batch_lio_ws/bags/quick-shack"
docker run --rm --network none -v "$BAG:/bag:ro" -e BATCH_LIO_BAG=/bag \
  batch-lio:jazzy bash -c 'colcon test --packages-select batch_lio --return-code-on-test-failure && colcon test-result --verbose'
```

[Docker 交互运行和数据要求](docker/README.md) · [户外全景 RViz2 视角](docker/README.md#outdoor-demo-view) · [ROS 1 bag 转换](scripts/convert_bag.py)

<details>
<summary><b>在 ROS 2 Humble 上运行 RViz2</b></summary>

准备 Ubuntu 22.04、ROS 2 Humble Desktop、PCL、Eigen、colcon 和 ROS 的 pcl_conversions。从本仓库根目录执行。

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

在第二个终端回放数据。

```bash
source ~/batch_lio_ws/install/setup.bash
ros2 bag play ~/batch_lio_ws/bags/quick-shack --topics /livox/lidar /livox/imu
```

RViz2 中彩色点云为 `/cloud_registered`，黄色轨迹为 `/path`，位姿来自 `/aft_mapped_to_init`。没有显示时，先检查固定坐标系是否为 `camera_init`，再检查 [Avia 配置](config/avia.yaml) 中的话题、外参和 IMU 单位。

</details>

### 切换运行模式

| 参数 | 默认值 | 用途 |
|---|---:|---|
| `batch_dt` | `0.001` | 窗口长度，单位秒。设为 `0.0` 可切回逐点对照 |
| `map_backend` | `original_cpu` | 可选 `representative_cpu`，每个体素默认保留最多 4 个代表点 |
| `batch_omp` | `false` | 设为 `true` 开启 OpenMP 并行匹配 |
| `batch_deskew` | `true` | 补偿窗口内的运动 |
| `publish.path_max_poses` | `4096` | 限制 RViz 轨迹历史。设为 `0` 可保留全部位姿 |

在已加载工作区的终端中，用以下命令试用代表点地图。开启多线程可另加 `-p batch_omp:=true`。

```bash
ros2 run batch_lio batchlio_mapping --ros-args \
  --params-file "$(ros2 pkg prefix batch_lio)/share/batch_lio/config/avia.yaml" \
  -p map_backend:=representative_cpu \
  -p representative_prune_radius:=150.0 -p representative_prune_interval:=50
```

## 开发进展

[版本进展](docs/ROADMAP.md) · [路线图 #9](https://github.com/Functionhx/Batch-LIO/issues/9) · [CPU 优化 #5](https://github.com/Functionhx/Batch-LIO/issues/5) · [地图与匹配 #7](https://github.com/Functionhx/Batch-LIO/issues/7)

默认使用 CPU。主线新增[稀疏 GICP 和可选 CUDA 实验](docs/ACCELERATED.md)，附三组实测数据。小窗口下推荐 CPU。[Jetson 实测报告](docs/JETSON.md) 包含与 TensorRT 并发时的延迟、功耗和温度。ROS 1 版本保存在 [ros1-noetic](https://github.com/Functionhx/Batch-LIO/tree/ros1-noetic)。

## 致谢与许可

Batch-LIO 基于香港大学 MARS 实验室的 [Point-LIO](https://github.com/hku-mars/Point-LIO)。分批更新思路来自中国科学技术大学张昊鹏的本科毕业设计《高带宽轮式激光惯性里程计》（Point-LIWO）。本项目复现其中的激光分批更新部分，不包含轮速计。运动补偿参考 FAST-LIO 和 sr_lio。研究使用请引用 Point-LIO 和 FAST-LIO。

本项目采用 [MIT 许可](LICENSE)，源自 Point-LIO、LOAM 和 Livox 的部分保留其 BSD-3 声明。
