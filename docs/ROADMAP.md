# Batch-LIO · 开发进展

[回到首页](../README.md) · [查看评测](CPU_BENCHMARK.md) · [GitHub 路线图 #9](https://github.com/Functionhx/Batch-LIO/issues/9)

| 方向 | 已完成 | 实测结论与限制 |
|---|---|---|
| [#4 Jazzy](https://github.com/Functionhx/Batch-LIO/issues/4) | Docker 镜像、固定驱动版本、Avia 真实回放、RViz2 全景预设 | 该议题已关闭，后续通过容器构建和回放测试维护 |
| [#5 CPU](https://github.com/Functionhx/Batch-LIO/issues/5) | 保留逐点对照、原始地图、可配线程和分批阈值、可选固定尺寸量测累加。提供真值对齐、CPU、峰值内存与帧耗时分位数 | 固定尺寸累加在本次 HILTI 2021 回放中未体现稳定优势，默认关闭。正式推广其他配置前仍需多轮重复测量 |
| [#7 地图与匹配](https://github.com/Functionhx/Batch-LIO/issues/7) | 可选代表点地图、机器人中心裁剪、邻域缓存、自适应密度与鲁棒权重。1,000 步裁剪测试检查容量和缓存一致性 | [稀疏 GICP 已完成独立对照](ACCELERATED.md)，精度收益因场景而异，默认关闭 |
| [#6 CUDA](https://github.com/Functionhx/Batch-LIO/issues/6) | [可选 CUDA 代表点地图和量测归约](ACCELERATED.md)，支持 CPU 回退与容量统计 | 小窗口内未观察到端到端提速，保留实验模式 |
| [#8 Jetson](https://github.com/Functionhx/Batch-LIO/issues/8) | [AGX Orin 板端实测](JETSON.md)，包含分流、功耗、温度、降频监测和 TensorRT 并发 | 在本次 1 ms 回放中，推荐使用 [CPU 代表点配置](../config/jetson_cpu.yaml)，把 GPU 留给感知。其他板型和功耗模式需要重新测量 |

在配置中切换地图、线程、窗口长度和鲁棒性选项时，每次只改变一项。查看 [CPU 运行参数](CPU_BENCHMARK.md#cpu-options) 和 [容器测试方法](../docker/README.md)。
