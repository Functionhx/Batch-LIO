# Batch-LIO 1.0 · 开发进展

[回到首页](../README.md) · [查看评测](CPU_BENCHMARK.md) · [GitHub 路线图 #9](https://github.com/Functionhx/Batch-LIO/issues/9)

| 方向 | 1.0 已具备 | 尚待验证 |
|---|---|---|
| [#4 Jazzy](https://github.com/Functionhx/Batch-LIO/issues/4) | Docker 镜像、固定驱动版本、Avia 真实回放、RViz2 全景预设 | 该议题已关闭，后续通过容器构建和回放测试维护 |
| [#5 CPU](https://github.com/Functionhx/Batch-LIO/issues/5) | 保留逐点对照、原始地图、可配线程和分批阈值、可选固定尺寸量测累加。提供真值对齐、CPU、峰值内存与帧耗时分位数 | 固定尺寸累加在本次 HILTI 2021 回放中未体现稳定优势，默认关闭。正式推广其他配置前仍需多轮重复测量 |
| [#7 地图与匹配](https://github.com/Functionhx/Batch-LIO/issues/7) | 可选代表点地图、机器人中心裁剪、邻域缓存、自适应密度与鲁棒权重。1,000 步裁剪测试检查容量和缓存一致性 | 对每项策略做多轮消融并统计失败率。稀疏 GICP 会改变量测模型，暂未纳入 |
| [#6 CUDA](https://github.com/Functionhx/Batch-LIO/issues/6) | [已有查询原型与对照记录](https://github.com/Functionhx/Batch-LIO/blob/fralio-cuda/docs/CUDA.md) | 相同地图语义下复测量测归约、CPU 回退、轨迹和端到端延迟。本版本没有 CUDA 加速声明 |
| [#8 Jetson](https://github.com/Functionhx/Batch-LIO/issues/8) | 保持原生 CPU 构建路径 | JetPack 构建、目标设备功耗、温度、降频和 TensorRT 并发均需实机验证 |

在配置中切换地图、线程、窗口长度和鲁棒性选项时，每次只改变一项。查看 [CPU 运行参数](CPU_BENCHMARK.md#cpu-options) 和 [容器测试方法](../docker/README.md)。
