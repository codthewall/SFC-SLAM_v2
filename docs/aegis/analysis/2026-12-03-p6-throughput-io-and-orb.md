# P6 吞吐第一批：io 预读与 ORB 耗时构成（2026-12-03）

本轮目标：在**轨迹逐字节一致**的前提下把前端耗时压下来。计划 §P6 的 F1/F2/F3 三步中，
F1 已落地并验收；F2 在测量后被**判为不成立**（原因见 §3），F3 待测。

## 1 F1：io 预读（已交付）

### 1.1 改动

| 文件 | 改动 |
| --- | --- |
| `src/io/prefetch_frame_source.h` / `.cpp` | 新增 `PrefetchFrameSource`：单生产者（后台线程解码）+ 有界队列（默认 8 帧）+ 单消费者。严格 FIFO，帧的取值、顺序、时间戳均不变。 |
| `src/io/settings.h` | `DataSourceSettings.prefetchFrames = 8`（0 关闭）。 |
| `src/io/settings.cpp` | 以 `optional` 读取（新字段不设必填，避免旧配置一次性报 kMissingField）。 |
| `src/system/module_configs.{h,cpp}` | 把开关投影到 `ModuleConfigs.prefetchFrames`。 |
| `src/system/system_frame.cpp` | `ensureFrameSource()` 里按开关包一层预读源。 |
| `config/tum_freiburg{1_desk2,2_desk}.yaml` | 显式写 `prefetchFrames: 8`。 |
| `CMakeLists.txt` | `sfc_io` 加源文件；新增 `sfc_probe_orb_cost` target。 |

### 1.2 实测（同一二进制、同一配置，仅差 `prefetchFrames`）

| 序列 | ATE | RPE 平移 | RPE 旋转 | 墙钟 |
| --- | --- | --- | --- | --- |
| fr2_desk 基线 w0 | 0.029484 m | 0.002037 m | 0.308782° | 314 s |
| fr2_desk 预读 w2 | **0.029484 m** | **0.002037 m** | **0.308782°** | **229 s（−27%）** |
| fr1_desk2 基线 w0 | 0.061737 m | 0.005735 m | 0.591664° | 45 s |
| fr1_desk2 预读 w2 | **0.061737 m** | **0.005735 m** | **0.591664°** | **40 s（−11%）** |

精度指标与基线逐位相同（不是「在误差范围内」，是同一位数），满足 P6 的硬约束。

分段耗时（fr2_desk，2940 帧）：

| 段 | 基线 w0 | 预读 w2 | 变化 |
| --- | --- | --- | --- |
| io | 24.8 ms/帧 | **0.011 ms/帧** | 解码全部移出关键路径 |
| extract | 16.1 ms/帧 | 18.6 ms/帧 | +2.5（与解码线程抢内存带宽） |
| track | 25.9 ms/帧 | 24.8 ms/帧 | −1.1 |
| loop | 22.0 ms/帧 | 21.1 ms/帧 | −0.9 |
| ba | 10.2 ms/帧 | 10.1 ms/帧 | — |
| 前端合计（io+extract+track） | 66.8 ms/帧 = 15.0 fps | **43.4 ms/帧 = 23.0 fps** | **−35%** |

墙钟 229 s / 2940 帧 = 77.9 ms/帧（12.8 fps），剩余时间主要在 loop（21 ms）与 ba（10 ms）。

### 1.3 顺带查明的构建坑

改 `src/io/settings.h`（结构体加字段）后，`system.cpp.obj` 没有被 ninja 重编，
`io::Settings` 在 `System::Impl` 里是**按值存储**的，于是 `module_configs.cpp`（新布局）
读 `system.cpp.obj`（旧布局）构造的对象，配置加载后立即 0xC0000005。

判据：**改任何 settings 结构体后，必须 `rm -rf build/msvc-release/CMakeFiles/sfc_system.dir`
再构建**，否则症状是「启动即崩、没有任何日志」。

## 2 F0：ORB 耗时构成（已测）

`sfc_probe_orb_cost config/tum_freiburg2_desk.yaml --frames 60 --threads 8`
（`results/probe_orb_cost_fr2_desk.txt`）：

| 项 | 默认线程（16） | 线程 8 |
| --- | --- | --- |
| extract 全流程 | 17.17 ms（σ 1.76） | 17.10 ms |
| 转灰度 | 0.18 | 0.20 |
| detect | 8.40 | 8.12 |
| compute | 8.39 | 8.36 |
| 均匀化 | 0.17 | 0.18 |
| 反投影 | 0.02 | 0.02 |
| 描述子哈希 | 0x3a84368faf69833c | 0x3a84368faf69833c（**逐位一致**） |

两个结论：

1. `detect` 与 `compute` 各占一半，其余四项合计不到 0.4 ms —— 提取的耗时全部在 OpenCV 的 ORB 内部。
2. **OpenCV 已经在用 16 线程**，把线程数压到 8 耗时不变。也就是说这一步不是「没并行」，
   而是「已经并行到接近内存带宽上限」。

## 3 F2 判定：不成立，取消

计划里 F2 的做法是「按 32×32 网格切块、每块各自跑一个 `cv::ORB`、按 cell 索引归并」。
测量后判定这条路不能走：

1. **收益前提不成立**：ORB 内部已由 OpenCV 的 `parallel_for` 按金字塔层并行，耗尽的是内存带宽，
   再在外层分块只会重复计算金字塔（每块各自建 8 层），实测级别的收益拿不到。
2. **破坏逐字节一致**：分块后每块独立建金字塔，块边界层的图像内容不同，检出的角点必然不同；
   每块的 `nFeatures` 也会按块重分配。这会改轨迹，违反 P6 的硬约束。

因此 F2 取消。若仍要压 extract，只剩「减少工作量」这一条路（例如 `oversampleFactor` 2→1、
`nFeatures` 1000→800），那是**精度与速度的交换**，必须先按 R-040 报邻域分布，不能算白拿。

## 4 下一步

现在的前端是 io 0.01 + extract 18.6 + track 24.8 = 43.4 ms/帧。要往 30 fps（33 ms）走，
必须先知道 track 的 24.8 ms 花在哪（投影匹配 / PnP RANSAC / 精化 BA）。这需要给 tracker
加子段计时（计划 F0 的另一半），否则 F3 也是在猜。

另外：**loop 21.1 ms/帧已经超过 ba（10.1 ms），是墙钟里第二大的单项**（237 个关键帧摊下来
每帧约 262 ms）。计划 §9 把它列在范围外，但按实测它比 extract 更值得动。
是否把它拉进本轮，需要重新拍板。
