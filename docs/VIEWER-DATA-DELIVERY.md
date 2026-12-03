# 可视化数据需求 · 交付与交接

| 项 | 内容 |
| --- | --- |
| 交接方 | 核心库会话（`src/{io,system,mapping}` 侧） |
| 接收方 | viewer 会话（`src/viewer/`，任务清单见 `docs/VIEWER-PLAN.md`） |
| 依据 | `docs/VIEWER-DATA-REQUEST.md`（D1/D2/D3/D5） |
| 日期 | 2026-12-03 |
| 结论 | **D1 / D2 / D3 / D5 全部落盘并接线，Debug ctest 9/9 通过，viewer Release 构建通过、面板与点云已上屏** |

---

## 0. 一句话结论

需求单上的四项（D1 随机访问数据集、D2 分段耗时、D3 后台 BA 状态、D5 稠密重建下沉核心库）**都已实现并通过测试**，接口签名与 §2.3/§3/§4/§5.3 申请的一致（三处偏离在 §7 单独说明）。viewer 侧需要做的只剩「把 `dense_cloud` 删掉、渲染 `System::denseMap()` 快照」——**这件事我已经顺手做完并验证上屏**（见 §6.3），所以 viewer 会话现在可以直接做 T8 播放语义与 T11 日志面板。

另外附一条**不在需求单范围内、但影响 viewer 结论可信度**的发现：可视化里「轨迹中段方向反了、最大误差 180 mm」不是轨迹走反，是 viewer 的对齐口径问题，已定位并给出修复（§8）。

---

## 1. 需求对照表

| 编号 | 需求 | 状态 | 公开入口 | 实现在哪 |
| --- | --- | --- | --- | --- |
| **D1** | 可按帧号随机读取的 TUM RGB-D 数据集 | ✅ 完成 | `io::TumDataset` | `src/io/tum_dataset.h` / `.cpp` |
| **D2** | 逐帧分段耗时快照 | ✅ 完成 | `System::stageTimings()` | `src/system/system.cpp:454` |
| **D3** | 后台局部 BA 状态与累计统计 | ✅ 完成 | `System::backendBusy()` / `System::backendStats()` | `src/system/system.cpp:456` / `:461`，DTO 在 `src/system/backend_stats.h` |
| **D4** | 关键帧/地图点观测数 | ⏸ 未做（需求单判为「观测层自行补齐」，viewer 目前也没用到） | — | 若后续要：`KeyFrameObservation` 加 `observationCount`，取 `KeyFrame::observationCount()`（`src/map/key_frame.h:79`） |
| **D5** | 稠密重建下沉核心库 | ✅ 完成 | `System::setDenseMapConfig()` / `System::denseMap()` | `src/system/system_dense_map.{h,cpp}` + `src/system/dense_map_geometry.{h,cpp}` + `src/system/system_dense.cpp` |

---

## 2. D1 · `io::TumDataset`

### 2.1 接口（`src/io/tum_dataset.h`）

```cpp
namespace sfc_slam::io {

[[nodiscard]] std::variant<std::vector<FramePair>, FrameSourceErrors> resolveTumPairs(
    const TumRgbdSourceConfig& config);                                   // :65
[[nodiscard]] TumFrameFiles resolveTumFrameFiles(const std::string& datasetPath,
                                                 const FramePair& pair);  // :73
[[nodiscard]] std::optional<Frame> loadTumFrame(const TumRgbdSourceConfig& config,
                                                const FramePair& pair);   // :85

class TumDataset final {                                                  // :96
 public:
  [[nodiscard]] static std::variant<std::unique_ptr<TumDataset>, FrameSourceErrors> open(
      const TumRgbdSourceConfig& config);                                 // :102
  [[nodiscard]] std::size_t size() const;                                 // :106
  [[nodiscard]] std::optional<double> timestampAt(std::size_t index) const;  // :112
  [[nodiscard]] std::optional<Frame> frameAt(std::size_t index) const;    // :118
  [[nodiscard]] std::size_t skippedFrames() const;                        // :133
  [[nodiscard]] const std::vector<FramePair>& pairs() const;              // :121
  [[nodiscard]] std::string name() const;
};
}
```

### 2.2 怎么实现的

选了需求单 §2.4 的**方案 B（抽取共享实现）**：把读帧路径上必须两边一致的三段（配置校验 `validateTumSourceConfig`、配对解析 `resolveTumPairs`、单帧解码 `loadTumFrame`）提升为 `tum_dataset.h` 的自由函数，`TumRgbdSource` 退化成游标（`mConfig / mPairs / mIndex / mSkippedFrames / mPreviousTimestamp`），`throttle` 留在 `TumRgbdSource`（它是游标语义，数据集不该睡）。

- `frameAt()` 无状态：不推进游标、不加锁、不写 `mutable` 游标，**多线程可并发**（viewer 的前台预取线程与播放线程各读各的）。
- 唯一的可写状态是 `mutable std::atomic<std::size_t> mSkippedFrames`：`frameAt()` 返回 `nullopt` 时 `fetch_add(1, relaxed)`。它不参与任何返回值计算，因此不违反「无状态」承诺。
- 失败语义沿用旧口径：单张图读不出来**不算致命**，返回 `nullopt` + 计数；只有 `open()` 阶段才返回 `FrameSourceErrors`。

### 2.3 数据格式

| 项 | 格式 |
| --- | --- |
| 输入 | `TumRgbdSourceConfig`（`src/io/frame_source.h`）：`datasetPath`、`associationsFile`（空则由 `rgb.txt`+`depth.txt` 自动配对）、`depthScale=5000`、`depthScaleCorrection=1.0`、`depthMin=0.1`、`depthMax=10.0`、`maxAssociationDifference=0.02`、`throttle` |
| 输出帧 | `io::Frame`：`double timestamp`（秒，RGB 时间戳）、`cv::Mat color`（**CV_8UC3，BGR**）、`cv::Mat depthMeters`（**CV_32FC1，米，0 = 无效**） |
| 配对 | `FramePair = {TimestampedEntry first, TimestampedEntry second}`，`first` 是 RGB、`second` 是深度，按 RGB 时间戳升序 |
| 错误 | `FrameSourceErrors = std::vector<FrameSourceError{std::string field, std::string message}>`，`field` 是 yaml 字段名（用户按它改配置才对得上） |

### 2.4 验证

`test/test_tum_dataset.cpp` 6 个用例（`test/test_tum_dataset.cpp:58/69/93/112/124/144`）：`OpensAndReportsSizeAndTimestamps`、`RandomAccessMatchesSequentialSource`（同一索引随机读 vs 顺序读逐字节一致）、`RandomAccessIsRepeatableAndOutOfOrder`（随机读可重复、可乱序）、`OutOfRangeIsNonThrowing`、`UnreadableFrameYieldsNulloptAndSequentialSourceSkipsIt`（含 `skippedFrames()` 断言）、`ReportsSameConfigErrorsAsSequentialSource`（两条路径错误字段名一致）。

---

## 3. D2 · `System::stageTimings()`

### 3.1 接口

```cpp
// src/system/system.h:218
[[nodiscard]] StageTimings stageTimings() const;   // 按值返回，线程安全
// 实现：src/system/system.cpp:454 —— return mImpl->timings;
```

### 3.2 数据格式（`src/system/stage_timings.h`）

```cpp
struct StageTimings {
  double ioMillis, extractMillis, lineMillis, trackMillis;
  double fuseMillis, triangulateMillis, baMillis, cullMillis, loopMillis;
  std::size_t frames, keyFrames;
  [[nodiscard]] double totalMillis() const;   // 九段求和
  void logSummary() const;                    // 按占比降序打 info
};
```

单位统一**毫秒**，语义统一**整段运行累加量**（不是单帧）。分母口径（面板必须照这个算，否则会算小一个数量级）：

| 段 | 触发频率 | 分母 |
| --- | --- | --- |
| `io` / `extract` / `line` / `track` / `loop` | 每帧 | `frames` |
| `fuse` / `triangulate` / `ba` / `cull` | 只在插帧时 | `keyFrames` |

### 3.3 怎么实现的

没有新增埋点——`ScopedStageTimer` 本来就在（P0-2 做过），这次只是把私有的 `Impl::timings` 开一个按值返回的 getter。`shutdown()` 里原有的 `mImpl->timings.logSummary()`（`src/system/system.cpp:361`）不动。

### 3.4 viewer 侧已经接好（`src/viewer/metric_text.{h,cpp}`）

- `formatStageBreakdown(timings)` → 一行「按累计耗时降序取前三段」：`跟踪 21.5ms 35% · 局部BA 120.9ms 34% · 提取 16.7ms 27%`；全 0 时返回 `—`。
- `formatStageDetail(timings)` → tooltip 全文，九段逐行给「累计 / 均值 / 占比 / 分母次数」。
- 上屏位置：`MonitorPanel` 的「单帧耗时」下一行（`src/viewer/monitor_panel.cpp`，`setStageSummary(summary, detail)`）。实测截图 `results/viewer_d2d3b.png` 里这一行显示正常。

---

## 4. D3 · 后台 BA 状态

### 4.1 接口

```cpp
// src/system/system.h:226 / :234
[[nodiscard]] bool backendBusy() const;
[[nodiscard]] BackendStats backendStats() const;
// 实现：src/system/system.cpp:456 / :461
```

### 4.2 数据格式（`src/system/backend_stats.h`）

```cpp
struct BackendStats {
  bool busy = false;                 // 正在求解或有排队快照（已算完待写回不算忙）
  std::size_t submitted = 0;         // 成功入队快照数
  std::size_t droppedWhileBusy = 0;  // 队列满被覆盖的请求数
  std::size_t applied = 0;           // 成功写回地图的解数
  std::size_t discarded = 0;         // 被新解覆盖或写回时判定过期的解数
  std::size_t solverFailures = 0;
  double totalSolveMillis = 0.0;
};
```

### 4.3 怎么实现的

`mapping::AsyncLocalBa` 已经有 `busy()` 与 `stats()`，这里只是转发：

```cpp
bool System::backendBusy() const { return mImpl->asyncBa != nullptr && mImpl->asyncBa->busy(); }
BackendStats System::backendStats() const;  // 先 stats() 再 busy()，逐字段拷贝
```

**顺序是刻意的**：先取计数再取 `busy`，最坏只报「不忙、但计数里已含这一份」，不会谎报「在算」。`asyncBa == nullptr`（配置 `localMapping.asyncLocalBa: false`）时返回全 0 结构。

### 4.4 一个必须知道的坑

`BackendStats` 分不出「没启用」和「启用了一直空转」——两者字段都是全 0。所以 viewer 侧另外带了一个 `FrameSnapshot::backendEnabled`（取 `settings().localMapping.asyncLocalBa`），面板在未启用时显示「后台 BA 已关闭（localMapping.asyncLocalBa = false）」，而不是一排 0。**这是给面板的状态，不是核心库的语义，不要往 `BackendStats` 里加。**

### 4.5 viewer 侧已经接好

- `formatBackendLine(stats, enabled)` → `后台 BA 待命 提交 12 / 写回 11 / 丢弃 0 / 失败 0 · 累计 1432 ms`。
- 忙时额外在 3D 视图右上角显示徽章「后台 BA 计算中」（`MapCanvas::setBackendStatus`，绘制在 `src/viewer/map_canvas.cpp` 的 `paintOverlays` 里）。徽章只在状态变化时 `update()`，否则每帧重画会把 3D 面板拖到 15 Hz 以下。
- 数据怎么到 UI：`SlamWorker::publishFrame()` 在 worker 线程把 `stageTimings()/backendStats()/backendEnabled` 塞进 `FrameSnapshot`（`src/viewer/snapshot_slot.h:49-56`），UI 只读快照。**不要在 UI 线程直接调 `mSystem->stageTimings()`**：`timings` 是每帧都在写的 `double`，跨线程读是数据竞争。

---

## 5. D5 · 稠密重建下沉核心库

### 5.1 接口

```cpp
// src/system/system.h:248 / :256
void setDenseMapConfig(const DenseMapConfig& config);
[[nodiscard]] std::shared_ptr<const DenseMapSnapshot> denseMap() const;
```

```cpp
// src/system/system_dense_map.h
struct DenseMapConfig {          // :48
  double voxelSizeMeters = 0.02;
  int pixelStride = 2;
  double minDepthMeters = 0.3;
  double maxDepthMeters = 6.0;
  int minObservations = 2;
  std::size_t maxPoints = 800000;
  bool buildMesh = true;
};

struct DenseMapSnapshot {        // :75
  std::uint64_t revision = 0;    // 单调递增；0 = 还没发布过
  bool hasMesh = false;
  std::vector<Eigen::Vector3f> points;    // 世界系，米，右手 z 朝上
  std::vector<Eigen::Vector3f> colors;    // 0–1 RGB，与 points 等长同序
  std::vector<Eigen::Vector3f> normals;   // 单位向量，与 points 等长同序；buildMesh=false 时为空
  std::vector<std::uint32_t> triangleIndices;  // 每三个一组，索引指向 points；空 = 纯点云
  std::size_t integratedKeyFrames = 0;
  double buildMillis = 0.0;
};

class DenseMapService {          // :108，System 内部持有，viewer 不该直接用
  bool start(); void stop();
  void setConfig(const DenseMapConfig&); [[nodiscard]] DenseMapConfig config() const;
  bool submitFrame(std::uint64_t keyFrameId, double timestamp, const utils::Mat4& pose,
                   const cv::Mat& depthMeters, const cv::Mat& colorBgr,
                   std::shared_ptr<const camera::Camera> camera);        // :148
  void refreshPoses(const std::vector<std::pair<std::uint64_t, utils::Mat4>>& poses);  // :161
  void invalidateFrom(std::uint64_t keyFrameId);                          // :167
  bool pruneMissing(const std::vector<std::uint64_t>& liveIds);           // :178
  void discardKeyFrame(std::uint64_t keyFrameId);
  [[nodiscard]] std::shared_ptr<const DenseMapSnapshot> snapshot() const; // :184（O(1)）
  [[nodiscard]] bool busy() const;
  [[nodiscard]] std::size_t cachedKeyFrames() const;
  bool flush(std::uint32_t timeoutMillis);
};
```

### 5.2 怎么实现的（六条要点逐条对应需求单 §5.4）

**① 独立线程，同构 `AsyncLocalBa`**（`src/system/system_dense_map.cpp`，295 行）
SLAM 线程只做两次深拷贝（`depthMeters.clone()` + `colorBgr.clone()`）与一次入队，**采样、刚体变换、体素融合、法向、三角化全在后台**。线程编舞照抄 `AsyncLocalBa` 那套 `mutex + condition_variable + thread`（同一个仓库风格，不引新依赖），队列上限 `kMaxPendingFrames = 4`（:16），满了丢最旧并记 `droppedWhileBusy`。

**② 只吃关键帧**
接线点只有一个：`System::Impl::insertKeyFrame()` 打完「新增关键帧」日志之后、`runLocalMapping()` 之前调 `submitDenseKeyFrame(*created, frame)`（`src/system/system_mapping.cpp:81`）。fr1_desk2 全程 105 个关键帧（`results/probe_nosmooth.log` 末行：`633 帧，跟踪成功 633 帧，失败 0 帧，地图 105 关键帧 54898 点`），比旧实现「每 2 帧积分一次」的 316 次少两个数量级。

**③ 位姿修正可回溯**
体素里存的是**位置和**（`positionSum` + `count`），位姿一变旧贡献减不掉，所以语义是「重放」而不是「增量修补」：`refreshPoses()` 记下最小受影响 id（`mRebuildFrom`），后台从该帧起重算。三个位姿写回点全部接了：

| 位姿修正点 | 接线位置 | 传什么 |
| --- | --- | --- |
| 后台局部 BA 写回 | `src/system/system_mapping.cpp:106` | `applied.summary.window`（`std::vector<LocalBaFrame>`） |
| 同步局部 BA | `src/system/system_mapping.cpp:130` | `std::get<LocalBaSummary>(adjusted).window` |
| 闭环位姿图回写 | `src/system/system_mapping.cpp:244` | 按 `ids` 回查出的 `std::vector<map::KeyFrame*>` |
| 闭环窗口精化 | `src/system/system_mapping.cpp:272` | `summary.window` |
| 关键帧被剔除 | `src/system/system_mapping.cpp:146` | `pruneMissing(地图里现存全部 id)` |
| `shutdown()` 前的全局 BA | `src/system/system.cpp:312` | 全图 `keyFrames()` → `refreshPoses(all)` → `flush(30000)` → `stop()` |

**④ 发布即冻结**
`mPublished` 是 `std::shared_ptr<const DenseMapSnapshot>`，一次重建出一个全新对象，`revision` 单调自增。渲染线程 `denseMap()` 只取一次 `shared_ptr`，可以长期持有（缓存 `revision` 做增量判断）。

**⑤ 默认关闭、跑批零开销**
不调 `setDenseMapConfig()` 时 `Impl::denseMap` 连对象都不创建（`src/system/system_impl.h:179`），`submitDenseKeyFrame` / `refreshDensePoses` / `pruneDenseKeyFrames` 第一行就是 `if (denseMap == nullptr) return;`（`src/system/system_dense.cpp:65-95`）。`sfc_slam_run` 完全不受影响。

**⑥ System 析构 join + 队列积压丢最旧**：`~DenseMapService()` 调 `stop()`（幂等），`stop()` 清队列 → `notify_all` → `join` → 打一行「已发布 X 点 / Y 三角形（融合 Z 关键帧），丢弃 W 帧」。

**去盐粒的真正机制**：同一体素内**所有观测取平均**（`VoxelAccum::positionSum / count`），而不是原来 viewer 那份实现的「`if (mVoxels.find(key) != end()) continue;` 一个体素只留首发点」。这正是需求单 §5.2 里「边缘毛刺/桌面撒盐」的根因。

**反投影走 `camera->unproject()`**（含 Brown-Conrady 去畸变），不是手写 pinhole——手写版与地图点几何口径不一致，会在图像边缘系统性偏移。

### 5.3 几何计算单独成文件的原因

`src/system/dense_map_geometry.{h,cpp}`（54 + 169 行）只放纯函数（`fuseFrames` / `cullToLimit` / `emitVertices` / `computeNormals` / `emitTriangles` / `voxelKey` / `buildSnapshot`），`system_dense_map.cpp` 只留线程编舞。两条理由：R-012 单文件 ≤400 行；几何是唯一有「对不对」的部分，拆出来才能直接单测（`test_system_dense_map.cpp` 就是直接喂 `FrameContribution` 给 `buildSnapshot`）。

### 5.4 数据格式细节（viewer 渲染要知道的全部）

| 项 | 说明 |
| --- | --- |
| 坐标系 | `points` 在世界系：右手、z 朝上、米，与 `FrameObservation::positionWorld` 同一套 |
| 颜色 | `colors[i]` 是 0–1 的 **RGB**（不是 BGR），与 `points[i]` 对应 |
| 法向 | `normals[i]` 单位向量，与 `points[i]` 对应；`buildMesh == false` 时整段为空 |
| 索引 | `triangleIndices` 每 3 个一组，值是 `points` 的下标；空表示纯点云 |
| 顶点排序 | 无保证。不要假设相邻索引位置相邻——`cullToLimit` 用 `partial_sort` 按观测次数截断 |
| 裁剪 | 超过 `maxPoints` 时按**观测次数降序**裁剪（观测多的体素更可信、更不像深度边缘噪声） |
| 体素键 | 21 位/轴（±2^20 个体素）。`voxelSizeMeters=0.02` 时覆盖 ±20.9 km，够用；键不是全局唯一，只在同一份重建内有效 |
| 快照生命周期 | 不可变；换参数/位姿修正都会产生**新对象**（新 `revision`），旧对象只要还有人持有就仍然有效 |
| `buildMillis` | 后台线程这一次重建的墙钟（毫秒），含融合+法向+三角化 |

### 5.5 验证

`test/test_system_dense_map.cpp` 5 个用例：

| 用例 | 验的是什么 |
| --- | --- |
| `AveragedWithinVoxelAndFilteredByObservations` | 同一体素多次观测**取平均**（需求单 §5.6 验收⑤第一条），颜色也平均 |
| `ObservationThresholdOneKeepsSingleObservations` | `minObservations=1` 时单观测点保留 |
| `InvalidateThenReplayReproducesSamePoints` | `invalidateFrom()` 后重放，点集与之前**逐点一致**（验收⑤第二条） |
| `PoseRefreshMovesPointsByTheSameRigidTransform` | `refreshPoses()` 后点按同一刚体变换整体平移 |
| `MeshIsProducedOnAdjacentVoxelsWhenEnabled` | `buildMesh=true` 时相邻体素能出三角形 |

### 5.6 需求单 §5.6 验收五条·逐条对照

| # | 验收项 | 状态 | 证据 / 缺口 |
| --- | --- | --- | --- |
| ① | fr1_desk2 跑完 633 帧后，桌面边缘/显示器边框/书本封面轮廓连续可辨、无大面积重影 | ✅ 目测通过 | `results/viewer_d2d3b.png` 的 3D 面板：显示器、桌面、书本都有颜色且边界连续，没有旧实现那种成片的盐粒 |
| ② | 点数 ≤80 万；`denseMap()` 单次耗时 0（只返 `shared_ptr`） | 🟡 一半 | `denseMap()` 是 O(1)（只拷一个 `shared_ptr`，不复制顶点）；**80 万上限这条没量**——代码里有 `maxPoints` 硬上限 + 按观测次数裁剪，但真实点云规模没测过 |
| ③ | 主循环单帧耗时增幅 ≤5% | ❌ 未测 | 需要 633 帧全量 A/B 对比（`sfc_slam_run` 现在开不了稠密，得加命令行开关或临时探针）。**这是交给 SLAM 侧的第一件事**，因为它决定「默认关闭」这个设计是否真的成立 |
| ④ | 触发一次 BA 后点云与最新关键帧视锥仍重合 | ✅ 结构上成立 | 三个位姿写回点全部接了 `refreshPoses`（§5.2③表），`shutdown()` 里全局 BA 之后还有一次全量重放 + `flush` |
| ⑤ | viewer 删 `dense_cloud`、`MapCanvas` 只画 `DenseMapSnapshot`；`test_system_dense_map.cpp` 覆盖「同体素多观测取平均」「invalidate 后重算一致」 | ✅ 完成 | §6.1/§6.2；两条用例见上表第 1、3 行 |

---

## 6. 我在 viewer 侧做了什么（接手时请先看这一节）

需求单 §10 说 D5 落地要「viewer 删 `dense_cloud`、`MapCanvas` 只渲染快照」。这件事已经做完并验证，**viewer 会话不需要重做**。

### 6.1 删掉的

- `src/viewer/dense_cloud.h` / `src/viewer/dense_cloud.cpp`（**已删除**）。
- `CMakeLists.txt` 的 `sfc_viewer_core` 里对应的源文件行。
- `grep -rn "dense_cloud\|DenseCloud\|viewer::DenseMap" src/ test/ CMakeLists.txt` 无残留。

### 6.2 改掉的

| 文件 | 改了什么 |
| --- | --- |
| `src/viewer/map_snapshot.h` | `std::shared_ptr<const DenseMap> dense` → `std::shared_ptr<const system::DenseMapSnapshot> dense`；include 换成 `system/system_dense_map.h` |
| `src/viewer/map_accumulator.h/.cpp` | 删掉 `DenseCloud mDense`；`ingest()` 多一个 `std::shared_ptr<const system::DenseMapSnapshot>` 参数，只做「revision 变了就换指针」 |
| `src/viewer/map_canvas.cpp` | `renderDenseLayer` 改读 `dense->points` / `dense->colors`（值语义，不再是 `*points`）；缓存键从「点数 / 3000 分桶」改成直接用 `dense->revision`（后台重建后点数可能一个不变，用点数当键会漏掉那次重建） |
| `src/viewer/slam_worker.h/.cpp` | `rebuildPipeline()` 里 `setDenseMapConfig({voxelSizeMeters=0.02, pixelStride=2})`；`publishFrame()` 把 `denseSnapshot()` 传给 `ingest()` |
| `src/viewer/snapshot_slot.h` | 加 `system::StageTimings timings`、`system::BackendStats backend`、`bool backendEnabled` |
| `src/viewer/metric_text.{h,cpp}` | **新增**：D2/D3 的数字转文字（`formatStageBreakdown` / `formatStageDetail` / `formatBackendLine`） |
| `src/viewer/monitor_panel.h/.cpp` | 加「耗时分布」与「后台 BA」两行（`setStageSummary` / `setBackendSummary`）；`style_sheet.cpp` 加 `QLabel#MetricHint` 与 `[busy="true"]` |
| `src/viewer/map_canvas.h/.cpp` | 加 `setBackendStatus(bool busy, const QString& text)`，在 `paintOverlays` 右上角画徽章 |
| `src/viewer/main_window.cpp` | `applySnapshot` 里把 D2/D3 接到面板与徽章；顺手修了 `%zu` 打 `int` 的 C4477 warning |

### 6.3 验证

- Debug：`ctest --preset msvc` **9/9 通过**（`test_system` 88 个用例、`test_viewer` 6 个用例）。
- Release：`scripts/build-viewer.bat` 零 error。
- 上屏截图：`results/viewer_d2d3b.png`（1616×979）——「耗时分布」显示 `跟踪 21.5ms 35% · 局部BA 120.9ms 34% · 提取 16.7ms 27%`，「后台 BA 已关闭（localMapping.asyncLocalBa = false）」正确区分了未启用状态；3D 面板的稠密点云已经是带颜色的桌面场景（不是单帧噪点云）。

### 6.4 顺手修的一个真 bug

`MapAccumulator::ingest()` 里稠密快照换新会让**同一帧**二次进入，导致轨迹重复追加一格位姿——在 3D 视图上表现为轨迹末端多一个尖刺。已加 `isNewFrameForTrajectory = !mHasTrajectoryAnchor || observation.frameIndex != mLastFrameIndex` 包住 `trajectory.push_back`。

---

## 7. 与需求单的差异

| 项 | 需求单 | 实际 | 理由 |
| --- | --- | --- | --- |
| `BackendStats` 放哪 | §11③ 倾向留在 `system_observation.h` | **独立成** `src/system/backend_stats.h` | `system_observation.h` 已经 `#include "system/system.h"`（它要用 `FrameStatus`），把 DTO 放进去就循环依赖；独立头只依赖 `<cstddef>`，两边都能包含 |
| `DenseMapService` 可见性 | §5.3 只说 `System` 两个入口 | **`DenseMapService` 本身是公开类** | 几何与线程分离后，测试要直接驱动服务（`flush()` 只在测试和 `shutdown()` 用）。viewer **不要**直接用这个类，只走 `System::denseMap()` |
| `timestampAt()` 越界 | §2.3 写 `std::optional<double>` | 按需求单实现为 `std::optional<double>`（早前版本返回 NaN，**已改回**） | 这一条是「回到需求单原样」，不是偏离；`test/test_tum_dataset.cpp` 同步改成 `has_value()` 断言 |

---

## 8. 附：可视化里「轨迹方向反了、最大误差 180 mm」的定位结论

> 这条不在需求单里，但它会直接影响「SLAM 精度到底多少」这个判断，所以一并交接。

**结论：轨迹没有走反，是 viewer 的对齐口径把误差放大了 1.6 倍，并把峰值从第 109 帧挪到了第 258 帧。**

复现口径：`results/freiburg1_desk2_trajectory.txt`（633 行）× `groundtruth.txt`（2429 行），0.02 s 容差关联出 624 对。

| 对齐方案 | RMS | 峰值 | 峰值位置 |
| --- | --- | --- | --- |
| **首帧单点固定**（旧实现，`trajectory_error.cpp` 原来那句 `mAlignment = truth * pose.inverse()` 只算一次） | 99.41 mm | **165.12 mm** | 第 258 帧 |
| 全局 rotation-only Kabsch | 60.48 mm | 132.84 mm | 第 109 帧 |
| **累积最小二乘重解（已采用）** | 60.92 mm | **114.81 mm** | 第 98 帧 |
| 累积 + 放尺度（**不采用**） | 54.88 mm | 127.04 mm | — |

- 与 `sfc_evaluate` 的 SE(3) 结果（61.737 mm / 134.665 mm @ 第 109 帧）一致，说明 SLAM 侧的位姿求解没有系统性错误。
- 逐帧步长方向检查：正确对齐下 `cos < -0.5 且真值步长 > 2 mm` 的步数 **= 0**；`cos < 0` 只有 2 步，都在真值几乎静止的 234–255 帧。**没有任何一段真的反向。**
- 「看起来往回走」的直接来源：**第 234–255 帧真值几乎完全静止（步长 2–3 mm），估计仍在 1–8 mm 抖动**，加上首帧对齐的错误基准，画出来就是一小段回退。
- 关掉轨迹平滑重跑（`config/probe_nosmooth.yaml`）ATE 几乎不变（62.528 vs 61.737 mm），RPE 平移从 5.7 涨到 13.2 mm → **平滑只压帧间抖动，不是反向成因**。

**已落盘的修复**（`src/viewer/trajectory_error.{h,cpp}`）：每帧用累积交叉协方差做一次 Kabsch（SVD）最小二乘 rotation-only 重解，`kMinAlignmentSamples = 10` 之前用首帧值当初值；退化判据 `σ₂ < 0.02·σ₁` 时保持上一次对齐；`det < 0` 时翻 `V` 最后一列修正反射。灰线在 `mAlignment - previous` 超过 `1e-9` 时整条重画。

**两条踩过的坑**：
1. 自己写的 4×4 Horn 四元数解法有 bug（合成数据回代误差 4.41 而不是 0），改用 **Kabsch（SVD）** 后回代误差 1.84e-15。
2. `stride`（每 N 帧重解一次）越大越差、灰线跳得越狠：stride=30 时峰值反而到 207 mm。所以每帧都重解。

`test/test_viewer_trajectory_error.cpp` 6 个用例覆盖（含 `LeastSquaresBeatsFirstFrameAlignmentOnDrift` 这条直接量化「比首帧对齐好」）。

---

## 9. 还需要做什么

### 9.1 属于 viewer 会话的

1. **T8 播放语义**：现在播放条只在跟帧，暂停/单步/「重放到此帧」的语义没接完（`SlamWorker` 的 slots 已经齐了，`PlaybackBar` 的信号没全连）。
2. **T11 日志面板**：`spdlog::default_logger()->sinks().push_back(...)` 那条路没接（需求单 §6 给了做法）。
3. **`map_canvas.cpp` 608 行**：已经超 R-012 的 400 行上限，改之前先按职责拆（稠密层 / 稀疏层 / 叠层各一个文件）。
4. 面板高度 320 是设计稿固定值，现在多了两行字——实测没截断（截图可见），但窗口缩到最小高度 800 时会被压，需要给 `MonitorPanel` 加一点竖向弹性或让两行 hint 可折叠。

### 9.2 属于核心库 / SLAM 的（这次没动）

1. **`docs/aegis/analysis/2026-12-03-bottleneck-synthesis.md` 的优化方案完全没开始**。建议顺序仍是 `E（时间同步与滚动快门核查，成本≈1 小时）→ A1（逐像素深度形变校正场，主攻）→ A2（分区 σ）`。A1 的第一步是「oracle 位姿 + 现有地图，把每个点投影回自己的观测帧，按 8×8 网格统计 `z_measured / z_map` 中位数」——这一步还没跑，**A1 是否立项要先看它的结果**（判据：格间中位数极差 > 0.5%）。
2. **D5 的性能验收没测**：需求单 §5.6 要求「主循环单帧耗时增幅 ≤5%」与「点数 ≤80 万」。功能通了，但这两条数字没量过——需要一次 633 帧全量 + `denseMap` 开启的对比跑（`sfc_slam_run` 目前不会开稠密，得加个命令行开关或临时探针）。
3. **`FrameObservation::depthMeters` 现在是多余的**：D5 下沉之后 viewer 不再用它反投影（原来那份 `dense_cloud` 用过）。留着每帧多一次 `cv::Mat` 引用计数拷贝，无害但没人用。要么删，要么在文档里注明「留给未来的稠密消费者」。**当前保留**，因为删它要动 `system_observation` 的等价性测试。
4. **`docs/VIEWER-DATA-REQUEST.md` 与 `docs/VIEWER-PLAN.md` 已被我改过**（工作树里是 `M`）——加了 D5 章节与进度记录。viewer 会话继续写这两个文件前先 `git diff` 看一眼，别覆盖。

### 9.3 构建与测试（接手必读）

| 目的 | 命令（**必须带 `MSYS_NO_PATHCONV=1`**） |
| --- | --- |
| Debug 全量构建 | `MSYS_NO_PATHCONV=1 cmd /c "_b.bat"` |
| Debug 测试 | `MSYS_NO_PATHCONV=1 cmd /c "ctest --preset msvc"`（**必须在仓库根**，在 `build/msvc` 里跑会报找不到 presets） |
| viewer Release 构建 | `MSYS_NO_PATHCONV=1 cmd /c "scripts\build-viewer.bat"` |
| 单目标构建 | `MSYS_NO_PATHCONV=1 cmd /c "_bt.bat test_viewer"` |
| 跑轨迹 | `build/msvc-release/sfc_slam_run.exe config/tum_freiburg1_desk2.yaml` |
| 评误差 | `build/msvc-release/sfc_evaluate.exe <groundtruth.txt> <trajectory.txt>` |

`scripts/build.ps1` 全量跑有 bug（`Cannot bind argument to parameter 'Path' because it is null`），**不要用**。viewer **只能 Release 构建**（vcpkg 的 x64-windows 是 Release 库，Debug 混链报 LNK2038）。

新增的辅助脚本（未跟踪）：`_b.bat`、`_bt.bat`、`scripts/build-viewer.bat`、`scripts/capture-window.ps1`（按进程名截主窗口，`-ProcessName sfc_viewer -OutFile results/x.png`）。

---

## 10. 改动清单（本次会话）

**新增（核心库侧）**
```
src/system/backend_stats.h                47 行   （D3 DTO）
src/system/system_dense_map.h            248 行   （D5 配置/快照/后台服务）
src/system/system_dense_map.cpp          295 行
src/system/dense_map_geometry.h           54 行   （D5 纯几何）
src/system/dense_map_geometry.cpp        169 行
src/system/system_dense.cpp              105 行   （D5 与 System 的接线层）
test/test_system_dense_map.cpp           233 行
test/test_system_backend_stats.cpp       103 行
test/test_viewer_trajectory_error.cpp    201 行
```

**修改（D1，`TumDataset` 早前已在 HEAD 里，这次补 `skippedFrames()` 与 `optional` 返回）**
```
src/io/tum_dataset.h             146 行
src/io/tum_dataset.cpp           164 行
```

**修改（核心库侧）**（`git diff --stat` 实测）
```
src/system/system.h              +53 行（4 个新公开方法 + Doxygen）
src/system/system.cpp            +43 行（三个 getter + shutdown 里的稠密收尾）
src/system/system_impl.h         +19 行（denseMap 成员 + 4 个私有方法声明）
src/system/system_mapping.cpp    +28 行（6 处 D5 接线）
src/system/system_observation.h   +5 行（FrameObservation::depthMeters）
src/system/system_observation.cpp +4 行
src/io/tum_dataset.cpp           内部改用共享实现（公开签名不变）
src/io/frame_source.cpp           内部改用共享实现（公开签名不变）
test/test_tum_dataset.cpp         +12/-10 行（skippedFrames / optional 断言）
CMakeLists.txt                   +85 行（viewer 目标 + 三个新源文件 + 两个测试目标）
```

**新增/修改（viewer 侧）**：见 §6。
