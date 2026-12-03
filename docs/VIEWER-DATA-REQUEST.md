# 可视化前端数据需求申请单

| 项 | 内容 |
| --- | --- |
| 提出方 | viewer 前端（`src/viewer/`，任务拆分见 `docs/VIEWER-PLAN.md`） |
| 接收方 | SFC-SLAM_v2 核心库（`src/{system,tracking,map,io,mapping,optimization}`） |
| 版本 | v1 · 2026-12-02 |
| 前置 | T1 观测层（`src/system/system_observation.*`）已落在工作树，Debug 全量 ctest 9/9 通过 |
| 本单范围 | 只列**观测层拿不到、必须由核心库开新口子**的数据；已就绪的见 §4，自己补齐的见 §5，评估后决定不申请的见 §6 |

---

## 0. 一句话结论

T1 的 `SystemObserver` 已经把逐帧调试数据送出来了。剩下的缺口分两类：**观测层取不到的状态**（可按帧号随机访问的数据集、分段耗时、后台 BA 状态），和**根本不该由 viewer 产出的东西**（稠密场景重建，见 D5——它需要关键帧位姿被 BA 修正后能回溯重算，viewer 手里没有这个信息）。前三项合计新增 2 个文件 + 4 个公开成员函数 + 1 个 DTO；D5 再新增 2 个文件 + 1 个后台线程。**全部不改动任何现有行为**（D1 的内部重构保持 `TumRgbdSource` 接口与测试不变）。

---

## 1. 结论总表

| 编号 | 要什么 | 优先级 | 申请的公开入口 | 改动范围 | 不做会缺什么 |
| --- | --- | --- | --- | --- | --- |
| **D1** | 可按帧号随机读取的 TUM RGB-D 数据集 | **P0 阻塞** | `io::TumDataset`（新文件 `src/io/tum_dataset.{h,cpp}`） | 新增 2 文件；建议 `TumRgbdSource` 内部改用它（接口不变） | 播放条无法「跳回第 N 帧」、无法显示「第 i / N 帧」；回放缓存只能从头空跑，一次 20–55 s |
| **D2** | 逐帧分段耗时快照 | **P1** | `System::stageTimings()` | 1 个成员函数（值拷贝） | 监控面板只能显示单帧总耗时，答不出「这 42 ms 花在读帧 / 提取 / 跟踪 / BA 哪一段」 |
| **D3** | 后台局部 BA 的运行状态与累计统计 | **P1** | `System::backendBusy()` + `System::backendStats()` | 1 个 DTO + 2 个成员函数 | 3D 视图无法标注「后台 BA 正在写地图，点云可能滞后」，把正常滞后误判成点云抖动/重复点要多花一倍排查时间 |
| **D4** | 关键帧观测数、地图点观测数 | 已解决 | 无（观测层自行补齐） | 只改观测层 | — |
| **D5** | SLAM 侧稠密重建（场景融合），viewer 只渲染 | **P0（最高）** | `System::setDenseMapConfig()` + `System::denseMap()` | 新增 `src/system/system_dense_map.{h,cpp}` + 1 个后台线程 + 1 个 DTO | 3D 面板只能显示单帧反投影攒出来的噪点云：边缘毛刺、BA 后与视锥错位；viewer 侧每帧积分还额外吃掉约 1/3 帧率 |

优先级口径：

- **P0 阻塞**：没有它对应 UI 元素只能做成假的或直接去掉，不是「不够好看」。
- **P1**：没有它功能仍然完整，但调试时少一条因果链（能看到现象，看不到原因）。
- **P2**：锦上添花，v1 明确不做（见 §6.9）。

---

## 2. D1 · `io::TumDataset`：可按帧号随机访问的数据集

### 2.1 用途（对应设计稿哪一块）

- 主界面播放条（`UI示意图.svg` y=812）：「`72 / 633`」「共 633 帧」、进度条位置、上一帧/下一帧。
- 「重放到此帧」（用户已批准接受慢路径）：析构 `System` → 重建 → 空跑到第 N 帧，每一步都要能按帧号取图。
- 回放缓存：缓存里存的是**观测**，图像按需从数据集重取，避免每帧 1.5 MB 常驻。

### 2.2 现状与缺口

`io::FrameSource`（`src/io/frame_source.h:99`）只提供 `next() / isDone() / size() / name()`——**纯前向迭代，没有 seek**。`TumRgbdSource`（`frame_source.h:148`）内部虽然已经有 `mPairs`（`frame_source.h:172`），但它是私有成员，且唯一访问器 `pairs()` 标注了「只用于单测」。

`System::trackNext()` 走的正是这条单向通道：读一帧、处理一帧、丢掉。viewer 需要的「同一帧读两次」「从中间开始读」在这层抽象里表达不出来。

### 2.3 申请的数据格式

```cpp
// src/io/tum_dataset.h
namespace sfc_slam::io {

/**
 * @brief 可按索引随机访问的 TUM RGB-D 数据集。
 *
 * 与 TumRgbdSource 的区别只有一点：没有游标。frameAt(i) 对同一个 i 反复调用
 * 返回等价数据（重新解码），因此 viewer 可以任意跳帧；代价是同一帧读两次要解码两次。
 *
 * 读帧路径必须与 TumRgbdSource 完全一致：深度图按 IMREAD_UNCHANGED 读、
 * 再用 convertDepthToMeters(depthScale, depthMin, depthMax, depthScaleCorrection)
 * 换算，否则 viewer 里看到的深度与 sfc_slam_run 喂给跟踪的不是同一份数据。
 */
class TumDataset {
 public:
  /// 与 TumRgbdSource::open 同参数、同错误口径。
  [[nodiscard]] static std::variant<std::unique_ptr<TumDataset>, FrameSourceErrors> open(
      const TumRgbdSourceConfig& config);

  /// 配对成功的帧数（= 播放条上的「共 N 帧」）。
  [[nodiscard]] std::size_t size() const;

  /**
   * @brief 按索引取一帧。
   * @param index 0 基帧号。
   * @return 该帧；index 越界或图像解码失败返回 std::nullopt。
   * @note 无状态：不加锁、不推进任何游标，可在任意线程调用。
   */
  [[nodiscard]] std::optional<Frame> frameAt(std::size_t index) const;

  /// 第 index 帧的 RGB 时间戳（秒）；越界返回 std::nullopt。供播放条只取时间戳时省一次解码。
  [[nodiscard]] std::optional<double> timestampAt(std::size_t index) const;

  /// 累计解码失败次数（frameAt 返回 nullopt 时自增）。
  [[nodiscard]] std::size_t skippedFrames() const;

  /// 配对结果一览（只读）；viewer 用它显示「哪一帧用哪个文件」。
  [[nodiscard]] const std::vector<FramePair>& pairs() const;
};

}  // namespace sfc_slam::io
```

失败语义沿用现有口径：**单张图读不出来不算致命**（`TumRgbdSource` 注释里的理由：一只坏 PNG 不该让整条轨迹作废），`frameAt` 返回 `nullopt` 并累加 `skippedFrames`；只有 `open()` 阶段才返回 `FrameSourceErrors`。

### 2.4 实现建议（两个方案，请选一个）

**方案 A · 平行实现**
`TumDataset` 复制 `TumRgbdSource::open` 的解析 + `next()` 的读帧逻辑。改动互不影响，但读帧/换算代码存在两份，将来改深度标定口径必然漂移一次。

**方案 B · 抽取（推荐）**
```
TumDataset   负责：解析（rgb.txt/associations）、配对、frameAt(i) 解码、错误收集
TumRgbdSource 退化为游标：mDataset + mIndex，next() = mDataset->frameAt(mIndex++)
```
- `TumRgbdSource::open` / `next` / `isDone` / `size` / `name` / `skippedFrames` / `pairs` 签名全部不变；
- 现有 `test/test_io.cpp` 无需改动即可继续覆盖同一行为，这就是「重构没改语义」的证据；
- `throttle` 逻辑留在 `TumRgbdSource`（它是游标语义，数据集不该睡）。

推荐 B 的理由：这条读帧路径直接决定 633 帧轨迹能否与 `sfc_slam_run` 逐字节一致，两份实现几乎一定会分叉。

### 2.5 代价与风险

| 项 | 评估 |
| --- | --- |
| 新增代码 | 头 ~60 行、实现 ~120 行（大部分是 `TumRgbdSource::open/next` 的搬移） |
| 改动的现有文件 | 方案 B 改 `frame_source.{h,cpp}`（接口零变化） |
| 性能 | 单帧解码 ≈ 6–10 ms（640×480 PNG）。播放 30 fps 时每帧一次解码，和现在 `sfc_slam_run` 的读帧成本同一量级；拖动进度条时的连续跳帧会有可感卡顿 → viewer 侧做「拖动中只取时间戳 + 松手才解码」 |
| 内存 | 常驻只有配对表（633 条 ≈ 40 KB），解出的 `Frame` 由调用方持有 |
| 测试 | 新增 `test/test_tum_dataset.cpp`：越界返回 nullopt、frameAt 幂等（两次读出的 timestamp/尺寸/深度统计一致）、size 与 pairs().size() 一致、坏图跳过计数 |

### 2.6 验收

1. `TumDataset::size()` 对 fr1_desk2 返回 633，与 `TumRgbdSource::size()` 相同；
2. 顺序 `frameAt(0..632)` 拼出的时间戳序列与 `sfc_slam_run` 日志里的帧时间戳逐条相同；
3. `TumRgbdSource` 全量 `test_io` 用例不改一行仍全绿；
4. viewer 用 `TumDataset` 驱动 633 帧，输出轨迹与 `sfc_slam_run` 产物 `diff` 为空。

---

## 3. D2 · `System::stageTimings()`：逐帧分段耗时快照

### 3.1 用途

主界面右上「运行状态与资源监控」卡片：`单帧耗时` 的展开细节——读帧 / 提取 / 线段 / 跟踪 / 融合 / 三角化 / BA / 剔除 / 闭环，各段「均值 ms + 占比」。这正是 `StageTimings` 注释里写的用途（`src/system/stage_timings.h:8-15`：「只报一个总时长，三种原因看起来完全一样」），现在只是没往外交。

### 3.2 现状与缺口

`StageTimings`（`src/system/stage_timings.h:28`）是 `System::Impl::timings` 的成员，**没有任何公共 getter**；`Impl::publishObservation` 里也拿不到（`System::Impl` 是 `system_impl.h` 里的私有结构，viewer 看不到）。目前这份数据只在 `shutdown()` 时由 `logSummary()` 打进日志——运行时不可见。

### 3.3 申请的数据格式

```cpp
// src/system/system.h（公开区，紧邻 framesProcessed() 等计数器）
/**
 * @brief 分段耗时累计值快照（单位毫秒，进程内累计）。
 * @note 按值返回；可在任意线程调用，但只在帧处理之外调用才有意义的一致性。
 *       要「每帧均值」请自行除以 frames。
 */
[[nodiscard]] system::StageTimings stageTimings() const;
```

`StageTimings` 已经定义在 `src/system/stage_timings.h`，**不新增类型**、不暴露 `Impl`、不跨越分层，viewer 只需 `#include "system/stage_timings.h"`（属 R-016 允许的 system/ 公共头范围）。

### 3.4 语义约定（写进注释，避免误读）

- 单位毫秒、**累计**，不是单帧；`io/extract/track` 每帧累加，`fuse/triangulate/ba/cull` 只在插帧时累加 → 两组的日均值不可直接比大小，UI 上按 `totalMillis()` 归一化成占比再画（这也是文档 `stage_timings.h:13-15` 的原话）。
- `frames` / `keyFrames` 随快照一起返回，viewer 用 `frames` 做分母。
- 观测层开启时 `extractMillis` 不变，但 `frameMillis` 会多出装配与回调开销 → 面板要能区分「引擎耗时」与「UI 自身开销」，后者由 viewer 自己测（回调节流后的墙钟差）。

### 3.5 代价

1 个成员函数（3 行）+ 1 个测试断言（`test_system.cpp` 里跑几帧后 `stageTimings().frames > 0` 且 `totalMillis() > 0`）。零风险。

---

## 4. D3 · 后台局部 BA 状态

### 4.1 用途

- 3D 视图右上角小徽章：`后台 BA 计算中` / `写回中`（`AsyncLocalBa::busy()`）。
- 监控面板一行：`局部 BA 提交 / 写回 / 丢弃 / 求解失败 / 累计耗时`。
- 关键用途是**解释 3D 视图里点云的「滞后」**：`applyReady()` 在帧处理最前面写回（`src/system/system_frame.cpp:154`），所以 viewport 里看到的位姿与点云总是「上一份 BA 解写回之后」的状态。没有这个信号，用户看到点云相对于图像偏移时无法判断是 BA 滞后还是匹配错误。

### 4.2 现状与缺口

`mapping::AsyncLocalBa` 已经有 `busy()`（`async_local_ba.h:61`）和 `stats()`（`async_local_ba.h:80`），`AsyncLocalBaStats`（`async_local_ba.h:26`）字段齐全。**`System` 没有转发**，而 `Impl::asyncBa` 是私有成员。

### 4.3 申请的数据格式（注意：不要直接返回 mapping 的类型）

```cpp
// src/system/system_observation.h（与 FrameObservation 同一个调试数据出口）
namespace sfc_slam::system {

/// 后台局部 BA 的运行状态快照。刻意只镜像字段，不暴露 mapping::AsyncLocalBaStats：
/// viewer 不允许 include mapping/ 的头（CODE-RULES R-016）。
struct BackendStats {
  bool busy = false;                 ///< 后台正在算或排着队（不含「已算完待写回」）
  std::size_t submitted = 0;         ///< 成功入队的快照数
  std::size_t droppedWhileBusy = 0;  ///< 排队中被新请求覆盖的次数
  std::size_t applied = 0;           ///< 成功写回地图的解数
  std::size_t discarded = 0;         ///< 被更新解覆盖或写回时已过期的解数
  std::size_t solverFailures = 0;    ///< 求解失败次数
  double totalSolveMillis = 0.0;     ///< 后台线程累计求解耗时（毫秒）
};

}  // namespace sfc_slam::system
```

```cpp
// src/system/system.h（公开区）
/// 后台局部 BA 是否在干活；等价于 Impl::asyncBa->busy()。
[[nodiscard]] bool backendBusy() const;
/// 后台局部 BA 累计统计快照。
[[nodiscard]] system::BackendStats backendStats() const;
```

### 4.4 实现

`backendStats()` 读 `mImpl->asyncBa->stats()`（内部已有锁，返回副本）后逐字段拷进 `BackendStats`；`asyncBa` 为空（异步关闭）时返回默认构造值。5 行，无锁新增、无竞态新增。

### 4.5 验收

`test_system.cpp` 跑 30 帧：`backendStats().submitted >= backendStats().applied`，且 `submitted + droppedWhileBusy >= 1`（fr1_desk2 前 30 帧必然插帧）；`backendBusy()` 在 `shutdown()` 之后不再为真。

---

## 5. D5 · 稠密重建下沉到核心库：viewer 只负责显示

> 这一项是**新增的、并且我建议列为最高优先级**：它直接决定「3D 面板能不能看出场景」。
> 之前把稠密重建放在 viewer 侧做了一版（`src/viewer/dense_cloud.{h,cpp}`，读逐帧深度图直接反投影），
> 实测效果差，原因不是调参能解决的——是位置放错了。

### 5.1 用途（对应设计稿哪一块）

- 主界面右下「实时建图与轨迹」面板：把扫描过的场景（桌面、显示器、书本、墙面）以彩色点云／网格显示出来，而不只是几个稀疏地图点。
- 拖动、旋转、缩放这个 3D 视图时，画面必须是**由最新关键帧位姿重建过的**场景，不是一张攒出来的历史残影。

### 5.2 现状与缺口（为什么 viewer 侧做不好）

现在的做法：`SlamWorker` 每 2 帧取一张 `FrameObservation.depthMeters`，按像素步长 4 反投影到世界系，25 mm 体素只保留**第一次**见到的点。

| 现象 | 原因 | 能不能在 viewer 侧修 |
| --- | --- | --- |
| 边缘毛刺、重影、桌面像撒了盐 | 单帧深度噪声没有被平均；一个体素只留首发点，后面的观测全丢 | 不能。多帧平均需要「每个体素被看过几次、累计深度多少」的账本，viewer 只有单帧流 |
| BA/回环之后点云与关键帧视锥错位 | 点云是用**当时的**位姿烘进去的；位姿被 BA 修正后，viewer 侧无从回溯 | 不能，除非把整个地图留在 viewer 侧重算——那就是把 SLAM 复制一遍 |
| 帧率被吃掉约三分之一 | 每 2 帧积分一次、再加上整份快照复制 | 只能缓解，不能消除 |
| 深度无效区被当成背景 | 需要按关键帧视角裁剪、按邻域中值剔除，viewer 侧缺关键帧覆盖信息 | 不能 |

结论：**稠密重建是 SLAM 的产出，不是渲染的一部分**。它需要「关键帧 + 位姿 + 深度 + 内外参 + 位姿修正事件」这五样同时在手，而它们只在核心库里同时存在。

### 5.3 申请的数据格式

新增 `src/system/system_dense_map.{h,cpp}`，公开两个入口：

```cpp
namespace sfc_slam::system {

struct DenseMapConfig {
  double voxelSizeMeters = 0.02;    ///< 体素边长；20 mm 在桌面场景能保住杯口、键盘键帽
  int pixelStride = 2;              ///< 深度图采样步长
  double minDepthMeters = 0.3;      ///< 近裁剪，避开手/支架
  double maxDepthMeters = 6.0;      ///< 远裁剪，TUM 桌面场景 6 m 足够
  int minObservations = 2;          ///< 同一体素至少被观测几次才输出，噪声主要靠这个压
  std::size_t maxPoints = 800000;   ///< 输出上限，超了按观测数截断
  bool buildMesh = true;            ///< v1 可为 false，只出点云
};

struct DenseMapSnapshot {
  std::uint64_t revision = 0;
  bool hasMesh = false;
  std::vector<Eigen::Vector3f> points;          ///< 世界系，右手系、z 轴朝上
  std::vector<Eigen::Vector3f> colors;          ///< 0–1 RGB，与 points 同序同长
  std::vector<Eigen::Vector3f> normals;         ///< 与 points 同序同长；空表示没有
  std::vector<std::uint32_t> triangleIndices;   ///< 空表示纯点云
  std::size_t integratedKeyFrames = 0;
  double buildMillis = 0.0;
};

}  // namespace sfc_slam::system

// system.h 公开区新增（不改变任何现有行为，默认关闭）
void System::setDenseMapConfig(const DenseMapConfig& config);   ///< 传 {buildMesh=false} 也能用
[[nodiscard]] std::shared_ptr<const DenseMapSnapshot> System::denseMap() const;
```

### 5.4 实现要点（这几条决定了它不会拖慢 SLAM）

1. **独立线程**，与 `mapping::AsyncLocalBa` 同构：SLAM 线程只做「关键帧插入 → 把该关键帧的位姿+深度深拷贝一份塞进队列」，融合与三角化在后台线程跑，`publish()` 一份不可变快照。
2. **只吃关键帧**，不是每一帧。`fr1_desk2` 全程约 60–90 个关键帧，融合总量可控；逐帧融合是纯浪费（帧间差异 < 视差阈值）。
3. **位姿修正要能回溯**：BA/回环改了某关键帧的位姿后，向 worker 投递 `invalidateFrom(keyFrameId)`，从该帧起重放融合。这是 viewer 侧永远做不到的一条。
4. **发布即冻结**：`denseMap()` 返回 `shared_ptr<const DenseMapSnapshot>`，viewer 只读，无锁；`revision` 变了才重画。
5. **默认关闭**：`SFC_BUILD_VIEWER` 之外的行为完全不变，跑批（`sfc_slam_run`）零开销。

### 5.5 代价与风险

- 新增 2 个文件 + 1 个后台线程 + 1 个 DTO；`System` 析构需要 join。
- 内存：80 万点 × (12 B 位置 + 12 B 颜色 + 12 B 法线) ≈ 29 MB 上限，可控。
- 风险：融合线程与 BA 线程同时抢 CPU，需要限制 worker 的并发度（一次融合一张关键帧，队列积压就丢最旧的——显示用的数据允许丢）。
- 若暂不动核心库，viewer 侧可以退化为「每 30 帧取一帧深度、仅在关键帧位姿未变时融合」，能改善毛刺，但**BA 之后仍旧错位**。

### 5.6 验收

1. 跑完 `fr1_desk2` 633 帧，桌面边缘、显示器边框、书本封面轮廓连续可辨，没有大面积重影。
2. 点数 ≤ 80 万；`denseMap()` 单次调用耗时为 0（只返回 shared_ptr）。
3. SLAM 主循环单帧耗时相比关闭该功能时增加 ≤ 5%（融合在独立线程）。
4. 触发一次 BA 之后，点云与最新关键帧视锥仍然重合（不是两套错位的几何）。
5. viewer 侧删除 `src/viewer/dense_cloud.{h,cpp}`，`MapCanvas` 只负责把 `DenseMapSnapshot` 画出来；`test_system_dense_map.cpp` 覆盖「同一体素多次观测取平均」「invalidate 后重算一致」两条。

---

## 6. 已就绪的数据（T1 已交付，**不需要再申请**）

以下字段 viewer 直接从 `FrameObservation` / `TrackResult::inlierMask` 拿，无需核心库再动。

| UI 元素 | 数据来源 | 字段 |
| --- | --- | --- |
| 视频画面 | viewer 自读（D1） | `Frame.color` |
| `Cam0: 640x480 @ 30Hz` | `FrameObservation.imageWidth/imageHeight` + `timestamp` 差分 | — |
| 特征点叠加 | `FrameObservation.features` | `u/v`、`mapPointId`、`isInlier` |
| 匹配线 | 同上 | `referenceU/referenceV`（未匹配为 NaN）、`hasMatch` |
| 关键帧标记 | `FrameObservation.newKeyFrames` | `id`、`poseWorldToCamera` |
| 3D 点云 | `FrameObservation.newMapPoints` | `id`、`positionWorld` |
| 当前位姿 / 视锥 | `FrameObservation.poseWorldToCamera`、`hasPose` | — |
| 跟踪状态徽章 | `FrameObservation.status` + `message` | `kTracked/kKeyFrameInserted/kTrackFailed/kLost/…` |
| 已重定位 | `FrameObservation.relocalizing` | — |
| 提取特征点 / 3D 地图点 / 有效内点 | `detectedFeatures / mapPointsTotal / inlierCount` | — |
| 单帧耗时 | `frameMillis` | — |
| 播放条进度 | `frameIndex` + D1 的 `size()` | — |
| 参考（GT）轨迹 | `io::parseTrajectoryFile`（`src/io/trajectory_writer.h:83`） | TUM 八列 |
| 引擎日志 | `spdlog::default_logger()->sinks().push_back(...)` | — |

---

## 7. 观测层自行补齐（不改他人模块，**不需要你动手**）

| 项 | 现状 | 我的做法 |
| --- | --- | --- |
| 关键帧观测数 | `map::KeyFrame::observationCount()` 已存在（`src/map/key_frame.h:77`） | `KeyFrameObservation` 加 `std::size_t observationCount`，在 `fillMapDelta` 里填。3D 视图用它决定关键帧图元大小 |
| 地图点观测数 / 来源 | `MapPoint::observationCount()`（`src/map/map_point.h:100`）、`depthObservationCount()`（:97）、`isBad()`（:115）、`source()`（:121） | `MapPointObservation` 加 `observationCount` 与 `source`（深度直建/三角化），3D 视图按观测数调点大小、按来源调不透明度 |
| 观测/匹配线的耗时占比 | 已有 `frameMillis` | viewer 侧用墙钟差分算「UI 自身开销」并单列，不混进引擎数字 |

这三项都在 `system_observation.cpp` 内部完成，`#include "map/..."` 属于 system 层允许的范围，不触碰 map 的接口。

---

## 8. 评估后**不申请**的东西（附理由，避免重复提）

1. **`Map` 的增量视图**（`keyFrames()/mapPoints()` 每帧整表复制）。
   实测：3 万地图点时每帧约 0.5–1 ms，占 33 ms 帧预算的 3%。改 `Map` 接口（加 since 版本、维护有序索引）动的是全仓库最热的无锁结构，风险远大于收益。**超过 5 ms/帧再议**。
2. **从核心库取图像/深度**。viewer 自己读（D1），核心库不必为 UI 变成图片服务器。
3. **CPU / 内存占用**。Win32 `GetProcessTimes` + `GetProcessMemoryInfo`（`psapi`）即可，且口径是「整个进程」，比库内计数更贴近用户感知。
4. **GT 参考轨迹**。`io::parseTrajectoryFile` 已够用。
5. **参数热改**。`io::Settings` 是值对象无 setter，v1 明确只读（`docs/VIEWER-PLAN.md` 已把 T9 参数对话框移出 v1）。
6. **回滚 SLAM 状态**。不申请——用「重建 System + 空跑到第 N 帧」替代，用户已确认接受 20–55 s 等待。
7. **深度图可视化**。设计稿没有深度视图，v1 不做。
8. **地图点颜色**。设计稿 3D 视图是单色点云（`#A8D8B9`），不需要像素颜色。
9. **闭环事件 / 位姿图结构**。P2，v1 状态栏只显示「已闭环 N 次」也不会做，见 §8.3。

---

## 9. 已知数据限制（申请也解决不了的，必须让 UI 说清楚）

1. **重定位帧没有逐条对应**：`src/tracking/tracking_session.cpp:86` 的 `toTrackResult` 只填 pose/inlierCount 等汇总，不填 `correspondences` → `inlierMask` 与匹配线在重定位那一帧为空。UI 表现：重定位帧只显示「已重定位 → 关键帧 #id」徽章，不画点与线。这是如实呈现，不是 bug。
2. **匹配线的参考端是投影算出来的，不是真实特征像素**：`referenceU/referenceV` = `referenceKeyFrame->pose().inverse()` 把地图点投到参考帧、再 `camera->project`。与「参考帧里那个特征点实际在哪」有 1–2 px 差异，且被遮挡/出界的点 `project` 返回 `nullopt` 时该线不画。结论：匹配线是**几何一致性**的可视化，不能当特征对应真值用来判特征提取质量。
3. **位姿来源是 `TrackResult::pose`**，即 motion-only BA / 线精化之后的值；不是 `applyReady()` 之后又变的位姿（`applyReady` 在下一帧开头才写回）。所以「当前位姿」永远是本帧跟踪输出，与下一帧看到的 3D 视图可能差一次 BA。
4. **`inlierCount` 与 `inlierMask` 的口径是「最终位姿下的重投影内点」**（`src/tracking/tracker.cpp:363` 处与 mask 同源），不是 RANSAC 当时的内点。这个口径与 `stage_timings`/日志里报的数字一致，可放心对照。
5. **像素坐标口径**：连续坐标，整数即像素中心，与 `cv::KeyPoint::pt` 相同（`src/features/orb_extractor.cpp:219`）。UI 画点时不再 ±0.5。
6. **位姿与坐标单位**：`utils::Mat4` 为 `T_world_camera`（米，最后一行 `0 0 0 1`）；`MapPointObservation::positionWorld` 用 `Eigen::Vector3f` 存（相对精度 1e-7，10 m 场景下 ≈ 1 µm，对显示无损），需要 double 的场合（后续导出）另行转换。
7. **观测只在 `setObserver` 之后采集**：无观察者时整段跳过，所以「开着 UI 跑」的耗时不能代表 `sfc_slam_run`。

---

## 10. 落地顺序与阻塞关系

```
D5 (P0) ──► 核心库 DenseMapService ──► viewer 删掉 dense_cloud、MapCanvas 只渲染
D1 (P0) ──► T3 TumDataset 接入 ──► T5 SlamWorker 命令队列 ──► T8 播放语义
D2 (P1) ─────────────────────────► T6 监控面板（分段耗时区）
D3 (P1) ─────────────────────────► T6 监控面板（BA 状态行）+ T7 3D 视图徽章
```

- **D5 决定 3D 面板的可信度**：现在 viewer 侧那版已经能出图（`src/viewer/dense_cloud.cpp`），但它是「单帧反投影 + 体素去重」，毛刺和 BA 错位是结构性的，调参调不掉。
- **D1 决定播放功能**：T3 无法开工。
- D2/D3 只是 T6/T7 的字段，可以在 T5 联调时顺手补；不阻塞 T4（空壳窗口）。
- 三项都不影响 T1 收尾（T1 = 观测层 + mask + 回归验证）。

**我这边能立刻做的**：三个补丁我都已经写成可直接合入的形状（含 `test_tum_dataset.cpp` / `test_system.cpp` 断言），你点头即提交，不点头我就用 viewer 侧的临时替代方案（D1 退化为「从头空跑」、D2/D3 退化为「只显示总耗时」，功能降级但能跑）。

---

## 11. 需要你回答的四个问题

1. **D1 选方案 A 还是 B**？B 会动 `src/io/frame_source.{h,cpp}` 的内部实现（公开签名与测试不变），我倾向 B。
2. **D2/D3 是否接受加在 `system.h` 公开区**？如果核心库希望保持 `System` 的公开面不再长大，可以改成把 `stageTimings()`/`backendStats()` 塞进 `FrameObservation`（每帧随观测一起送，零新增 API，但每个观测多 11 个字段 ≈ 88 B）。
3. **`BackendStats` 放 `src/system/system_observation.h` 是否可以**？还是希望独立成 `src/system/system_status.h`。我倾向留在 `system_observation.h`：它已经是「调试数据出口」这一件事的唯一归属，多开一个头会让「谁是调试数据契约」变模糊。
4. **D5 是否现在就做**？我的建议是做成「独立后台线程 + 只融合关键帧 + 位姿修正可回溯」，默认关闭、不改变跑批行为。如果核心库近期不接受新线程，我就退回 viewer 侧的折中版（每 30 帧融合、接受 BA 后错位），并在 UI 上明确标注「3D 画面可能滞后于当前位姿」。
