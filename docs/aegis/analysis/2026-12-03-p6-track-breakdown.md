# P6 / F3：track 内部构成与关键点网格索引

日期：2026-12-03
对应计划：`docs/aegis/plans/2026-12-03-depth-deformation-and-throughput.md` §P6
前置：F1（io 预读）已完成，见 `docs/aegis/analysis/2026-12-03-p6-throughput-io-and-orb.md`

## 1 先量再改：track 的 23.7 ms 花在哪

原计划把 track 当成一个黑盒（26 ms），直接决定「按 query 分块并行 match」。
但跟踪实际走的是 `src/tracking/projection_match.cpp` 的**半径匹配**，不是
`features::FeatureMatcher::match`（全图 NNDR），所以那条任务本来就指错了对象。
先加子段计时，再决定改什么。

新增的诊断量（全部只在 `--timing` 汇总里出现，不参与任何算法判断，R-035）：

| 位置 | 量 |
| --- | --- |
| `src/tracking/tracker.h` | `struct TrackBreakdown { mapMillis, matchMillis, solveMillis, refineMillis }`，挂在 `TrackResult::timings` |
| `src/tracking/matching.h` | `MatchingResult::timingMapMillis`（`collectCandidateMapPoints` 的耗时） |
| `src/system/stage_timings.h` | `trackMapMillis/trackMatchMillis/trackSolveMillis/trackRefineMillis` 与 `logTrackBreakdown()` |

`map` 段整体落在 `match` 区间内，所以累加时必须扣掉：
`matchMillis = (matchEnd - matchStart) - mapMillis`。

实测（fr2_desk，2940 帧，改代码前）：

| 子段 | 合计 | 每帧 | 占 track |
| --- | --- | --- | --- |
| `track.map` | 7.5 s | 2.558 ms | 11.6% |
| `track.match` | 48.6 s | **21.455 ms** | **90.3%** |
| `track.solve` | 3.0 s | 1.010 ms | 4.3% |
| `track.refine` | 3.7 s | 1.259 ms | 5.3% |
| 合计 | — | 23.7 ms | 99.8% |

结论：**匹配占 90%**，其中 `findRadiusMatch` 对每个候选地图点线性扫全部约 1000 个
关键点——每帧约 10⁶ 次「平方距离 + 比半径」，而 20 px 半径内平均只有 4 个特征命中。
`cv::norm(NORM_HAMMING)` 只在内点分支调用，不是瓶颈。

## 2 改法：均匀网格索引

新增 `src/tracking/keypoint_grid.h/.cpp`：每帧建一次 `KeypointGrid`，
`collect(center, radius, out)` 只遍历覆盖的 3×3 格，把候选从 1000 缩到十余个。

设计要点（都写在头文件注释里，改之前先读）：

1. **不改变匹配结果**。查询顺序与线性扫描不同，所以最近邻比较写成显式
   (距离, 下标) 字典序：`distance < best || (distance == best && index < bestIndex)`。
   这是线性扫描（按下标升序）在等距候选上的既有行为。
   次近邻只记距离值，本来与顺序无关。
2. **网格范围取关键点自身包围盒**，因为跟踪层拿不到图像尺寸；查询点落在图外时
   用 `columnOf/rowOf` 夹紧，不会越界。
3. **cell 里存下标不存点**，像素与层号只有一个权威副本。
4. 查询缓冲用 `thread_local std::vector`，因为 `Tracker::track` 声明可并发调用。

等价性由 `test/test_tracking_keypoint_grid.cpp` 固定（5 个用例）：约 8000 个随机
查询点 × 金字塔 0/1/2 层，逐条比对 `index/bestDistance/secondDistance` 与线性扫描
完全一致；另有等距取值、空输入、非法 cellSize、图外查询四个边界用例。

## 3 验收：轨迹逐字节一致 + 速度

口径：`SFC_BENCH_TEMPLATE` 逐序列（fr2 用 `config/tum_freiburg2_desk.yaml`）。

| 指标 | 基线（F1 后） | F3 后 | 变化 |
| --- | --- | --- | --- |
| fr2_desk ATE | 0.029484 m | **0.029484 m** | 逐位一致 |
| fr2_desk RPE 平移 | 0.002037 m | **0.002037 m** | 逐位一致 |
| fr2_desk RPE 旋转 | 0.308782° | **0.308782°** | 逐位一致 |
| fr2_desk 墙钟 | 229 s | **197 s** | −14% |
| fr1_desk2 ATE | 0.061737 m | **0.061737 m** | 逐位一致 |
| fr1_desk2 墙钟 | 40 s | **34 s** | −15% |

分段（fr2_desk，2940 帧）：

| 阶段 | F1 后 | F3 后 |
| --- | --- | --- |
| io | 0.011 ms | 0.011 ms |
| extract | 18.6 ms | **18.070 ms** |
| track | 24.8 ms | **16.081 ms** |
| ├ map | — | 2.005 ms |
| ├ match | 21.455 ms | **11.809 ms** |
| ├ solve | 1.010 ms | 0.993 ms |
| └ refine | 1.259 ms | 1.233 ms |
| 前端合计 | 43.4 ms | **34.16 ms（29.3 fps）** |
| 墙钟/帧 | 77.9 ms | **67.0 ms（14.9 fps）** |

前端从 66.8（原始）→ 43.4（F1）→ **34.16 ms**，距 30 fps 的 33 ms 门槛只差 1 ms。

## 4 失败长相

- **ATE 变了**：说明最近邻在等距候选上选了别的点。先查 §2 的字典序比较是否被
  简化成 `distance < best`，再查网格查询是否漏格（`collect` 的方框半宽是否
  `ceil(radius/cellSize)`）。
- **匹配数变少、内点掉**：`cellSize` 用了比 `searchRadiusPixels` 更小的值，
  查询只覆盖 1 格而实际邻居在相邻格。
- **只慢不快**：`thread_local` 缓冲没命中（每帧新线程），或 `collect` 在
  cell 内遍历了整张表（cell 表建反了）。

## 5 环境坑：`sfc_tracking.lib` 归档缺成员导致 LNK2019

本地 `build/msvc-release` 曾被杀掉的构建污染：`sfc_tracking.lib` 归档里
**没有 `keypoint_grid.cpp.obj` 成员**（`lib /list` 列得出名字，`dumpbin /symbols`
看不到定义，且归档比手工重建小 158 KB ≈ 该 obj 大小），于是链 `sfc_slam_run` 时
`matching.cpp.obj / projection_match.cpp.obj` 的 KeypointGrid 引用报 LNK2019。

排除过的可能：换输出名、换库名、绝对路径引用、`dumpbin /linkermember` 查索引——
都无效；而同一归档链 `test_tracking` 却成功。最终可行的做法是**把
`keypoint_grid.cpp.obj` 直接写进链接命令行**（不经过归档），一次链通。

处置：这类归档损坏属本地构建产物问题，不进代码；遇到同样报错时
`rm -rf build/msvc-release/CMakeFiles/<target>.dir` 并重建归档，
仍不行就在链接命令里显式带该 obj。

## 6 F4：闭环匹配里的 Hamming —— 意外的大头（19.760 → 0.861 ms/帧）

F3 之后 loop 成了最大单项。先数它的调用次数（debug 日志里的候选行）：fr2_desk 共
236 次关键帧检索，其中 220 次 3 个候选、1 次 2 个、1 次 1 个、14 次 0 个
⇒ 每次检索约 281 ms，摊到每帧 19.76 ms。

`LoopDetector::verifyCandidate` 的第一步是 `ratioMatches`：候选帧 1000 个描述子 ×
当前帧 1000 个描述子，逐个算 Hamming 距离。原实现是
`static_cast<int>(cv::norm(left, right, cv::NORM_HAMMING))`——**每对描述子调一次
OpenCV**，每次都要构造两个 Mat 头、做元素类型分派，实测约 70 ns/对，
10⁶ 对就是 70 ms/候选，三个候选正好吃掉那 281 ms 的绝大部分。

改法（`src/mapping/loop_detector.cpp`，纯整数运算，位对位等价）：

```cpp
int hammingDistance(const unsigned char* left, const unsigned char* right, int byteCount) {
  // 按 64 位字 std::popcount(a ^ b)，尾部按字节；与 cv::norm(NORM_HAMMING) 结果相同
}
```

调用侧把行指针提到循环外（`candidateDescriptors.ptr<unsigned char>(row)`），
不再为每一对构造 `cv::Mat`。

结果（fr2_desk，2940 帧）：

| 指标 | F3 后 | F4 后 |
| --- | --- | --- |
| loop | 19.760 ms/帧 | **0.861 ms/帧** |
| 分段合计 | 189.7 s | **139.5 s** |
| 墙钟 | 197 s | **147 s（50.0 ms/帧，20.0 fps）** |
| ATE / RPE 平移 / RPE 旋转 | 0.029484 / 0.002037 / 0.308782° | **完全相同** |
| fr1_desk2 墙钟 | 34 s | **31 s**（ATE 0.061737 不变） |

这是本轮最大的一次单项收益，而且**完全没有改变任何数值**——说明原实现是纯粹的
调用开销，不是算法代价。

教训：`cv::norm` / `cv::Mat::row` 这类「一行代码」的 OpenCV 调用出现在 O(10⁶) 的
内层循环里时代价极大。凡是每帧百万量级的比较，先用整数/指针写内层再谈并行。

## 7 下一步

`loop` 已降到 0.861 ms/帧，不再是问题。现在的三大块：**extract 18.391（38.7%）、
track 16.549（34.9%）、ba 9.745（20.6%）**，前端合计 34.9 ms/帧。

- extract：只剩「减少工作量」一条路（`oversampleFactor`、`nFeatures`），是精度换速度，
  必须按 R-040 报邻域分布。
- track.match 仍 12.122 ms/帧（占 track 73%）。候选数是千级，网格查询已把内层压到
  十余次比较，剩下的应是 `projectWorldPoint`（Eigen 投影 + 相机模型）与每候选一次
  `thread_local` 缓冲清空。下一步先量候选总数，再决定是批量化投影还是别的。
- ba 9.745 ms/帧属精度域，不在吞吐范围内动。
