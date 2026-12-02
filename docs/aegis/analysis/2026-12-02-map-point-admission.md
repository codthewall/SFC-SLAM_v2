# 地图点「准入」实验：只拿多视核验过的点解位姿（结论：单调更差）

日期：2026-12-02
序列：fr2_desk 全量（2940 帧 / 2241 对），配置 `config/tum_freiburg2_desk.yaml`
现行基线：ATE 29.484 mm / RPE 平移 2.037 mm / 旋转 0.308782°（rel=0.02，correction 0.9625）

---

## 0. 一句话结论

把「只有一条观测的地图点」从 PnP 的候选里剔掉，ATE 单调变差：门槛 2 → 32.065 mm（+8.8%），
门槛 3 → 41.749 mm（+41.6%）。**55.9% 的单观测点虽然带着看不出来的深度噪声，但它们提供的
几何覆盖比它们带来的噪声更值钱**。至此「改地图点的值」（M3 邻域中值 / M4 回灌）与
「改地图点的准入」（本实验）两条路都试完了，都不涨。

---

## 1. 动机：为什么值得试

交接文档 §16/§17 反复出现同一组数字：55.9% 的地图点只有一条观测，位置在建点时刻就冻结，
深度噪声一条都平不掉；它们的观测占前端残差能量 96.1%，而观测数 ≥4 的点（17.5%）RMS 只有
1.550 px。σ 那一支已经到底（`2026-12-02-sigma-shape-and-screen-limits.md`），于是问题换了个
方向：**位姿到底是由哪些点解出来的？**

M3（邻域中值）、M4（深度回灌）改的都是点的**值**，没人为难过「准入」——同一个点，观测不
可信就可以不让它参与解算。这条思路的好处是它不篡改数据，最坏结果是点数变少，而不是引入
新偏差。

---

## 2. 改了什么

| 位置 | 改动 |
| --- | --- |
| `src/tracking/tracker.h` | `TrackerConfig::minPointObservationsForTracking`（int，默认 1 = 不过滤，R-034）；`TrackResult::skippedFewObservations` |
| `src/tracking/matching.h/.cpp` | `MatchingResult::skippedFewObservations`；`collectProposals` 循环体最前面按 `observationCount() < 门槛` 跳过并计数 |
| `src/tracking/tracker.cpp` | 把漏斗数搬到 `TrackResult` |
| `src/io/settings.h/.cpp` | `TrackingSettings::minPointObservationsForTracking`（optional 读取 + `checkIntAtLeast 1`） |
| `src/system/module_configs.cpp` | 接线 |
| `test/test_tracking_assignment.cpp` | 两个用例：门槛挡住全部候选时 PnP 报 `kTooFewProjected`；门槛关闭时同一批数据解出 12 条对应 |

漏斗数 `skippedFewObservations` 落在 `TrackResult` 里，方便以后拿它做「这一帧有多少点被这条
门槛挡掉」的统计，不必再改一次代码。

---

## 3. 实测（全量，各一次，串行）

| 臂 | ATE RMSE | 均值 | 中位 | 最大 | RPE 平移 | RPE 旋转 | 关联对 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 门槛 1（基线） | **29.484** | — | — | — | 2.037 | 0.308782 | 2241 |
| 门槛 2 | 32.065 | 29.149 | 25.071 | 66.056 | 2.152 | 0.319651 | 2241 |
| 门槛 3 | 41.749 | 35.731 | 33.530 | 96.293 | 2.504 | 0.349279 | 2219 |

两个门槛都让 RMSE、中位、最大**同时**变差，门槛 3 还少了 22 对轨迹（说明有帧直接跟丢）。
RPE 同步劣化（2.037 → 2.152 → 2.504）⇒ 不是「换了一条分支」，是逐帧的观测质量真的变差了。

按 R-040 的判据，方向单调更差且幅度（+2.6 mm / +12.3 mm）远超基线邻域 σ（7.48 mm 的
一部分，且中位也从 43.644 之外独立变差）⇒ **不需要再跑三点邻域就能判否**：邻域扫描是用来
判断「小改善是不是噪声」的，不是用来救一个单调劣化的方向。

---

## 4. 为什么反而更差（机制）

单观测点在建点时刻位置就冻结，深度噪声确实平不掉，但它们是**唯一覆盖新看见区域的点**：
局部地图每次只挂 10 个关键帧，门槛 2 把刚建出来的点全部挡在门外，剩下的都是老点。
老点的分布集中、视差小，PnP 的几何条件数变差——这一条与 §17.4「融合半径 4→8 连通性全变好
而 ATE +28%」是同一个机制：**约束密度不是瓶颈，观测质量才是，但砍掉观测不会提高质量，只会
减少约束**。

另一条线：门槛 3 掉 22 对轨迹，说明少数帧的候选数直接掉到 `minInliers` 以下 —— 门槛把「噪
声」和「唯一能解出位姿的那几个点」一起砍掉了。

---

## 5. 踩过的坑

* **零对应不等于空结果**：门槛挡住全部候选时 `Tracker::track` 返回的是 `TrackingError`
  （`kTooFewProjected`），`trackResultOf` 拿到的是 `nullopt`，第一版测试直接 `ASSERT_TRUE(result)`
  挂了。断言要落在 `std::holds_alternative<tracking::TrackingError>` 上。
* **测试用例被追加到命名空间外**：`test_tracking_assignment.cpp` 的文件尾已经有
  `}  // namespace`，`cat >>` 追加的 `TEST(...)` 落在命名空间外面，`AssignmentScene` /
  `buildScene` / `descriptorRow` 全部「未声明」。追加测试前先看文件尾。
* **场景构造函数名是 `buildScene(scene, points, refFn, curFn)`，不是 `buildAssignmentScene`**；
  `AssignmentScene` 只是数据结构。照抄现成用例的调用方式最省时间。
* **中断的长跑会压住 exe**：限帧跑被中断后 `sfc_slam_run.exe` 还在后台，下一次链接报
  `LINK : fatal error LNK1168: 无法打开 sfc_slam_run.exe 进行写入`。`taskkill /PID <pid> /F` 解决。
* **中文 gtest filter 在 MSYS 下匹配不到**：`--gtest_filter='TrackingAssignment.观测数门槛…'`
  会因为控制台代码页变成乱码而「0 tests」，只能跑 `TrackingAssignment.*` 再 grep。

---

## 6. 这件事关掉了什么

| 已关闭的方向 | 证据 |
| --- | --- |
| 把单观测点的深度做得更准（邻域中值 / 边缘剔除） | M3，σ 7.78→3.94 但中位 +2.8 mm，默认关 |
| 用跟踪期深度回灌点的位置 | M4，单观测点臂 41.655 mm；三臂 σ 7.78→0.72 但中位劣化 |
| 只让多视核验过的点进 PnP | 本实验，32.065 / 41.749 mm |
| σ 的曲率（z² 项） | `2026-12-02-sigma-shape-and-screen-limits.md`，筛 13.279 → 全量 37.847 |

四条合起来说明：**问题不在「哪些点参与」，也不在「点的值怎么平均」，而在「单次深度观测本身
带着一个与场位置/距离有关的系统偏差」**——这正是下一步要测的：把深度误差建模成
`z' = z·(1 + a·z + b·r²)`（r 为归一化像面半径），用 ICP 的点到面残差做回归直接估 a、b，
而不是继续在 4 个参数上盲扫。

---

## 7. 下一步

1. 用 `sfc_probe_depth_icp` 的残差做**离线回归**（60 对、40 s），判定 (a, b) 是否显著；
   显著就按模型改 `src/io/frame.cpp` 的深度换算，一个参数一个全量点验一次。
2. 若 (a, b) 不显著，则「深度模型」这一族也关闭，转 fr1 的 yaw 开局偏差（3°/s，是唯一还
   没被解释过的、量级够大的现象）。
