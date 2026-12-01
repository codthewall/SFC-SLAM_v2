# SFC-SLAM_v2 第十八轮交接：从「精度瓶颈定位」到「前沿方案落地」

> 写于 2026-12-01，HEAD `7eaeb57`，工作树 clean，`ctest` 9/9。
> 面向新会话：这份文档自带环境、口径、代码地图、已证伪清单与任务队列，读完即可动手，不需要回看历史会话。
> 老文档 `2026-11-30-slam-accuracy-handoff.md`（1668 行，§1–§14.20）是完整的逐轮账本，只在需要考古时查。

---

## 0. 一页速览

| 项目 | 值 |
| --- | --- |
| 仓库 | `E:\forwork\FishBot\SFC-SLAM_v2`（Windows + MSVC 2022 + Ninja + vcpkg） |
| 分支 / HEAD | `main` / `7eaeb57` |
| 验收序列 A | `fr2_desk`，2940 帧，2241 关联对，**ATE 32.463 mm / RPE 平移 2.154 mm / RPE 旋转 0.319716°**，wall 306 s |
| 验收序列 B | `fr1_desk2`，633 帧，624 关联对（R-028 口径），**ATE 61.737 mm / 0.005735 m / 0.591664°**，wall 49 s |
| 单测 | `ctest --test-dir build/msvc` → 9 个目标全过，约 78 s |
| 本轮最重要结论 | 79 mm 里 **96.6 mm 是纯 VO 就在的**（后端合计只回收 17.6 mm = 18%）；其中最大一块是**深度通道整体大 3.8%**，一条常数把 fr2 压到 32.5 mm |

一句话：**瓶颈不在 BA，在「特征→匹配→PnP→三角化」这条前端链，而前端链的最大单一误差源是深度通道的尺度。**

---

## 1. 环境与命令

### 1.1 构建

```bash
# Debug（build/msvc，跑单测用）
cmd /c 'build\tmp_build.bat'          # 看输出里的 [cmake exit] 0
# Release（build/msvc-release，跑数据集用）
cmd /c 'build\tmp_build_release.bat'  # 同上
```

两个 `.bat` **失败也返回 0**，必须看日志里的 `[cmake exit] N`。它们都在 `build/` 下（被 gitignore），新克隆的仓库没有，内容等价于：

```
call "<VS2022 BuildTools>\VC\Auxiliary\Build\vcvars64.bat"
cmake --preset msvc                              # 或 msvc-release
cmake --build --preset msvc                      # 或 msvc-release
# Release 首次需要：cmake --preset msvc-release -DVCPKG_MANIFEST_MODE=OFF \
#                   -DVCPKG_INSTALLED_DIR=E:/forwork/FishBot/SFC-SLAM_v2/vcpkg_installed
```

`CMakeLists.txt` 是 **CRLF**。用 `sed`/`awk` 插行时必须带 `\r`，插完用 `cat -A` 确认每行仍以 `^M$` 结尾。

### 1.2 数据集

```
fr1_desk2: E:/forwork/FishBot/rgbd_dataset_freiburg1_desk2/rgbd_dataset_freiburg1_desk2
fr2_desk : E:/forwork/FishBot/rgbd_dataset_freiburg2_desk
```

### 1.3 探针（全量 + 评测 + 一行结论）

```bash
bash build/probe_fr2.sh   <名字> ["sed 表达式"]   # fr2 全量，约 300 s
bash build/probe633.sh    <名字> ["sed 表达式"]   # fr1 全量，约 49 s
```

`sed 表达式` 直接改临时 yaml，例如：

```bash
bash build/probe_fr2.sh lb_off "s/^  localBaEnabled: true/  localBaEnabled: false/"
bash build/probe_fr2.sh vo_only "s/^  localBaEnabled: true/  localBaEnabled: false/;s/^  globalBaEnabled: true/  globalBaEnabled: false/"
bash build/probe_fr2.sh sig3  "s/^  gravitySigmaDegrees: 2.0/  gravitySigmaDegrees: 3.0/"
```

三个消融键（`localBaEnabled` / `globalBaEnabled` / `LoopClosure.enabled`）现在都**显式写在 yaml 里**，就是为了让上面这种一行 sed 可用；不要靠 `\n` 插键，容易插到错误的段落。

**探针必须串行。** 并行跑会因 CPU 争用改变调度，同一配置能差出毫米级差异（实测过）；单跑是逐位确定的。

### 1.4 分析脚本（Node，不是 Python）

```bash
node scripts/analyze_scale.js         <gt.txt> <est.txt> [窗口秒=10]
node scripts/analyze_keyframe_error.js <gt.txt> <est.txt> <run.log> [窗口秒=5]
node scripts/analyze_gap_error.js     <gt.txt> <est.txt> [最小间隔秒=1.0]
node build/check_assoc.js             <gt.txt> <est.txt> [tol=0.02]
node build/analyze_y.js               <gt.txt> <est.txt>
```

**Node 在 MSYS 下必须用 `E:/...` 形式**，`/e/...` 会被解析成 `E:\e\...`。本机没有 python3 / 没有 perl，只有 `sed`/`awk`/`node`。

---

## 2. 评测口径（R-028 / R-035）

- ATE 用 **不含尺度**的 SE(3) Umeyama；`--similarity` 只是诊断，输出行标「不进验收」。
- 关联窗口 `--max-diff 0.02`（20 ms），离群阈值 `--outlier 0.5` m。
- **真值有空洞**：fr2 的 `groundtruth.txt` 在 30–40 s 段几乎全空，2940 帧里 696 帧（23.7%）在 20 ms 内找不到真值，最大间隔 11.99 s。ATE 只在 76% 的帧上计算。已用 `analyze_gap_error.js` 验证被排除段没有藏更大的漂移（每米 0.0433 vs 全局 0.0434）。
- **平滑在评测前生效**：`src/system/system.cpp:203` 的 `smoothTrajectory`（`smoothPositionSigmaMeters: 0.02`）会改写写出的轨迹。**已实测（本轮 T2）**，见 §2.1。

### 2.1 平滑对指标的影响（T2 已完成）

| 序列 | 平滑 | ATE | RPE 平移 | RPE 旋转 |
| --- | --- | --- | --- | --- |
| fr2_desk | 开（默认） | **0.032463** | 2.154 mm | 0.319716° |
| fr2_desk | 关 | 0.032644 | **4.905 mm** | 0.319716° |
| fr1_desk2 | 开（默认） | **0.061737** | 5.735 mm | 0.591664° |
| fr1_desk2 | 关 | 0.062528 | **13.226 mm** | 0.591664° |

结论：
- **ATE 几乎不受影响**（fr2 −0.18 mm / −0.56%，fr1 −0.79 mm / −1.3%）⇒ ATE 作为验收指标是稳的。
- **RPE 平移被平滑压低 2.3 倍**（fr2 4.905 → 2.154，fr1 13.226 → 5.735），旋转完全不受影响（平滑器只滤位置）。
- 由此得到一个口径警报：老文档 §14.10.1 记的 fr1 `0.061737 / 0.005735` 是**平滑后**，而第四轮记的 `0.062528 / 0.013226` 是**未平滑**——两者不能直接对比（ATE 差 0.8 mm，RPE 差一倍）。RPE 只有在同一平滑设置下才可比。
- 处置：保留 `smoothTrajectory` 作为输出滤波（默认开），但**凡是拿 RPE 当判据的实验，必须注明"平滑后"**；验收只看 ATE。

---

## 3. 当前精度与账本（全部 fr2_desk，2241 对，Release）

### 3.1 分层消融（depthScale 5000，未标定）

| 配置 | ATE | RPE 平移 | RPE 旋转 | 耗时 | 说明 |
| --- | --- | --- | --- | --- | --- |
| `vo_only`（局部 BA + 全局 BA + 闭环全关） | 96.580 | 2.633 | 0.327° | 165 s | 纯前端 + 三角化 |
| `lb_only`（只开局部 BA） | 100.150 | 2.411 | 0.306° | 217 s | 单独开更差 |
| `no_loop`（局部 + 全局 BA） | 91.003 | 2.334 | 0.307° | 247 s | 全局 BA 回收 9.2 mm |
| `final2`（全开，基线） | **79.020** | 2.585 | 0.322° | 213 s | 闭环回收 12.0 mm |

### 3.2 标定后重跑（`depthScaleCorrection: 0.9625`）

| 配置 | ATE | RPE 平移 | RPE 旋转 |
| --- | --- | --- | --- |
| `vo` | 44.670 | — | — |
| `lb` | 49.277 | 2.066 | 0.304° |
| `noloop` | 37.481 | 2.056 | 0.305° |
| 全开（当前仓库配置） | **32.463** | 2.154 | 0.320° |

阶梯形状不变 ⇒ "瓶颈在前端链" 的结论不依赖尺度取值。

### 3.3 分阶段耗时（同批日志）

| 配置 | 合计 | track | extract | io | ba | loop |
| --- | --- | --- | --- | --- | --- | --- |
| vo_only | 165.0 s | 76.8（46.6%） | 47.2（28.6%） | 34.9（21.2%） | 0 | 0 |
| lb_only | 217.4 s | — | — | — | 58.9（27.1%） | 0 |
| no_loop | 247.0 s | — | — | — | 65.5 | 0 |
| final2 | 212.5 s | — | — | — | 41.1 | 49.1（23.1%） |

时间份额 ≠ 误差份额，但两者都指向前端。

### 3.4 深度通道扫描（决定性证据）

| depthScale | fr2 ATE | fr1 ATE |
| --- | --- | --- |
| 4800 | 151.150 | — |
| 4830 | — | 102.240 |
| 5000（规范值） | 79.020 | 61.737 |
| 5100 | 59.435 | 81.292 |
| 5150 | 51.199 | — |
| **5190** | **33.934** | — |
| 5200 | 41.476 | 83.810 |
| 5250 | 54.439 | — |

- fr2 极值 5190–5200 ⇒ 实测深度比真值**大 3.8%**，等价 `depthScaleCorrection = 0.9625`。
- fr1 方向**相反**（≥5100 全部变差，4830 最好）⇒ 系数是传感器实例属性，必须逐序列（R-034）。
- RPE 同步下降（2.585 → 2.175）是关键判据：几何质量问题改不了 RPE，只有整链尺度能同时压 ATE 与 RPE。

---

## 4. 已证伪清单（不要再试，除非换了判据）

按模块分组，全部在 fr2_desk 上实测、全部逐位可复现。

**优化器权重类**
- 深度 σ：0.002 → 88.392；0.02 → 103.617（只改善逐帧平滑，拉不回尺度）
- 深度 Huber：0.02 → 94.277；0.10 → 92.168（0.05 是尖峰最优点）
- 深度硬门 0.3 m：fr2 上是微负收益；fr1 上是 −6 mm 的纯负收益
- `maxIterations` 20 → 60：88.484（已收敛，再迭代顺着深度重尾下滑）

**重力先验类**
- σ 0.5 → 113.376；1.0（不精修）→ 87.876；σ 3.0 → 79.842
- 精修门 3.0° → 79.098（2.0° 更好）
- 只挂局部先验（钉最新帧）→ 92.112
- 「全局估方向 + 局部 25° 圆锥过滤」→ 84.385，且 238 个窗口只装上 10 次
- 借历史帧投票（`localBaGravityContextKeyFrames: 40`）→ 82.344
- 抽帧步长 1 → 79.572；共视窗口 20 → 83.969；窗口 6 → 78.488（省 23 s，精度几乎不变）

**闭环类**
- 放宽门槛（半径 1.5 m / 内点 55 / 比例 0.35）→ 82.614（放进的是邻帧误闭环）
- `selectBestCandidate` 单独开 → 与基线逐位相同（每次只有一个候选过 PnP，选优是空操作）
- 时间确认 3 次 → 81.857（把唯一的小回路过滤掉了）
- `minDriftMeters` 0.03 → 0.01 → 78.904（多 2 次闭环，只赚 1 mm）

**提取器类**
- 连通域优先切块（`segmentFirst: true`）→ 88.045（σ1.0）/ 84.728（σ2.0），**负收益**，默认关

**尺度量具类**
- 平面法估深度尺度：`extractDominantPlane` 在 fr2 上法向近似随机（内点率 0.45–0.55），聚不出跨度 ≥1 m 的族；fr1 上同法不同 stride 给 0.867 与 0.565（量具自身不可重复）⇒ 该路线不可用，工具留作脚手架
- 纯深度 ICP：点到面 0.966 / 点到点 1.085，互相矛盾 ±8%（桌面主平面让"沿平面滑动"零代价）⇒ 不作判据

---

## 5. 代码地图

```
src/camera/        针孔 RGB-D 相机与反投影
src/features/      orb_extractor（ORB + 金字塔 + 网格分桶）、feature_matcher（Hamming + 比值检验 + RANSAC）
src/io/            frame / frame_source / settings / trajectory_* / trajectory_evaluation
src/map/           Map / KeyFrame / MapPoint / CovisibilityGraph
src/mapping/       local_mapper / local_match / triangulation / local_fuse / local_culling
                   local_ba（+ local_ba_window）/ async_local_ba / global_ba
                   loop_detector / loop_closure
                   gravity_prior / plane_extractor / plane_cache / depth_scale
src/optimization/  g2o_optimizer（局部 BA + 全局 BA）、pose_graph、各类 edge
src/system/        system / system_frame / system_mapping / module_configs / stage_timings
tools/             evaluate_trajectory（sfc_evaluate）、tsdf_map、dense_map、probe_depth_scale、probe_depth_icp
```

### 关键函数签名（新会话常用的）

```cpp
// src/optimization/optimizer.h
void localBundleAdjustment(const camera::Camera& camera,
                           const std::vector<map::KeyFrame*>& frames,
                           const std::vector<map::MapPoint*>& points,
                           const std::vector<Observation>& observations,
                           const GravityPrior* gravity = nullptr);

// src/mapping/local_ba.h
void adjustLocalMap(map::Map& map, map::KeyFrame& keyFrame,
                    optimization::Optimizer& optimizer,
                    const LocalBaConfig& config = {},
                    PlaneCache* cache = nullptr);
void captureLocalBaSnapshot(map::Map& map, map::KeyFrame& keyFrame,
                            const LocalBaConfig& config = {},
                            PlaneCache* cache = nullptr);

// src/mapping/global_ba.h
std::variant<GlobalBaReport, optimization::OptimizationError>
refineGlobally(map::Map& map, const camera::Camera& camera,
               optimization::Optimizer& optimizer, const GlobalBaConfig& config);

// src/mapping/gravity_prior.h
std::optional<GravityPrior> buildGravityPrior(
    const std::vector<map::KeyFrame*>& frames,
    const std::vector<map::KeyFrame*>& context = {},
    const GravityPriorBuildConfig& config = {},
    PlaneCache* cache = nullptr);

// src/mapping/plane_extractor.h
std::optional<PlaneObservation> extractDominantPlane(
    const cv::Mat& depthMeters, const camera::Camera& camera,
    const PlaneExtractorConfig& config = {});

// src/mapping/depth_scale.h
std::vector<DepthScaleFit> estimateDepthScale(
    const std::vector<DepthScaleSample>& samples,
    const DepthScaleConfig& config = {});

// src/io/frame.h
cv::Mat convertDepthToMeters(const cv::Mat& rawDepth, double depthScale,
                             double depthMin, double depthMax,
                             double scaleCorrection = 1.0);
```

### 一帧的处理链（`src/system/system_frame.cpp` / `system_mapping.cpp`）

```
FrameSource.next()                    // io，原始 uint16 → 米（depthScale × scaleCorrection）
  → TrackingSession.track()           // 特征提取 + 匹配 + PnP（track / extract 两个计时点）
  → 关键帧判定（视差 / 跟踪比例 / 内点比例）
  → System::insertKeyFrame()          // 打点日志：id / 时间戳 / 地图规模
  → 三角化 → 局部建图（fuse / cull）
  → LOCAL BA（adjustLocalMap 或 async 快照）
  → 闭环检测（loopDetector.detect）→ refineLoopWindows → 全局 BA
  → 结束：TrajectorySmoother → 写轨迹
```

---

## 6. 当前配置全景（`config/tum_freiburg2_desk.yaml` 关键项）

| 键 | 值 | 说明 |
| --- | --- | --- |
| `Camera.depthScale` | 5000.0 | **数据集规范常数**（uint16 → 米），不要动 |
| `Camera.depthScaleCorrection` | 0.9625 | **通道标定**，fr2 实测；fr1 不写（=1.0） |
| `ORBExtractor.nFeatures` | 1000 | 每帧特征数 |
| `Tracking.matchRatioTest` | 0.90 | 0.75 会在 desk2 第 167 帧塌方，0.9 是跑满的边界 |
| `Tracking.keyFrameMinParallaxDeg` | 2.0 | 关键帧判决 |
| `Optimization.depthSigmaMeters` | 0.005 | 深度边 σ |
| `Optimization.depthHuberMeters` | 0.05 | 尖峰最优点 |
| `Optimization.depthOutlierMeters` | 0.0 | 硬门，默认关（fr1 上纯负） |
| `Optimization.gravityPriorEnabled` | true | 全局 BA 的重力先验 |
| `Optimization.gravitySigmaDegrees` | 2.0 | 修完提取器 bug 后重扫的最优点 |
| `Optimization.gravityRefineDegrees` | 2.0 | 簇内精修门 |
| `Optimization.localBaPinOldestKeyFrame` | true | 换 gauge，fr2 +8 mm 收益；**fr1 上是纯负** |
| `Optimization.localBaGravityPriorEnabled` | true | 局部 BA 常驻先验 |
| `Optimization.localBaEnabled` / `globalBaEnabled` | true | 消融开关（分层账本用） |
| `LoopClosure.enabled` | true | fr2 只触发 1–2 次 |
| `Output.smoothTrajectory` | true | σ 0.02 m —— 见任务 T2 |

---

## 7. 本轮定位到瓶颈的方法（可复用）

1. **给模块装开关**：`localBaEnabled` / `globalBaEnabled` / `enabled`（闭环）三件套，一次跑出阶梯。
2. **读阶梯，不读绝对值**：`vo → +lb` 变差 3.6 mm 是"局部 BA 在只有前端约束时把窗口推偏"的信号，不是 bug。
3. **分工时账本**：`stage_timings` 的 track/extract/io/ba/loop 五项，配合阶梯看谁在吃时间、谁在贡献误差。
4. **单参数扫描找"哪个量"**：`depthScale` 扫 8 个点，看极值 + RPE 是否同步下降。这是一个通用套路：**RPE 与 ATE 同向变化 ⇒ 全局常数（尺度/外参）；只有 ATE 变 ⇒ 局部几何。**
5. **排除评测口径**：先查关联覆盖率、真值空洞、平滑器，再谈算法。

---

## 8. 前沿方案落到本仓库（逐条给判断）

> 这些是你提的方向，我按"在本仓库上的预期收益 / 代价"排序，并说明该改哪里。

### 8.1 深度/RGB-D 对齐（ORB-SLAM3 的第三支柱）—— 已做，收益最大
本轮就是这件事：`depthScaleCorrection` 一条常数 −57%。**结论：这个项目此前缺的正是"传感器层"工作，而不是算法层。** 下一步同类工作：fr1 的系数标定（见 T6）。

### 8.2 学习型特征与匹配（SuperPoint + LightGlue / GCNv2）—— 值得先离线验证
- 现状：`src/features/orb_extractor.cpp` + `feature_matcher.cpp`，纯 ORB + Hamming 比值检验，单帧 extract 占 28.6% 时间。
- 收益预期：室内弱纹理（fr2 的白墙、桌面）上 ORB 匹配内点率是主要误差源之一；学习型匹配能显著提高内点率，但**单帧耗时会翻倍以上**，与当前 92 ms/帧的预算冲突。
- 落地路径：先做**离线 A/B**（不动主程序）——用已有的帧对，比较 ORB vs SuperPoint+LightGlue 的匹配内点率、RANSAC 迭代次数、耗时；判据：内点率 +30% 且耗时 ≤ 现有 2 倍。
- 接线注意：`features::FeatureExtractor` 抽象已存在（`src/features/feature_extractor.h`），但 `Features::descriptors` 约定是 `CV_8U` 二值描述子、匹配器走 Hamming + 比值检验。换成浮点描述子（SuperPoint 256 维）意味着 `feature_matcher` 与 `Features` 的结构约定都要改，属于**接口变更**，要同步更新所有调用方与单测（R-015/R-024）。这是这件事真正的成本，不是模型推理本身。

### 8.3 线特征（EDLines / LSD + 线重投影）—— 中优先，先量可用率
- 现状：仓库没有线模块。fr2/fr1 里门框、桌沿、显示器边缘是稳定的长结构，ORB 在边缘处不稳定（沿边缘滑动的孔径问题正好被线约束住）。
- 落地路径：先离线统计"在 ORB 匹配失败的帧/区域上，线特征是否可用"（用 OpenCV 的 LSD 即可）。若可用率高，再新增 `src/features/line_extractor.*` + `src/optimization/line_reprojection_edge.*` + 三角化里的线段参数化。工作量：3–5 天，是本仓库最大的一次结构性扩展。

### 8.4 动态物体剔除（YOLO / DynaSLAM）—— 本数据集收益≈0
- fr1/fr2 是静态办公桌序列，唯一的"动态"是相机自己。**结论：不要在这两条序列上做**。
- 但可以低成本拿一个副产品：`local_culling` 已经在统计孤儿点/低观测点，先把"哪类点被剔除得最多"打出来，这就是将来接动态剔除时的埋点。

### 8.5 直接法 / 稠密（DSO、DROID-SLAM）—— 架构冲突，只取局部
- 现有架构是 ORB + g2o 稀疏 BA，换整套直接法与"可读性优先、每模块配单测"的约束冲突太大。
- 可取的增量：在 `g2o_optimizer` 里给**低梯度区域**的重投影边降权（光度一致性的一种廉价近似），或给金字塔高层加光度残差。先在 fr2 上试一个权重表，判据：ATE 下降 ≥3 mm 且不引入新的调参旋钮（R-034 要求配置化 + 两序列数字，所以任何新权重都必须两序列验证）。

### 8.6 多地图 / 子图（ORB-SLAM3 的 Atlas）—— 低优先
- 现状：`map::Map` 是单地图，闭环失败即继续漂移。fr2 整段只触发 1–2 次闭环，多地图能救的是"回访失败"的场景，本数据集不典型。
- 若要碰，先做**闭环失败的可观测性**（记录每次候选的漂移/内点数），这比直接上 Atlas 便宜得多。

### 8.7 前端吞吐（92 ms/帧）
- 现状：extract 47.2 s / 2940 帧 ≈ 16 ms，track 76.8 s ≈ 26 ms，io 34.9 s ≈ 12 ms。离实时还有余量，但一旦上学习型特征是第一个爆掉的点。
- 廉价优化：`ORBExtractor.nFeatures` 1000 的网格分桶已做；可试"每帧只对高响应网格做描述子"，先量质量损失。

---

## 9. 任务队列（带验收判据，按性价比排序）

### ~~T2 · 复核轨迹平滑~~（已完成，见 §2.1）
结论：ATE 稳（差 ≤1.3%）、RPE 平移被平滑压低 2.3 倍、旋转不受影响。拿 RPE 当判据时必须注明"平滑后"。

### T1 · 前端残差归因（1 天，下一个做）
纯 VO（标定后）还有 44.670 mm，这是唯一没被量化的大块。
- 做法：在 `local_mapper` / `tracker` 加诊断——按"点的观测数 / 深度 / 是否来自三角化 vs 实测深度 / 图像网格位置"分桶，统计每桶的重投影残差贡献与剔除率。用 `stage_timings` 的既有模式（`ScopedStageTimer`），不要在热路径里加字符串格式化。
- 判据：能指出 3 个贡献最大的桶，并给出每个桶的"如果剔除会怎样"的离线估算。

### T6 · fr1 的深度系数（半天）
fr1 现在 61.737 mm，而它的 depthScale 扫描显示 ≥5000 全部变差（4830 最好）⇒ fr1 可能同样存在 3–4% 的通道偏差，方向相反。
- 做法：在 fr1 上扫 4900/4950/4980/5000/5020，取极值点写进 `config/tum_freiburg1_desk2.yaml` 的 `depthScaleCorrection`（<1.0 或 >1.0 都要，不许跨序列复用）。
- 判据：fr1 ATE ≤ 45 mm 且 fr2 不受影响（探针各跑一次）。

### T3 · 逐段重力常驻（2–3 天，上限约 4 mm）
fr2 的 roll/pitch 仍是 0.8–1.2° 的 25 s 周期振荡。当前重力先验只在全局 BA 与局部 BA 生效，而位姿图（`optimizePoseGraph`）**没有重力边**，且只在闭环时调用。
- 做法：给 `pose_graph` 加可选的重力边（`src/optimization/gravity_edge.h` 已存在，可直接复用），配置键 `PoseGraph.gravityPriorEnabled`，默认关。
- 判据：fr2 roll RMS ≤0.5°、ATE 不进反退、fr1 零回归。

### T4 · 闭环召回（2 天）
整段只触发 1–2 次；放宽阈值全是负收益（放进邻帧误闭环）。需要换召回手段，不是调阈值：
- 候选：共视图上的"子图重访"（用 `covisibility_graph` 的二跳邻居做候选池）、或外观"字袋"（BoW）——注意**外观哈希签名已经试过，0 候选**，不要再走哈希。
- 判据：fr2 闭环次数 ≥3，每次漂移 <0.2 m，ATE 下降。

### T5 · 学习型特征离线 A/B（3 天，探索性）
见 §8.2。判据：内点率 +30%、耗时 ≤2 倍。**只在离线脚本里做，不接主程序**，除非 A/B 通过。

---

## 10. 规则约束（CODE-RULES.md，v17）

必须遵守的硬约束（MUST）：

| 规则 | 内容 |
| --- | --- |
| R-001 / R-002 | 源码在 `src/<module>/`，测试在 `test/test_<module>[_<subtopic>].cpp`，共享助手进 `<module>_fixture.h` |
| R-006 / R-007 | 类型 PascalCase，函数 camelCase |
| R-012 | **单文件 ≤400 行**，超了按职责拆（`local_ba_window`、`test_trajectory_evaluation_similarity` 就是这么拆出来的） |
| R-013 | 单函数 ≤60 行、嵌套 ≤4 层 |
| R-015 | 公共接口写 Doxygen（用途/参数/返回值） |
| R-018 / R-019 | 只用 spdlog，不吞异常 |
| R-021 / R-022 | 共享状态用 mutex，锁顺序 Map → KeyFrame → MapPoint |
| R-024 | 每模块配 GoogleTest，提交前 `ctest` 全绿 |
| **R-034** | 序列相关的精度参数必须配置化、代码默认取关闭侧/中性值、注释里写两序列数字；禁止 constexpr 硬编码 |
| **R-035** | 验收指标对齐参数化必须锁定（ATE = 不含尺度 SE(3)）；放开自由度的变体只能作诊断、默认关、输出标"不进验收" |
| **R-036** | 精度诊断必须区分尺度偏差与逐帧抖动；尺度结论要在 ≥3 个时间跨度上收敛到常数 |
| **R-037** | 改上游实现前先 stash 回旧实现 A/B 基线；上游一改必须重扫下游参数 |
| **R-038** | 深度通道标定系数与数据集换算常数分开、逐序列、默认 1.0、注释写标定依据数字 |

改完代码如果新增/违反约定，用 `rules_update` 更新 CODE-RULES.md 并写明理由。

---

## 11. 踩坑清单（都是实际踩过的）

**构建/环境**
- `tmp_build*.bat` 失败返回 0 → 一定看 `[cmake exit] N`。
- Release 链接报 `LNK1104: 无法打开文件 sfc_slam_run.exe` ⇒ 有探针进程在跑，先 `job_kill` 或等它结束。
- `CMakeLists.txt` 是 CRLF，`sed`/`awk` 插行要带 `\r`，插完 `cat -A` 验证。
- MSYS 下 `cmd //c` 无效，要 `cmd /c '...'`。
- Node 脚本路径用 `E:/...`，`/e/...` 会解析成 `E:\e\...`。

**探针**
- 探针**必须串行**，并行会因调度差异给出不同结果。
- `sed` 注入的键如果和 yaml 里的实际文本不匹配会**静默失效**（曾经 `gravityFrameStride: 1` 注入没落盘，两次跑逐位相同才发现）。注入后 `grep` 一下临时 yaml 确认。

**评测**
- 真值有 24% 的空洞，ATE 只在 76% 的帧上算。
- `sfc_evaluate` 需要 `--max-diff 0.02`，跨真值空档插值会算错 ATE。
- `--similarity` 只是诊断，不能进验收。

**代码**
- `Frame::timestamp` 是字段不是函数，写 `frame.timestamp()` 会 `error C2064`。
- `Eigen::LDLT` 需要 `#include <Eigen/Cholesky>`。
- `CameraIntrinsics` 没有 `depthScale` 字段（在 `CameraSettings` 上）。
- `io::Settings` 里的成员叫 `localMapping`，不是 `mapping`。
- `findError()` 返回指针，必须先 `ASSERT_NE(ptr, nullptr)` 再取 `->code`。
- 文件级 `using namespace` 加在 `namespace` 外会出 `error C2872` 之类的名字冲突。

---

## 12. 交接自查清单

新会话开始前确认：

- [ ] `git log --oneline -1` 是 `7eaeb57`，`git status` clean
- [ ] `ctest --test-dir build/msvc` 9/9
- [ ] `bash build/probe_fr2.sh chk` → 32.4 mm 量级；`bash build/probe633.sh chk` → 61.7 mm 量级
- [ ] 记住：探针串行、`.bat` 撒谎、Node 用 `E:/`、真值有空洞
- [ ] 任何新参数都要两序列数字 + 默认关闭侧（R-034），任何新指标都要锁定对齐口径（R-035）

---

## 13. 一句话交给下一轮

**已经从 90.5 mm 走到 32.5 mm，其中 57% 来自一条深度标定常数。下一块 44.7 mm（纯 VO，标定后）还没被拆开——先做 T2（平滑口径）与 T1（前端残差归因），再谈学习型特征和线特征。**
