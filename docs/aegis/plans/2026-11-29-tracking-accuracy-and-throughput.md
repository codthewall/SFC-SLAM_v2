# SFC-SLAM_v2 · 精度与吞吐优化计划

- 日期：2026-11-29
- 状态：待执行（本文件是计划，不是已完成的工作）
- Aegis Visibility：本次改动的压力来自三处——`relocalize()` 是一个对外契约占位（`SessionErrorCode::kRelocalizationUnavailable`）、闭环会引入新的 owner（`src/mapping/loop_closure.*` + 位姿图优化）、局部建图异步化会动 `Map→KeyFrame→MapPoint` 的锁序契约（R-021）。这三处都不能靠调参糊过去，所以需要一份持久计划而不是切片卡。

## 1. 目标

把 desk2 从「不丢、方向对」推到「精度可比 ORB-SLAM2、速度可用」：

| 指标 | 当前基线 | 目标 | 硬门槛（不许回退） |
| --- | --- | --- | --- |
| 全量 633 帧跟踪 | 633/633，0 LOST | 633/633 | 任何一帧 LOST 即失败 |
| ATE RMSE | 0.105 m | ≤ 0.060 m | ≤ 0.105 m |
| RPE 平移 RMSE | 0.0142 m | ≤ 0.010 m | ≤ 0.0142 m |
| 吞吐（633 帧） | 约 17 min（1.6 fps） | ≤ 63 s（10 fps） | 不许变慢超过 10% |
| LOST 恢复 | 无（占位恒失败） | 人为遮挡后能恢复 | 不回归现有鲁棒性 |

## 2. 现状（代码事实，不是猜测）

- 相机：`src/camera/pinhole_rgbd_camera.cpp`，支持 `k1 k2 k3 p1 p2` 全五参；desk2 数据集自带 `intrinsics.txt` 明确写 `k1=k2=k3=p1=p2=0`。**fr1 是针孔标定，畸变不是本序列的杠杆**（此前口头说过「无畸变校正」是错的，此处更正）。
- 优化：`src/optimization/g2o_optimizer.*` + `reprojection_edge.*`，只有局部 BA（`configs.localBa`，`maxIterations=20`，`maxCovisibleKeyFrames` 默认）。
- 局部建图执行方式：`src/system/system_mapping.cpp:51` `runLocalMapping(*created, previousReference)` **在帧循环里同步执行**，四步固定顺序 `fuseNewKeyFrame → triangulateNewPoints → adjustLocalMap → cullLocalMap`。98 个关键帧 × 每帧一次全量局部 BA + 一次剔除扫描，就是 17 分钟的来源（待 P0-2 用数据确认）。
- 线程模型：`grep std::thread src/system/*.cpp` 为空 → 全流程单线程。
- 闭环：不存在（`grep loopClosure|DBoW|vocabulary src/` 无命中）。
- 重定位：`src/tracking/tracking_session.cpp:89` `relocalize()` 恒返回 `kRelocalizationUnavailable`（注释标注「P6.4 占位」）。
- 地图点：RGB-D 深度直建的点只有 **一条观测**（`commitDepthPoint`），BA 里这类点只有单侧约束，尺度/位置靠单帧深度钉死，多帧一致性从未被用过。

### 2.1 已有误差证据（2026-11-29 实测，指向「抖动」而不是「漂移」）

| 量 | 数值 | 怎么测的 |
| --- | --- | --- |
| GT 每帧位移 | 中位 15.8 mm，p90 26.9 mm | 624 对关联后按时间戳配对求差 |
| GT 总路程 | 9.93 m / 21 s | 同上累加 |
| RPE 平移 | 中位 9.9 mm，均值 11.9 mm，RMSE 14.3 mm | `sfc_evaluate` + 独立 JS 复算一致（617/623 步） |
| ATE | 0.105 m（路程的 1.1%） | `sfc_evaluate` |
| 单帧增量误差 / 单帧位移 | 63%（中位） | 上两行相除 |

这条数据链的含义：**每帧走 16 mm，位姿增量就错 10 mm，但 633 帧下来位置只差 105 mm**——误差是零均值的逐帧抖动，被观测反复"重新定位"压住了，没有累积成漂移。所以「看着只是方向对」不是精度不够的修辞，是数据在说：单帧位姿解算太松。

算术上能解释这个抖动：`Tracking.pnpReprojectionError = 4.0` px，在 fx=525、深度 1.5 m 处等于允许 11 mm 的点位置误差；而 Kinect 的结构光深度噪声在 1.5 m 处量级为 1–2 cm（**这一条是器件规格，待 P0-1 用同一点的多帧深度差实测核实**）。4 px 的阈值把「点位置本身就不准」的观测全收成内点，实测误差直接进位姿。同一组数也说明：局部 BA 开了（`refineWithBa=true`）但没压住抖动，因为它对**点位置**的噪声没有约束。

据此调整优先级：**单帧解算精度（P1）先做，闭环（P2）后做**——抖动没压住之前做闭环，等于在抖动的关键帧上建图，闭环边也会被抖动污染。

### 2.2 推演：先验两个假设，一个被证实、一个被推翻

写计划前对「收紧 PnP 阈值就能压住抖动」做了一次直接实验（80 帧，只改 `Tracking.pnpReprojectionError`，其余完全不动，`build/probe_threshold.sh`）：

| 阈值 | 跟踪 | 关键帧 / 点 | RPE 平移 RMSE（中位） | 80 帧 ATE |
| --- | --- | --- | --- | --- |
| 4.0 px（当前） | 80/80 | 15 / 8783 | 13.9 mm（10.5 mm） | 0.0621 m |
| 2.0 px | 80/80 | 32 / 14870 | 12.5 mm（8.6 mm） | 0.1064 m |

判读：阈值收紧让 RPE 降 13%，但关键帧从 15 涨到 32（内点比例随阈值下降，`keyframe_decision` 的 c2 更容易判「跟踪变弱」），80 帧 ATE 反而恶化 71%。**阈值是二级旋钮，不是主因**；把它当第一步，会先付出「关键帧节奏被打乱」的代价。

第二个假设「局部 BA 有鲁棒核在兜底」被算术推翻：`ReprojectionEdge` 的 measurement 是归一化坐标 `(u-cx)/fx`（`src/optimization/g2o_optimizer.cpp` 的 `normalizedMeasurement`），而 `OptimizerConfig::huberDelta = 1.0`（`src/optimization/optimizer.h:64`）且**从未从 yaml/settings 赋值**——`src/system/module_configs.cpp:149` 只传了 `maxIterations`，`grep huberDelta src/ test/` 除默认值与下限校验外无赋值处。归一化残差 1.0 对应 fx×1.0 ≈ **525 px**，而内点残差只有几个像素：Huber 全程处于二次区，鲁棒核形同虚设。量级差三个数量级（应为 `2 px / 525 ≈ 0.0038`）。

结论（写进 P1 的顺序）：**主因是「点位置噪声 + 无有效外点抑制」**。因此 P1 的顺序改为
1. 先让**点位置**变准（多观测融合，把单帧深度噪声平均掉）；
2. 再让**鲁棒核真的生效**（`huberDelta` 归一化修正 + 3σ 剔除），这是上一步引入外点的安全网；
3. 最后才微调 PnP 阈值，且必须同时盯关键帧数量与 ATE，不能只看 RPE。


## 3. 技术栈与既有约束

- C++ + CMake/Ninja/MSVC + vcpkg（manifest 模式离线可用，靠本地 `vcpkg_installed`）。
- 依赖：OpenCV、Eigen、g2o、spdlog、yaml-cpp、GoogleTest。
- 工程约束见 `CODE-RULES.md`，其中与本次直接相关的：R-012 单文件 400 行、R-013 函数 60 行、R-021 锁序 `Map → KeyFrame → MapPoint`、R-024 每模块单测、R-028 端到端必须跑 633 帧全量、R-029 改头文件必须 clean-first、R-030/R-031 四处不可回退点、R-032 评测器必须用带转角的对拍。

## 4. TDD Route

- mode：`off`（本项目没有显式要求 TDD，`CODE-RULES.md` R-025 是 SHOULD）
- decision：`light`
- authority：`CODE-RULES.md` R-024（每模块配套单测）+ R-028（端到端全量回归）
- test posture：每个任务先写/补用例，再实现；端到端由 633 帧基线与 ATE/RPE 阈值兜底
- reason：本计划全部任务都触及行为（BA、剔除、闭环、线程），单纯靠端到端数值无法定位失败原因，因此测试是诊断手段而不是仪式

## 5. 需求就绪检查

已定（2026-11-29 由用户拍板，全部按推荐执行）：

1. **闭环不引 DBoW2/ORB-SLAM 词袋二进制**，自研倒排索引 + 几何校验（`src/mapping/loop_detector.*`）。代价：召回率低于 DBoW2，desk2 的「绕桌两圈」场景够用；收益：不破 R-004 的 vcpkg 统一依赖，长期不背第三方二进制。
2. **先精度后速度**（P1 → P2 → P3 → P4）。理由：闭环落地后局部建图的负载分布会再变，先优化吞吐等于白做；且抖动是正确性问题，17 min 只是体验问题。
3. **暂不支持 fr3 鱼眼/ATAN 畸变**。理由：desk2 的 `k1=k2=k3=p1=p2=0`，加畸变模型对本序列零收益；等有 fr3 序列的验收数据再做，属独立工作流。

## 6. 任务分解

### P0 · 先把账算清（不改产品行为，1–2 天）

**P0-1 误差账本**｜文件：新增 `tools/error_budget.cpp`（`sfc_error_budget`）、`docs/aegis/plans/2026-11-29-error-budget.md`
- 变更必要性：现有 `sfc_evaluate` 只给全局 RMSE，无法回答「漂移是均匀累积还是在关键帧插入处跳变」。要做取舍必须先有分段证据。
- 最小边界：读两条轨迹 + GT，输出分段 ATE（每 50 帧）、每帧位移/转角、关键帧插入点前后的位姿跳变量、误差与地图点数的相关性。复用 `io::associateTrajectories` 与 `io::estimateAlignment`，不复制数学。
- 验收：对当前全量轨迹输出一张 CSV；能指出 ATE 增长最快的 3 个区间。
- 风险：`sfc_evaluate` 的对齐刚修过一次转置 bug（R-032），新工具必须复用同一实现，不许另写一份。

**P0-2 耗时剖析**｜文件：`src/system/system_mapping.cpp`、`src/system/system_frame.cpp`（加 `spdlog::debug` 级计时，非 `[DEBUG-]` 临时埋点，长期保留）
- 变更必要性：不知道 17 分钟花在 fuse/triangulate/BA/cull/提取哪一段，任何提速任务都是猜。
- 最小边界：用 `std::chrono::steady_clock` 记录五段耗时，`logLevel: info` 时每关键帧打一行。
- 验收：633 帧各段累计耗时占比，误差 < 5%。
- 风险：计时本身开销；用 `steady_clock` 且只在关键帧打点，避免每帧计时。

**已就位的测量工具（2026-11-29 建，P0 不必重复造）**：`build/metrics.js`（RPE 平移/旋转 + GT 步长，与 `src/io/trajectory_evaluation.cpp` 同语义，ATE 仍交给 `sfc_evaluate`）、`build/probe_threshold.sh`（阈值 A/B 一键跑）。两者都是脚本，不进产品代码；若要长期用，P5-1 把阈值断言也并进 `tools/run_baseline.ps1`。

### P1 · 精度主线（不引新依赖，5–7 天）

顺序由 §2.2 的推演决定：先点、再鲁棒核、最后阈值。三步各自可独立验收，任一步不达标就停在那一步复盘，不要往下叠。

**P1-1 深度点多观测融合（先做）**｜文件：`src/mapping/local_mapper.cpp`、`src/mapping/map_point.*`
- 变更必要性：当前深度直建的点只有一条观测（`commitDepthPoint`），BA 对它的位置没有任何多帧约束，单帧深度噪声（1–2 cm）原封不动进入 PnP——这是 §2.2 认定的主因。
- 最小边界：新建点用**多帧深度中值**初始化；对已有点做「投影 + 深度一致性」检查（重投影 < 2×`pnpReprojectionError` 且 `|实测深度 − 点深度| < 3σ_depth`），通过就 `addObservation`，把单观测点升级成多观测点。
- 验收：多观测点占比 ≥ 40%（`TriangulationSummary` 新增计数）；RPE 平移 RMSE ≤ 0.012 m；ATE ≤ 0.095 m；633 帧不 LOST；`test_mapping` 补「同一点跨三帧深度中值初始化」与「深度不一致时不 addObservation」两个用例。
- 风险：错误的观测关联会引入外点——所以 P1-2 必须是紧接的下一步，不允许只做 P1-1 就上闭环。

**P1-2 让鲁棒核真正生效（先修 bug 级配置）**｜文件：`src/optimization/optimizer.h`、`src/optimization/g2o_optimizer.cpp`、`src/system/module_configs.cpp`、`src/io/settings.*`
- 变更必要性：`huberDelta = 1.0` 是归一化坐标下的残差阈值，等价 525 px，鲁棒核从未生效（§2.2 的算术证明）。这条不改，P1-1 引入的外点会直接污染局部 BA。
- 最小边界：把 `huberDelta` 从「归一化残差」改成「像素阈值 ÷ fx」由调用方换算（或新增 `huberDeltaPixels` 并在 `OptimizerConfig` 里换算，保留旧字段名不变更语义）；`module_configs` 用 `pnpReprojectionError × 1.5 / fx` 赋值；BA 前按重投影误差 > 3σ 剔除观测；gauge 帧固定不动。
- 验收：`test_optimization` 补两个用例——「Huber 阈值 0.0038 时单条 10 px 外点被降权、位姿不被拉偏」与「纯高斯噪声下 Huber 不损害精度」；RPE 平移 ≤ 0.009 m；ATE 不回退。
- 风险：归一化阈值过小（如 < 1 px 等效）会让优化退化成硬阈值，收敛变慢；用 `maxIterations` 与收敛判据保护，并在日志里记实际迭代轮数。

**P1-0 PnP 阈值与 IRLS 微调（最后做）**｜文件：`src/tracking/pnp_solver.cpp`、`config/tum_freiburg1_desk2.yaml`、`config/tum_rgbd.yaml`
- 变更必要性：§2.2 实验表明单独收紧阈值会打乱关键帧节奏（15 → 32 KF，ATE 反而恶化）。只有在点位置变准、鲁棒核生效之后，收紧阈值才有正收益。
- 最小边界：`pnpReprojectionError` 4.0 → 2.5 px（不是 2.0，先取中间值）；RANSAC 之后加一轮 IRLS（Huber，尺度 = 阈值）复解；`minInliers` 不动（R-031 的 20）。
- 验收：RPE ≤ 0.010 m、ATE ≤ 0.095 m **且关键帧数不增加超过 20%**；633 帧不 LOST；`test_tracking` 补「已知外点比例下 IRLS 降低位姿误差」用例。
- 风险：阈值 + 关键帧节奏是一对耦合量，改了一个必须同时看另一个；全量 633 帧是唯一可信的验收口径（R-028）。

**P1-3 关键帧与剔除策略**｜文件：`src/tracking/keyframe_decision.cpp`、`src/mapping/local_culling.cpp`
- 变更必要性：desk2 插了 98 个关键帧（约每 6.5 帧一个），密集程度可疑；剔除又每次扫全图。
- 最小边界：仅当 P0-1/P0-2 数据显示「关键帧过密」时调 `maxFramesBetweenKeyFrames`/冗余阈值；剔除范围从全图改为「当前关键帧共视窗口」。
- 验收：关键帧数下降 ≥ 15% 且 ATE 不回退；剔除耗时占比下降。
- 风险：关键帧太少会重演「参考帧点不够」的老问题——R-031(b) 的紧急通道必须保留。

- 风险：关键帧太少会重演「参考帧点不够」的老问题——R-031(b) 的紧急通道必须保留。

### P2 · 闭环与全局一致（结构性收益，5–8 天）

**P2-1 闭环候选检索**｜新增 `src/mapping/loop_detector.{h,cpp}`
- 变更必要性：desk2 是绕桌两圈，纯里程计必然累积旋转漂移（实测估计 1086° vs 真值 981°）。任何局部调参都消不掉闭环误差。
- 最小边界：ORB 描述子倒排索引 + 词袋式相似度（自研，零外部二进制），候选需满足「共视少、地图点重叠多」。
- 验收：desk2 上候选正确率 ≥ 90%（人工标注两圈对应关系）；误检 ≤ 1/序列。
- 风险：重复纹理（桌面、键盘）制造假闭环——必须由 P2-2 的几何校验兜住。

**P2-2 闭环几何校验**｜`src/mapping/loop_detector.cpp` + `src/optimization/`
- 最小边界：相似变换估计 + RANSAC + 双向重投影校验，通过率阈值可配。
- 验收：假闭环 0 个（desk2）；真闭环至少检出 1 个（两圈交汇处）。

**P2-3 位姿图优化**｜新增 `src/optimization/pose_graph_optimizer.{h,cpp}`
- 最小边界：g2o `BlockSolver` + `SE3` 边、`Sim3` 可选；闭环边 + 相邻边构成图，只优化关键帧位姿，点位置随后一次性重投影。
- 验收：ATE ≤ 0.060 m；RPE 平移 ≤ 0.010 m；重跑 633 帧无 LOST。
- 风险：图规模增长后的耗时——与 P4 一起验收。

### P3 · 重定位（补齐占位契约，2–3 天）

**P3-1 实现 `TrackingSession::relocalize`**｜文件：`src/tracking/tracking_session.{h,cpp}`
- 变更必要性：现在 LOST 即终止，长序列一断全废。`kRelocalizationUnavailable` 是显式占位契约。
- 最小边界：用 P2-1 的检索 + PnP RANSAC（复用 `pnp_solver`）+ 内点门槛，命中就恢复并清空失败计数。
- 验收：人为丢 30 帧后能恢复；`test_tracking_session` 增加「LOST 后恢复」用例（合成地图）。
- 风险：错误重定位比丢帧更糟——内点门槛不得低于 `minInlierCount`。

### P4 · 吞吐（3–5 天，依赖 P0-2 数据）

**P4-1 局部建图异步化**｜文件：`src/system/system_mapping.cpp`、新增 `src/system/mapping_worker.{h,cpp}`
- 变更必要性：单线程同步建图让每帧等待一次全量局部 BA。
- 最小边界：tracking 主线程 + mapping 工作线程，队列容量 1（满则丢最新关键帧，与 ORB-SLAM2 一致）；锁序严格 R-021，`Map` 只加粗粒度锁、`MapPoint` 用细粒度。
- 验收：吞吐 ≥ 10 fps；ATE 不回退；ThreadSanitizer 或等价 race 检查无报告。
- 风险：**这是全计划唯一会动并发契约的任务**，出错方式是随机崩溃——必须先补齐 `Map`/`KeyFrame` 的锁测试再开线程。

**P4-2 剔除与融合范围收敛**｜`src/mapping/local_culling.cpp`、`src/mapping/local_fuse.cpp`
- 最小边界：把全图扫描改成共视窗口扫描，保持语义不变（用例已覆盖）。
- 验收：这两段耗时下降 ≥ 60%。

### P5 · 回归基线（1–2 天）

**P5-1 一键基线与阈值断言**｜新增 `tools/run_baseline.ps1`（或 `.bat`）
- 最小边界：构建 → 633 帧 → `sfc_evaluate` → 出图 → 与 `docs/aegis/plans/baseline.json` 比对，任一指标越界即非零退出。
- 验收：一条命令复现本计划表格里的全部数字。

## 7. 验证

每个任务：`ctest --output-on-failure -j 4` 9/9 通过 + 633 帧全量 + ATE/RPE 阈值。
P0 之后建立基线快照，之后每个任务结束都要重跑，禁止只看单元测试。
P1 的每一步另加 80 帧快检（13 s）+ `build/metrics.js` 看 RPE 中位数，用于快速失败；**验收只认 633 帧全量**（R-028）。
P1-0 的验收必须同时报三个数：RPE、ATE、关键帧数——只看 RPE 会被 §2.2 那种「RPE 改善、ATE 恶化」的假象骗过去。

## 8. 风险登记

| 风险 | 触发条件 | 处置 |
| --- | --- | --- |
| 闭环假阳性毁掉整条轨迹 | 重复纹理（键盘/纸张） | P2-2 几何校验 + 通过率阈值；先只允许 1 个闭环边 |
| 异步化引入随机崩溃 | P4-1 落地 | 先补锁测试；必要时退化为「建图降频」而非多线程 |
| 关键帧调稀后重演丢帧 | P1-3 | R-031(b) 紧急通道不许删；每轮跑 633 帧全量 |
| 阈值收紧 → 关键帧暴涨 → ATE 恶化 | P1-0（§2.2 已实测到一次） | 阈值与关键帧数同步看，关键帧增幅 > 20% 即回退该改动 |
| Huber 阈值单位再次搞错（归一化 vs 像素） | P1-2 | 字段注释写明单位并在 `module_configs` 换算；补「10 px 外点被降权」用例 |
| 评测器再出静默 bug | 新工具/新指标 | 一律复用 `io::estimateAlignment`，并遵守 R-032 的带转角对拍 |

## 9. 保留与退休

- 保留：R-030/R-031 四处不可回退点；`skippedProjection`/`skippedMatch` 漏斗字段（生产诊断量）。
- 退休：`SessionErrorCode::kRelocalizationUnavailable`（P3-1 完成后删除该枚举值与相关测试断言）；`local_culling` 的全图扫描路径（P4-2 完成后删除旧函数，不留 fallback）。
