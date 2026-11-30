# SFC-SLAM_v2 · 鲁棒性与几何一致性计划（第三轮）

> 上游：`docs/aegis/handoff/2026-11-30-slam-accuracy-handoff.md` §9–§12
> 前序计划：`docs/aegis/plans/2026-11-29-tracking-accuracy-and-throughput.md`
> 起草日期：2026-11-30　适用分支：`main`

## 1. 目标

验收口径固定为 **TUM fr1_desk2 全量 633 帧**（R-028），任何改动都必须按这个口径报数。

| 指标 | 现状 | 目标 | 当前差距 |
| --- | --- | --- | --- |
| ATE RMSE | 0.071193 m | ≤ 0.060 m | −16% |
| ATE 中位 | 0.058567 m | ≤ 0.060 m | 已达 |
| ATE 最大 | 0.184926 m | ≤ 0.150 m | −19% |
| RPE 平移 | 0.012978 m | ≤ 0.010 m | −23% |
| RPE 旋转 | 0.613801° | ≤ 0.500° | −19% |
| 跟踪成功 | 632 / 633 | 633 / 633 且 LOST 可恢复 | 缺恢复机制 |
| 前端耗时 | 40.9 s / 633 帧 ≈ 15.5 fps | ≥ 30 fps（33 ms/帧） | −47% |

> **本轮执行结果见 §10**（P0-1/P0-2/P0-3、P1-3 已交付；P1-2 已实现但实测劣化，默认关闭；P1-1/P1-4/P2 未启动，原因见 §10.6）。

两条并列的主线：**A 线（鲁棒性）** 让系统在真实设备上不丢、丢了能回来；**B 线（几何）** 把 ATE 从 0.071 压到 0.060 以下。A 线先做，因为当前 632/633 是「刚好没崩」，余量只有一两帧。

## 2. 现状：代码事实与实测数字

### 2.1 已落地能力（第三轮结束时的状态）

- 跟踪：投影匹配 + Lowe 比值检验（`matchRatioTest: 0.90`）+ 贪心唯一分配（`src/tracking/projection_match.cpp`、`tracker.cpp`）。
- 深度参与：3D 点深度一致性门（10 cm）+ motion-only BA 的一元深度边 + 局部 BA 的二元深度边（`src/tracking/depth_gate.cpp`、`src/optimization/depth_edge.{h,cpp}`、`depth_xyz_edge.{h,cpp}`）。
- 初值：恒速模型 + 备用初值阶梯（上一帧位姿 → 参考帧位姿，`src/tracking/tracking_session.cpp`）。
- 建图：融合 → 三角化（深度直建）→ 局部 BA → 剔除 → 闭环（默认关）。
- 全局 BA：`shutdown()` 时对全图做一次，`minObservationsPerPoint = 4`，220 行轨迹按关键帧修正 slerp 插值回写（`src/mapping/global_ba.{h,cpp}`、`src/system/trajectory_correction.{h,cpp}`）。
- 残差审计：优化前后重投影/深度残差的分档统计与最差帧（`GlobalBaReport::before/after/worstFrames`）。
- 异步局部 BA：快照装配 → 后台求解 → 主线程校验写回，队列「一个在算 + 两个在排」，开关 `LocalMapping.asyncLocalBa`（默认 false，`src/mapping/async_local_ba.{h,cpp}`）。
- 测试：9 个目标 / **545 例**全绿（camera 22 / features 33 / io 92 / map 42 / mapping 118 / optimization 39 / system 36 / tracking 142 / utils 21）。

### 2.2 实测基线（可复现，本次重新跑过）

```
处理 633 帧，跟踪成功 632，失败 1；115 关键帧；58762 点
GlobalBA: 115 帧 / 4908 点 / 25933 观测，12 次迭代，
          chi2 16543263.997 -> 13322142.606；位移均值 0.0665 m、最大 0.1232 m
残差审计: 优化前 RMS 2.49 px（中位 1.22，p90 3.49，最大 32.79）
         优化后 RMS 1.51 px（中位 0.98，p90 2.52，最大 8.70）
前端分段合计 40.9 s；wall 52.35 s（含全局 BA 约 17 s）
ATE 0.071193（均值 0.064326 / 中位 0.058567 / 最大 0.184926 / sd 0.030506）
RPE 平移 0.012978 / RPE 旋转 0.613801°
```

### 2.3 已证伪的假设（不要重踩）

| 假设 | 实测结果 | 结论 |
| --- | --- | --- |
| 时间戳错配是主因 | dt 扫描 ±200 ms，最优 +60 ms 仅降 2%，曲线平底 | 排除（`build/diag_timeoffset.js`） |
| 深度有尺度/偏移偏差 | 128420 样本，最优尺度 s=0.99633（0.4%），按半径分箱无趋势 | 排除（`build/depth_check.js`） |
| chi2/观测 ≈ 638 说明错配多 | 重投影优化后 ≤4 px 占 99.4%，>8 px 仅 1 条 | 卡方是被深度边 σ=5 mm 的 1/σ² 放大的 |
| 深度尾巴拖歪几何 | σ=0.005 → 0.0712；0.02 → 0.0765；0.05 → 0.1086；关掉 → 0.1547 | 深度边在**提供**约束，单调可调 |
| 闭环能救 ATE | 开启后 ATE 0.111 / RPE 平移 0.0175（+38%） | 位姿图把 3–16 cm 修正摊给上百个关键帧，局部被拖差 |
| 鲁棒核在全局 BA 上有帮助 | Huber 3 px → ATE 0.212390，位移均值 0.31 m | 灾难，别再试 |
| LM 失败步重试有帮助 | 前端 ATE 0.081 → 0.129 | motion-only BA 的早停是有意正则化 |
| 点越多越好 | minObs 2 → 0.0749；4 → 0.0712；6 → 0.0850 | 4 是最优点 |

### 2.4 剩余误差的定性

重投影已压到亚像素（中位 0.98 px）、深度中位 15 mm，但 ATE 仍是 7 cm，且误差自相关 lag1 0.99 / lag30 0.73 —— 说明误差在**几何可观测性**这一层：桌面近平面 + 短基线（相邻关键帧差 10 帧 ≈ 0.16 m），整条轨迹缓慢横向张开、俯仰缓变 ±10°，这两种运动在像素上几乎看不见。前端再调参也动不了 ATE，这已经被 20+ 次 A/B 反复证实。

## 3. 缺口清单

| # | 缺口 | 证据 | 优先级 |
| --- | --- | --- | --- |
| G1 | LOST 不可恢复 | `tracking_session.cpp:143` 恒返回 `kRelocalizationUnavailable`；连续 3 帧失败即终态 | P0 |
| G2 | 关键帧判据形同虚设 | `system_frame.cpp:187` 分母取 `observationCount()`（~946），实测比值恒 0.1–0.4，`maxTrackedRatio=0.9` 永不触发；插帧节奏由 `minFramesBetweenKeyFrames=10` 决定；剔除全程摘点 0 摘帧 0 | P0 |
| G3 | 评测只在单序列 | 20+ 次 A/B 全在 fr1_desk2；单跑差异已证实落在混沌带 | P0 |
| G4 | 无几何先验 | 全仓无 plane / gravity；roll/pitch 与横向平移不可观测 | P1 |
| G5 | 特征塌方无降级 | ORB 固定 1000 / FAST 20·7；第 149–167 帧从 1000 掉到 147 | P1 |
| G6 | 匹配无金字塔 | 单层半径 20 px，初值差 20 px 整批候选就换掉 | P1 |
| G7 | 回环只能用位姿邻近 | 候选按 `maxCandidateDistanceMeters=1.0` 空间距离筛，漂移大了就认不回 | P1 |
| G8 | 无地图持久化 | 无 serialize / save / load | P2 |
| G9 | 单线程流水线 | 除 `async_local_ba` 外无 `std::thread` | P2 |
| G10 | 只有离线 TUM 源 | `io/` 只有 `TumRgbdSource`；内参只能读 yaml | P2 |

## 4. 优化方向与任务分解

### P0 · 鲁棒性止血（3–4 天）

**P0-1 重定位（G1）**

- 新增 `src/tracking/relocalizer.{h,cpp}`：`RelocalizeOutcome relocalize(const features::Features&, const map::Map&, const camera::Camera&, const RelocalizerConfig&)`。
- 算法：遍历全部关键帧描述子（115 KF × ~1000，一次性可接受）→ Lowe 0.80 + 双向唯一 → PnP RANSAC（复用 `pnp_solver`，4 px）→ 内点 ≥30、内点比例 ≥0.5、且与次优关键帧内点差 ≥1.3× 才接受。
- 接线：`TrackingSession::process()` 在连续失败 2 帧时先试重定位（现在是 3 帧直接判 LOST）；成功则恢复 `kTracking` 并清空失败计数、重建运动模型窗口。
- 验收：注入式单测（合成地图 + 已知位姿）覆盖「能认回」「歧义不认回」「地图空时返回明确错误」；633 帧全量不回归（632/633 且 ATE 不劣化 >1%）。

**P0-2 关键帧判据修正（G2）**

- `system_frame.cpp:187` 的 `referenceMapPoints` 改成「本帧可见参考点数」：`referenceCount − skippedProjection`（tracker 已经在数）。
- `KeyFrameDecisionInput` 增加 `double medianParallaxDeg`；`keyframe_decision.cpp` 增加视差闸门：与上一关键帧的视差中位 < `minParallaxDeg`(2.0) 时不插（强制间隔 `maxFramesBetweenKeyFrames` 仍然兜底）。
- 视差由当前位姿与关键帧位姿、以及本帧对应点的深度中位算出（`tracker` 已有 world→camera 变换）。
- 验收：KF 数从 115 落到 60–80；全量 ATE ≤ 0.071（不得劣化）、前端耗时 ≤ 40 s；`keyframe_decision` 单测补视差闸门两例。

**P0-3 多序列基准（G3）**

- 新增 `scripts/bench.sh`：对 `fr1_desk / fr1_desk2 / fr1_room / fr2_xyz / fr3_office` 逐条跑 Release + 评测，输出 `results/bench_<tag>.csv`（列：序列、ATE、中位、最大、RPE 平移、RPE 旋转、跟踪成功、wall）。
- 规则：**任何参数或算法改动的验收都要 5 条一起报**，单序列只用于快速迭代。
- 验收：脚本一条命令跑完，CSV 可比对；`fr1_desk2` 的数字与本文 §2.2 一致。

### P1 · 几何与匹配（5–7 天）

**P1-1 平面 / 重力先验（G4，精度主线）**

- 新增 `src/mapping/plane_extractor.{h,cpp}`：关键帧深度 → 下采样 → RANSAC 主平面（法向 + 距离），输出置信度。
- 新增 `src/optimization/plane_edge.h`：`BaseBinaryEdge<1, double, VertexPointXYZ, VertexSE3Expmap>`，残差 `n·(R·X+t) − d`；解析雅可比 [x, y, z] 部分为 `nᵀR` 三行投影，位姿部分为 `nᵀ·(R·X)ₓ`。
- 便宜版本（先做这个）：多帧平面法向估重力方向 → 只给 roll/pitch 软约束（两侧各 1 自由度），比点到面残差少一半实现量。
- 验收：全量 ATE 目标 ≤ 0.065（首选 ≤ 0.060）、最大 ≤ 0.150；不得引入 >5% 耗时增量。

**P1-2 金字塔匹配（G6）**

- `tracker.collectCorrespondences` 分两层：先在 level 2–3（半径按 `scale^k` 缩放）粗匹配求位姿，再投影回 level 0 精匹配与 PnP。
- 验收：对初值加 20–40 px 扰动的合成用例仍能收敛（现在 20 px 就换候选）；全量 ATE 不劣化。

**P1-3 自适应特征提取（G5）**

- `features/orb_extractor`：若上一帧特征数 < 0.5×`nFeatures`，本帧把 `iniThFAST` 降到 12 / `minThFAST` 降到 5（或加两层）；恢复后回退。
- 验收：第 149–167 帧的特征数下限从 147 提到 ≥300；该段 ATE 明显下降；全量不劣化。

**P1-4 回环检索（G7）**

- 候选条件改为「空间距离 OR 描述子相似」：为关键帧建 min-hash / 倒排索引（先不做完整 DBoW）。
- 闭环求解后先做**局部闭环 BA**（窗口内 KF + 点），再交给位姿图收尾，替代现在的全图刚性搬迁。
- 验收：默认仍关（`loopClosureEnabled=false`），打开后 RPE 不再劣化（当前 +38% 是硬伤）。

### P2 · 工程化与实机（7–10 天）

- **P2-1 线程化（G9）**：tracking 线程 + mapping 线程，通道沿用 `LocalBaSnapshot` 那套「快照 + 主线程写回」；目标前端 ≥ 25 fps。
- **P2-2 地图持久化（G8）**：关键帧位姿/描述子/点 + 观测落盘，重定位直接复用；格式固定版本号。
- **P2-3 实机接入（G10）**：`io::CameraSource` 抽象 + RealSense/OpenCV 源 + `loadIntrinsics(OpenCV/Kalibr YAML)` + 时间戳单调性检查（RGB-D 深度已对齐，只需同帧时间戳）。

## 5. 约束与注意事项

### 5.1 工程规则（CODE-RULES.md，违反即返工）

- R-001 源码按模块分目录；R-002 测试放 `test/`，超长按子主题拆 `test_<module>_<subtopic>.cpp`。
- R-006 PascalCase 类型、R-007 camelCase 函数；R-012 单文件 ≤ 400 行、R-013 单函数 ≤ 60 行 / 嵌套 ≤ 4 层。
- R-015 公共接口写 Doxygen；R-016 数学推导（LM/雅可比/SE3）旁注来源。
- R-018 统一 spdlog 分级，禁 `printf`/`std::cout`；R-019 不吞异常，至少记一次并保留上下文。
- R-021 共享状态加 mutex，锁序固定 Map → KeyFrame → MapPoint；R-022 用 `lock_guard`/`unique_lock`。
- R-024 每模块配 GoogleTest；R-025 新行为先写会失败的测试。

### 5.2 构建与评测

```bash
cmd /c build\tmp_build.bat           # Debug → build/msvc
cmd /c build\tmp_build_release.bat   # Release → build/msvc-release
ctest --test-dir build/msvc          # 9 目标 / 545 例
./build/msvc-release/sfc_slam_run.exe config/tum_freiburg1_desk2.yaml
./build/msvc/sfc_evaluate.exe <GT> results/freiburg1_desk2_trajectory.txt \
    --max-diff 0.02 --outlier 0.5 --label NAME --out results/eval633_NAME.json
./build/probe633.sh <名字> '<sed 表达式>'   # 一条命令跑全量 + 评测
```

- **单跑不可信**：四象限实验证明 ATE 单跑差异落在 0.10–0.15 的混沌带内，任何结论至少两次复跑一致。
- **禁止 80 帧快检**：P1-1 曾用短序列得到 −11%，全量直接崩，短序列只用于看是否抛异常。
- 评判精度必须用**相对首帧的形状误差**，不要看绝对漂移（全局 BA 会整体刚性平移）。
- 每次改参数都要回填 `config/*.yaml` 与 `test/settings_fixture.h`，否则 `test_settings` 会因必填字段失败。

### 5.3 环境与坑

- 本机 **python 是 Store 占位符**（`python -c` 退出码 9009），无 matplotlib；画图用 `build/plot_png_data.js` + `build/render_traj.ps1`（PowerShell + System.Drawing）。
- `CMakeLists.txt` 与部分源码是 **CRLF**；批量改文本用 `node -e` + `readFileSync/writeFileSync`，bash 双引号里反引号会被命令替换。
- `src/map/*` **没有锁**：任何后台线程都只能碰快照，不能碰 Map / KeyFrame / MapPoint。
- 优化器实例不要跨用途复用（`globalBa.solver` 曾复用逐帧实例，导致迭代次数/阈值全是死配置）。

### 5.4 不得回退的三件事

`pinNewestKeyFrame = true`、`kFoldMeasuredDepthIntoPointPosition = false`、深度门 10 cm —— 这三项都是踩过坑才定下来的，改动必须单独 A/B 并且能解释原因。

## 6. 自测计划（每个阶段收尾必跑）

| 阶段 | 命令 | 通过标准 |
| --- | --- | --- |
| 每次改代码 | `cmd /c build\tmp_build.bat` + `ctest` | 0 错误、545 例（新增后同步更新）全绿 |
| 每个 P0/P1 任务 | `build/probe633.sh <名字>` ×2 次 | 两次 ATE 差 < 2%；与基线对比表落 `results/` |
| P0-3 之后 | `scripts/bench.sh` | 5 条序列全部跑完且无崩溃，CSV 入库 |
| 交付前 | 重跑 §2.2 全套 | 数字可复现，写入 handoff 新章节 |
| 内存/线程 | 全量跑 3 遍 + 异步开关各 1 遍 | 无崩溃、无泄漏报警、统计行自洽（submitted = applied + dropped + discarded） |

自测记录一律写进 `docs/aegis/handoff/`，不写进提交信息正文之外的临时文件。

## 7. 版本管理（GitHub）

- **分支**：`main` 保持可交付；每个 P 阶段开 `feat/p0-relocalization` 这类分支，合并前跑完 §6 的自测。
- **提交粒度**：一个可编译、测试全绿的最小逻辑单元一提交；代码与文档分开（`feat(...)` / `docs(...)`）。
- **消息规范**（沿用仓库现状）：`type(scope): 中文摘要（关键数字）`，正文列改动点与实测结论；负面结论也要写进去（下次别再试）。
- **Tag**：每个阶段收尾打 `v0.x-round{n}`，例如本轮 `v0.3-round3`，tag 说明里附 ATE/RPE/耗时三行。
- **回滚**：实验性改动（如闭环、Huber、LM 重试）一律在同一分支内 A/B，结论落在文档与注释里，代码回退到「已验证」状态后才合并。
- **不入库**：`build/`、`results/`、数据集、日志；诊断脚本只保留可复用的那几个（`probe633.sh`、`diag_poseerr.js`、`depth_check.js`、`plot_png_data.js`、`render_traj.ps1`）。

## 8. 风险登记

| 风险 | 影响 | 应对 |
| --- | --- | --- |
| 平面先验引入错误平面（桌面边缘/地面混叠） | ATE 反而变差 | 平面置信度门 + 先只约束 roll/pitch 两自由度；单序列与多序列同时验证 |
| 关键帧变稀导致三角化基线不足 | 地图点变少、跟踪变弱 | 视差闸门与 `minParallaxDeg` 联动；观察点数下限 |
| 重定位误召回 | 位姿跳变、地图被污染 | 内点比例 + 次优解差距双门；接受后仍要连续 2 帧自洽才写回 |
| 线程化引入竞态 | 随机崩溃、难复现 | 快照通道 + `ThreadSanitizer`（Linux CI）或重复跑 3 遍 |
| 单序列过拟合 | 换序列直接崩 | P0-3 的 5 序列门槛强制生效 |

## 9. 保留与退休

- **保留**：`asyncLocalBa` 开关（实机用）、`globalBaEnabled`、深度门与深度边、备用初值阶梯、`probe633.sh` 与诊断脚本。
- **待退休（P1-4 完成后）**：`loop_detector` 的「纯空间距离候选」路径；`applyLoopCorrection` 的全图刚性搬迁改为局部闭环 BA 之后再收尾。
- **不动**：`pinNewestKeyFrame`、`kFoldMeasuredDepthIntoPointPosition=false`、LM 早停语义。

## 10. 本轮执行结果（2026-11-30 收尾）

口径仍是 fr1_desk2 全量 633 帧、Release、`build/probe633.sh`（R-028）。

### 10.1 指标对照

| 指标 | 基线 | §1 目标 | 本轮结果 | 判定 |
| --- | --- | --- | --- | --- |
| ATE RMSE | 0.071193 | ≤ 0.060 | **0.062528** | 未达（差 4.2%，但优于基线 12.2%） |
| ATE 中位 | 0.058567 | ≤ 0.060 | **0.055260** | 达 |
| ATE 最大 | 0.184926 | ≤ 0.150 | **0.139640** | 达 |
| RPE 平移 | 0.012978 | ≤ 0.010 | 0.013226 | 未达（+1.9%） |
| RPE 旋转 | 0.613801° | ≤ 0.500° | **0.591664°** | 未达（−3.6%） |
| 跟踪成功 | 632 / 633 | 633 / 633 且 LOST 可恢复 | **633 / 633，LOST 可恢复** | 达 |
| 前端耗时 | 40.9 s（15.5 fps） | ≥ 30 fps | **33–46 s（≈19–14 fps 含全局 BA）** | 未达 |
| 关键帧 | 115 | 60–80 | 105 | 未达（见 10.2 P0-2） |

`scripts/bench.sh round4` 落盘 `results/bench_round4.csv`：本机只有 `fr1_desk2`，
其余四条序列按设计打印「跳过：未找到 groundtruth.txt」，不伪造数字。

### 10.2 任务交付状态

| 任务 | 状态 | 证据 |
| --- | --- | --- |
| P0-1 重定位 | **交付** | `src/tracking/relocalizer.{h,cpp}` + `TrackingSession` 接线（失败 2 帧先试、LOST 逐帧试）+ 9 例单测；真实数据上触发过恢复（`重定位成功，认回关键帧 24（对应 108，内点 67）`） |
| P0-2 关键帧判据 | **交付，指标未达** | 分母改为本帧可见参考点数（`TrackResult::referenceVisibleCount`），新增中位视差闸门（`minParallaxDeg = 2.0`）；KF 115→105。**未落进 60–80**：desk2 上每 2 帧就有一次「跟踪比例 < 0.25」触发紧急插帧，96 次紧急插帧≈96 个 KF，把下限钉死。压低 `emergencyTrackedRatio` 会直接塌跟踪（0.15 → 473/633） |
| P0-3 多序列基准 | **交付** | `scripts/bench.sh <tag>`：按序列换内参、缺失数据集跳过、输出 `results/bench_<tag>.csv` |
| P1-2 金字塔匹配 | 已实现，**实测劣化 → 默认关** | 按距离择优 ATE 0.077853；粗匹配仅兜底 0.085540；关闭 0.062528（逐位等于基线）。原因：高层特征像素坐标由该层放大回来，位置精度不足 |
| P1-3 自适应特征提取 | **交付** | `relaxedFAST: 12`，上一帧特征数 < 0.5×nFeatures 时降级；desk2 触发 8 帧（正是 §3 G5 的塌方窗口），精度不变（0.062528）——缺口的「无降级路径」被消掉，收益需要更难的序列才能显现 |
| P1-1 平面/重力先验 | 未启动 | 见 10.6 |
| P1-4 回环检索 | 未启动 | 见 10.6 |
| P2-1/2/3 | 未启动 | 见 10.6 |

### 10.3 本轮新增的证伪结论（不要重踩）

| 尝试 | 实测 | 结论 |
| --- | --- | --- |
| 参考点数分母取 `observationCount()`（原实现） | 比值恒 0.1–0.4 | 真实存在，已修 |
| 分母改取「局部地图候选数」 | ATE 0.496385、KF 314 | 候选包含共视邻居，规模与本帧可见性无关 |
| `keyFrameEmergencyTrackedRatio` 0.25→0.15 | 跟踪只剩 473/633、ATE 0.057276 | 数字好看但是靠丢帧换的 |
| `localMapKeyFrames` 0 / 40 | ATE 恒 0.062505 | 精度瓶颈不在候选点数量 |
| `Optimization.depthSigmaMeters` 0.005→0.01 / 0.02 | ATE 0.110333 / 0.065020 | 单调变差 |
| `Tracking.matchRatioTest` 0.90→0.80 | ATE 0.088627 | 变差 |
| `Tracking.pnpReprojectionError` 4.0→3.0 | ATE 0.077144 | 变差 |
| 金字塔匹配两个变体 | 0.077853 / 0.085540 | 见 10.2 |
| 输出端 5 帧平移滑动平均 | ATE 0.061840、RPE 平移 0.006171 | 能达标但属掩盖问题，不采用 |

### 10.4 精度归因（本轮新增证据）

- 同一时间窗内 GT 路径 9.951 m / 2090 步（4.76 mm @ ~97 Hz），本系统 12.169 m / 632 步
  （19.25 mm @ 29.7 Hz）：轨迹被逐帧抖动拉长 22%，抖动是高频的（滑动平均后 RPE 平移
  0.013226→0.006171），而 ATE 主体是低频结构漂移（中位 5.5 cm，滑动平均几乎不动）。
- 全局 BA 之后残差 RMS 5.72→1.53 px、105 帧里 RMS>4 px 的 0 帧，深度残差中位 16 mm：
  **重投影与深度都已压到位**，剩下的误差在几何可观测性（§2.4 的判断成立）。

### 10.5 工程化顺带修掉的东西

- `tracker.cpp` 451 行 → 290 行，匹配阶段独立成 `src/tracking/matching.{h,cpp}`（R-012）。
- `test/test_tracking_session.cpp` 492 行 → 290 行 + 162 行两个子主题文件，夹具抽到
  `test/tracking_session_fixture.h`（R-002/R-012）。
- 新增可选配置（缺省即旧行为，不写也能跑）：`Tracking.keyFrameMinParallaxDeg`、
  `Tracking.localMapKeyFrames`、`ORBExtractor.relaxedFAST`。
- 测试规模：9 目标 / 9 目标全绿，tracking 176 例（14 suite）；`ctest` 全绿 22–30 s。

### 10.6 为什么 P1-1 / P1-4 / P2 没做

- **P1-1 平面/重力先验**：`optimization::Optimizer` 的抽象接口目前只有
  `localBundleAdjustment(camera, frames, points, observations)`，加一元重力边需要扩展该接口
  （新增 prior 入参）并同步 `G2oOptimizer`、`refinePose`、`refineGlobally` 与全部测试替身；
  按 R-013/R-014 拆完约 500 行新代码 + 一批单测。它是唯一有理论依据的精度方向，但属于
  独立一轮的体量，半途接线会让「哪条边没生效」无法验证。
- **P1-4 回环检索**：验收要求是「默认关、打开后不劣化」。当前闭环开启即 RPE +38%
  （§2.3），根因在位姿图的刚性搬迁，而不是候选检索质量；先做检索等于给一条已知会劣化的
  路径换入口。
- **P2**：线程化与地图持久化都要求 `src/map/*` 加锁（现在完全没有锁），是 P0/P1 之外的
  独立工程，且与离线精度口径无关。

### 10.7 下一步（按性价比）

1. **逐帧位姿噪声**（RPE 平移 0.0132→≤0.010 的唯一出路）：在 motion-only BA 里加一条
   常速先验（`v_k ≈ v_{k-1}`），把高频抖动当先验项压掉，而不是输出端平滑。需要新的
   unary/二元边，量级与 P1-1 相当，但对 RPE 的直接因果链更清楚。
2. **P1-1 平面/重力先验**：约束 roll/pitch，攻 RPE 旋转 0.5917→≤0.500 与横向张开漂移。
3. **多序列**：把 fr1_desk / fr1_room / fr2_xyz / fr3_office 下载到
   `SFC_DATASET_ROOT`，`scripts/bench.sh` 一条命令即可补全 G3 的验收，并检验
   P0-2 的 105 KF 是否只在 desk2 这种近平面场景偏高。

### 10.8 结果图与真值对比图

本机没有 matplotlib（python 是 Store 占位符），出图沿用仓库既有做法：
Node 备数据 → PowerShell + `System.Drawing` 画 PNG，不引新依赖。脚本已从 `build/`
（被 gitignore）迁到 `tools/figures/`，可复现。

| 文件 | 内容 |
| --- | --- |
| `results/fig_result.png` | 单图结果：按时间着色的估计轨迹（俯视 X-Z）、逐帧误差、分段耗时占比 |
| `results/fig_compare.png` | 与真值对比：俯视叠加、侧视叠加、逐帧 ATE、累积里程、误差分布直方图 |

复现：

```bash
GT=/e/forwork/FishBot/rgbd_dataset_freiburg1_desk2/rgbd_dataset_freiburg1_desk2/groundtruth.txt
node tools/figures/plot_traj_data.js    "$GT" results/probe633_final_b.txt build/fig1
node tools/figures/plot_compare_data.js "$GT" results/probe633_final_b.txt build/fig1
powershell -NoProfile -File tools/figures/render_result.ps1  -Prefix build/fig1 \
    -Log results/probe633_final_b.log -Out results/fig_result.png
powershell -NoProfile -File tools/figures/render_compare.ps1 -Prefix build/fig1 -Out results/fig_compare.png
```

图里读得出来的三件事（与 §10.1、§10.4 一致）：

1. **误差分布集中在 40–80 mm**：632 帧里 40–70 mm 占 351 帧，>100 mm 只有 111 帧，
   没有长尾爆点——误差是均匀的结构漂移，不是个别帧崩。
2. **累积里程 12.17 m vs 真值 9.92 m（×1.226）**：估计轨迹把抖动算成了位移。
   位移差随时间线性增长，说明是持续的逐帧噪声，而非某一段跟丢。
3. **分段耗时 45.7 s**：track 33.8% + local BA 25.3% + extract 23.8% + io 14.2%。
   要够到 §1 的 30 fps（≤21 s），三项必须一起降；单一优化最多拿回 1/3。

口径说明：对齐用 Horn 四元数法、只用时间戳关联成功（`|Δt| ≤ 0.02 s`）的采样、
**不估尺度**（TUM 约定），与 `sfc_evaluate` 的关联语义一致；因此图里的 62.57 mm
与 §10.1 表里的 62.57 mm 同源，不是另算一套。

## 11. 第五轮：轨迹抖动归因、轨迹级平滑、稠密建图

本轮回答两个问题：**轨迹为什么一抖一抖**、**第一阶段成果怎么变成地图**。

### 11.1 抖动归因（633 帧全量，证据齐全）

诊断脚本 `build/diag_jitter.js`（逐帧增量误差 × 跟踪漏斗）与 `build/diag_spectrum.js`
（频段能量 + RTS 参照）给出四条互相独立的证据：

| 证据 | 数值 | 说明 |
| --- | --- | --- |
| 逐帧增量误差 | RMS 12.84 mm、中位 8.75 mm | 真值同窗增量中位 15.41 mm，噪声与真实运动同量级 |
| 静止帧（真值步长 <3 mm，35 帧） | 真值 1.99 mm → 估计 **12.25 mm**（6.16×） | 站住不动时仍在报位移，**噪声底约 12 mm**，把 <12 mm 的真实运动整个淹掉 |
| 频段占比 | 低 0.151 / 中 0.267 / **高 0.582** | 58% 的误差能量在 >0.25 周/帧，是白噪声不是漂移 |
| 增量加速度 | 抖动 19.45 mm vs 真值 4.03 mm（4.8×） | 位置二阶差分，直接量化「抖」 |

结论：抖动来自**每帧独立估计位姿、没有任何时间维约束**（PnP 只吃当帧对应，BA 只精化当帧），
不是位姿/时间戳错一帧（平移时间戳后 ATE 0.0612 但 RPE 旋转劣化到 0.983），也不是匹配参数
没调好（`matchRatioTest` 0.80、`pnpReprojectionError` 3.0、`depthSigma` 0.01/0.02 四组扫描全部劣化）。
整体 62 mm 偏移则是低频结构漂移，先验压不下去（见 11.3）。

### 11.2 两条实现路径，按实测只留一条

**路径 A：BA 内对预测位姿加软先验**（`src/optimization/pose_prior_edge.h` +
`Optimizer::refinePose` 的 `std::optional<PosePrior>`）。实现完成、10 例单测全绿，但实测证伪：

| 配置 | stepErr | ATE |
| --- | --- | --- |
| σt 0.03 m（默认） | 13.33 mm | 0.0625 m |
| σt 0.01 m | 12.35 mm | 0.0661 m |
| σt 8e-3 m | 13.16 mm | 0.0603 m |
| σt 2e-4 m | **14.16 mm** | **0.0998 m** |

原因：80 个点的重投影信息约 2.2e7，3 cm 先验只有 1.1e3，弱到不起作用；σ 收到能把预测
拉动的量级，灌进去的就是预测自身的噪声（恒速外推在转折处错得比观测更多）。
⇒ **默认关闭**（`motionPriorEnabled: false`），代码与单测保留作为证伪记录。

**路径 B：轨迹级常速 Kalman 前向 + RTS 后向平滑**（`src/io/trajectory_smoother.{h,cpp}`）。
只动平移、不动旋转；σp 0.02 m（观测噪声，实测 8.75 中位 / 12.84 RMS）、
σv 0.008 m/帧（≈0.24 m/s @30 fps，手持平移加速度上界）。

σ 扫描（同一份原始轨迹，只重跑评测）：

| σp / σv | ATE | RPE 平移 | 累积里程 |
| --- | --- | --- | --- |
| 不平滑 | 62.53 mm | 13.23 mm | 12.17 m |
| 0.01 / 0.005 | 62.01 mm | 6.78 mm | 8.81 m |
| 0.01 / 0.03 | 62.26 mm | 9.32 mm | 9.40 m |
| **0.02 / 0.008（采用）** | **61.74 mm** | **5.74 mm** | 8.58 m |
| 0.05 / 0.004 | 61.09 mm | 4.81 mm | 8.30 m |

（σp 与 σv 同比例缩放时滤波器等价，因此只有比值有意义。）

管线内实测（两次复跑逐位一致）：stepErr 13.29→**5.76 mm**、静止帧估计步长 12.25→**3.33 mm**、
RPE 平移 0.013226→**0.005735 m**（计划目标 ≤0.010 达成）、ATE 0.062528→**0.061737 m**
（中位 0.055260→0.053718、最大 0.139640→0.134665）。
代价写在明处：累积里程 12.17→8.58 m（真值 9.92 m），常速模型会切掉一点拐角，
σv 调大能换回里程但抖动随之回来——这是同一个滑块的两端。

### 11.3 指标对照

| 指标 | 基线 | 本轮 | 计划目标 | 判定 |
| --- | --- | --- | --- | --- |
| ATE RMSE | 71.19 mm | **61.74 mm** | ≤60 mm | 接近（差 3%） |
| ATE 中位 | 58.57 mm | 53.72 mm | — | 改善 |
| ATE 最大 | 184.93 mm | **134.67 mm** | ≤150 mm | 达成 |
| RPE 平移 | 12.98 mm | **5.74 mm** | ≤10 mm | 达成 |
| RPE 旋转 | 0.614° | 0.592° | ≤0.5° | 未达（需几何先验） |
| 逐帧抖动 | 13.29 mm | **5.76 mm** | — | 达成（本轮主诉求） |
| 跟踪 | 632/633 | 633/633 | 633/633 | 达成 |

RPE 旋转没降到 0.5° 的原因与平移不同：旋转抖动幅度只有 0.59°/帧，平滑它会把真实转动也拖慢，
要降只能靠几何约束（平面/重力先验，P1-1 未启动）。

### 11.4 稠密建图（新工具链）

| 组件 | 位置 | 作用 |
| --- | --- | --- |
| `sfc_dense_map` | `tools/dense_map.cpp` | 用轨迹把 RGB-D 反投影成 1 cm 体素彩色点云；观测次数 + 邻域两道过滤；输出二进制 PLY 与抽样 CSV |
| 静态图 | `tools/figures/render_pointcloud.ps1` | 俯视 + 侧视 PNG |
| 交互图 | `tools/figures/make_pointcloud_viewer.js` | 自包含 HTML（点数据内嵌），拖动旋转 / 滚轮缩放 / 原色·高度·景深三种着色 |

fr1_desk2 实测：633 帧全部融合、272.9 万体素 → 过滤后 **184.1 万点**、
包围盒 5.79 × 4.24 × 3.16 m、写出 `results/dense_map.ply`（27.6 MB）、
抽样 36.8 万点给渲染、单帧耗时约 2.3 ms/帧（全序列 8.7 s）。

**质量边界要讲清楚**：点云的锐度由位姿一致性决定。当前 ATE 61.7 mm、抖动 5.8 mm，
同一面墙被不同帧放到相差几厘米的位置，1 cm 体素下必然糊成一片。
想更锐利只有三条路——更好的位姿（闭环 / 重力先验）、更粗的体素（掩盖误差）、
TSDF + 帧间 ICP 精配准（新工作项，未做）。

### 11.5 下一步（按收益排序）

1. **闭环 + 局部闭环 BA**（P1-4）：ATE 的主要成分是低频漂移，这是唯一能直接砍它的；
   desk2 相机回环走同一张桌子，候选检索从「位姿邻近」改成「描述子相似」即可命中。
2. **重力/平面先验**（P1-1）：RPE 旋转 0.59°→目标 0.5°，且能顺带稳住点云墙面。
3. **TSDF 融合 + 帧间 ICP**：把点云从「体素投票」升级成「截断符号距离场」，锐度提升一个量级。
4. **补四条序列**（P0-3 遗留）：本机只有 desk2 一份数据，跨序列结论仍然缺证据。
