# 交接文档：SFC-SLAM_v2 精度/吞吐优化（2026-11-30）

> 给下一个会话的接手人（人或 agent）。读完这页即可继续，不必翻历史对话。
> 仓库：`E:\forwork\FishBot\SFC-SLAM_v2`，分支 `main`，最新提交 `ed22511`。

---

## 1. 任务与验收口径

用户原始要求（一句话版）：**按 `docs/aegis/plans/2026-11-29-tracking-accuracy-and-throughput.md`
执行优化；必须给出可量化结果；效果不明显要自己重新分析原因并出新计划；遵守
CODE-RULES.md；做 git 提交管理；不许为改而改、不许打乱现有框架。**

计划书目标（desk2 全量 633 帧，R-028 口径：验收只认 633 帧全量）：

| 指标 | 目标 | 当前 | 达成 |
|---|---|---|---|
| 跟踪成功帧 | 633/633 | 633/633 | ✅ |
| ATE RMSE | ≤ 0.060 m | 0.104906 m | ❌ |
| RPE 平移 RMSE | ≤ 0.010 m | 0.014237 m | ❌ |
| 吞吐 | ≤ 63 s（10 fps） | Release 29.97 s（21 fps） | ✅ |
| LOST 可恢复 | 需要 | 未做（P3 未开始） | ❌ |

---

## 2. 环境与命令速查（踩过的坑都在这）

```bash
cd /e/forwork/FishBot/SFC-SLAM_v2

# 构建（唯一正确姿势；直接 cmake --build 会因缺 vcvars 报 C1083 找不到 <cmath>）
cmd /c "build\\tmp_build.bat"           # Debug → build/msvc
cmd /c "build\\tmp_build_release.bat"   # Release → build/msvc-release（首次 configure 见下）

# 单测
cd build/msvc && ./test_mapping.exe && ./test_optimization.exe && ./test_system.exe
# 或 ctest --test-dir build/msvc（9 个测试目标）

# 全量 633 帧（Release 约 30 s；Debug 约 15 min）
./build/msvc-release/sfc_slam_run.exe config/tum_freiburg1_desk2.yaml

# 评测
./build/msvc/sfc_evaluate.exe \
  /e/forwork/FishBot/rgbd_dataset_freiburg1_desk2/rgbd_dataset_freiburg1_desk2/groundtruth.txt \
  results/freiburg1_desk2_trajectory.txt --max-diff 0.02 --outlier 0.5 \
  --label NAME --out results/eval_NAME.json

# 80 帧快检（72 s，build/ 已被 .gitignore）
./build/quick80.sh <名字> ["可选 sed 表达式"]
```

- **Release 首次 configure 会卡在 vcpkg 拉 registry**，必须带
  `-DVCPKG_MANIFEST_MODE=OFF -DVCPKG_INSTALLED_DIR=E:/forwork/FishBot/SFC-SLAM_v2/vcpkg_installed`
  （`build/tmp_build_release.bat` 里已经写好）。
- 本机**没有 python**；改文件用 `edit` 工具或 `node -e`（**注意 bash 双引号里的反引号会被当命令替换**，一律用单引号包 node 脚本）。
- `CMakeLists.txt` 是 **CRLF**，patch 脚本先 `.replace(/\r\n/g,"\n")` 再写回。
- 数据集路径已写进 `config/tum_freiburg1_desk2.yaml`；`Output.trajectoryPath = results/freiburg1_desk2_trajectory.txt`。

---

## 3. 已经做完的事（含实测数据）

### 3.1 P0-2 分段耗时埋点（已提交 `ed22511`）

`src/system/stage_timings.{h,cpp}` 新增 `StageTimings` + `ScopedStageTimer`，
在 `system.cpp`（io / extract）、`system_frame.cpp`（track）、`system_mapping.cpp`
（fuse / triangulate / ba / cull / loop）逐段计时，`shutdown()` 打印占比表。
测试 `test/test_system_stage_timings.cpp`（4 例）。

Release 实测（633 帧，合计 29.6 s）：track 8.7 s(29.4%)、extract 8.6 s(28.9%)、
io 6.4 s(21.5%)、ba 4.8 s(16.2%)、cull 0.9 s、fuse 0.1 s、triangulate 0.1 s。
Debug 下 track 占 74.7%（1158 ms/帧）——**以前的「17 min 慢」主要是 Debug 编译选项，不是算法**。

### 3.2 吞吐：Release 构建（已提交）

Debug 926.94 s → Release **29.97 s**（19–30×），轨迹与 Debug **逐位一致**。
计划书的 10 fps 目标达成，实测 21 fps。**没有改一行算法就拿到了。**

### 3.3 P1-1 深度融合（已实现、已判死、默认关，已提交）

`MapPoint::foldDepthObservation()`（1/n 运行平均）+ `src/mapping/local_fuse.cpp`
的深度门。80 帧快检 RPE −11%、中位 −21%，看似有效；**633 帧全量在第 167 帧崩**
（`PnP 内点 17 → 5 → 连续 3 帧失败 → LOST`），只写出 167 行。

根因：融合每挂一条观测就把点沿「相机中心→点」射线挪 1/n 步，密集挂接时点沿表面
缓慢爬行；短序列把它误判成精度提升，长序列累积到第 167 帧把 PnP 内点打光。

结论与开关：`src/system/module_configs.cpp` 的 `kFoldMeasuredDepthIntoPointPosition = false`，
注释里写清 A/B 数字与「短序列会骗人」。**不要再直接开它**；要做必须换成
BA 里的深度先验边（残差 = 深度 - 预测深度），而不是点位置平均。

### 3.4 P2 闭环（已实现、已实测、默认关，**未提交**）

三个新单元（全部有 Doxygen 注释、函数 ≤60 行）：

- `src/mapping/loop_detector.{h,cpp}`：候选 = 相机中心距离 ≤ 1.0 m 且编号差 ≥ 15 的
  历史关键帧；比值匹配（Hamming 80 / ratio 0.90）+ 用候选帧自己观测的 3D 点做
  `cv::solvePnPRansac`（mapping 加链了 `opencv_calib3d`）；内点 ≥15、内点比 ≥0.20、
  漂移 ≥0.03 m 才认。
- `src/optimization/pose_graph.{h,cpp}`：g2o `VertexSE3` + `EdgeSE3`，锚定首帧。
- `src/mapping/loop_closure.{h,cpp}`：按帧增量搬位姿与地图点。

测试 7 例（`test_optimization_pose_graph` 3、`test_mapping_loop_closure` 3、
`test_mapping_loop_detector` 4 —— 合计 10 例，见 CMakeLists 注册）。

633 帧全量实测：

| 配置 | ATE RMSE | RPE 平移 RMSE | RPE 旋转 RMSE | 关键帧 | WALL |
|---|---|---|---|---|---|
| 基线 | 0.104906 | 0.014237 | 0.784735° | 98 | 48.95 s |
| 闭环 + minDrift 0（26 次回写） | 0.100219 | 0.018904 | 1.076517° | 99 | ~50 s |
| 闭环 + minDrift 0.03（21 次回写） | 0.103402 | 0.019601 | 1.088367° | 99 | 44.68 s |

**净收益为负**：ATE 只压 1–4.5%，RPE 顶高 33–38%。机制：位姿图按单条闭环边把整图
（97 帧 / 5.2 万点）重排，而地图点只能按「参考帧」增量搬一次，重排后地图与后续帧
跟踪不自洽，逐帧抖动放大；抖动按随机游走累积回 ATE，吃掉全局收益。
故 `ModuleConfigs::loopClosureEnabled = false`（注释含上表数字），代码与测试全部保留。

---

## 4. 当前工作树状态（**接手第一件事**）

`git status` 的未提交改动：

```
 M CMakeLists.txt                        # 加闭环源文件 + opencv_calib3d + 3 个测试
 M debug.txt                             # 运行时产物，忽略
 M src/system/module_configs.cpp         # 闭环常量 + fillLoopClosureConfigs + makeOptimizerConfig
 M src/system/module_configs.h           # loopDetector / loopClosureEnabled=false / poseGraph + 声明
 M src/system/stage_timings.{h,cpp}      # 加 loopMillis（第 8 段）
 M src/system/system.cpp                 # Impl 里构造 loopDetector
 M src/system/system_impl.h              # loopDetector 成员 + runLoopClosure 声明
 M src/system/system_mapping.cpp         # runLoopClosure（剔除之后调用）
?? src/mapping/loop_detector.{h,cpp}
?? src/mapping/loop_closure.{h,cpp}
?? src/optimization/pose_graph.{h,cpp}
?? test/test_mapping_loop_detector.cpp
?? test/test_mapping_loop_closure.cpp
?? test/test_optimization_pose_graph.cpp
```

**注意一次事故**：改 `src/system/module_configs.h` 时 node 锚点算错（用了
`lastIndexOf("\n\n")`）把整个 `ModuleConfigs` 结构体删了，已 `git checkout` 恢复并
重新用 `edit` 补回三个字段 + `makeOptimizerConfig` 声明。**刚补完，尚未编译验证。**

### 立刻要做（按顺序）

1. `cmd /c "build\\tmp_build.bat"` → 期望 `[cmake exit] 0`（上一次构建被中断，未验证）。
2. `cd build/msvc && ./test_mapping.exe && ./test_optimization.exe && ./test_system.exe`
   → 期望全绿（闭环 10 例 + 原有 9 目标）。
3. 跑一次默认配置 633 帧（闭环默认关），确认轨迹与基线**逐位一致**
   （ATE 0.104906 / RPE 0.014237 / 98 关键帧）——这是「闭环代码零影响」的自证。
4. `git add -A && git commit`（建议信息：
   `feat(loop): P2 闭环检测 + 位姿图 + 地图回写（默认关，RPE 回归 +38% 已记录）`）。
5. 写复分析计划 `docs/aegis/plans/2026-11-30-....md`（见下节）。
6. `rules_update` 记录三条新约定（见 §6）。
7. 给用户交付对照表 + 达成情况 + 下一步。

---

## 5. 复分析结论（这才是下一步的方向）

**ATE 的主因不是漂移，是逐帧抖动。** 证据链：

- GT 每帧位移中位 15.8 mm，而 RPE 平移中位 9.9 mm / RMSE 14.3 mm → 单帧增量误差
  达位移的 62%；相机系分解（x 7.98 mm / y 9.16 mm / z 7.54 mm，均值≈0）→
  各向同性零均值抖动。
- 逐帧绝对误差 0.118 → 0.383 → 0.214 m（绕桌一圈回原点），**有界不累积** → 不是漂移。
- 误差按随机游走累积：σ_step ≈ 8–14 mm × √630 步 ≈ 0.1–0.2 m，正好是 ATE 的量级。
  **所以把 RPE 减半，ATE 就会减半。**
- 局部 BA 后 chi2/观测 ≈ 1.07（残差 RMS ≈1 px），几何自洽到 1 像素；理论标尺下
  300 内点的位姿误差应 ≈0.09 mm / 0.006°，实测 8 mm / 0.46° 高出 80 倍 →
  误差来自**大量错误对应**或**地图点位置偏差**，不是像素噪声、不是畸变、不是时间同步。
- 已排除：RGB/深度时间戳错配（拟合只解释 1.2% 方差，`build/diag_sync.js`）、
  畸变模型（数据集 intrinsics 本身零畸变）、融合半径（4→8 px 只 −2.8% 且旋转变差）、
  局部 BA 放开最新帧（无深度先验时 gauge 漂到 1.7 m，必须钉住，见
  `src/mapping/local_ba.h:31` 的 `pinNewestKeyFrame = true` 与注释）。

### 新计划建议（按性价比排序，写进 2026-11-30 计划书）

- **P-A（最高优先）跟踪侧提质，目标 RPE 减半**：
  - A1 比值检验 + 双向匹配：`src/tracking/projection_match.cpp:35-77` 的
    `matchWithinRadius` 只取「半径内描述子最近的一个」，无 Lowe 比值、无双向校验；
    内点/对应只有 0.53，说明近一半对应落在 4 px 外。加 ratio 0.75–0.85 + 反向唯一性。
  - A2 用实测深度做 PnP 的深度残差项（把 RGB-D 用起来），或直接把深度作为
    BA 的点先验边（这也是 P6 回写后重新三角化/局部 BA 的前置）。
  - A3 关键帧策略与内点集：`keyFrameMaxTrackedRatio = 0.9` 偏松，关键帧太密
    （98 帧 / 633 帧）。
- **P-B 吞吐再优化**（已达标，非优先）：Release 下 track 29.4% + extract 28.9%，
  可上 ORB 参数/多线程提取；io 21.5% 可预读。
- **P-C 闭环复活**（在 P-A 之后）：回写后重新三角化 + 局部 BA（计划书 P6），
  否则必然重演 RPE +38%。

**不要重复的弯路**：80 帧快检不能当验收（折平均在 80 帧「改善 11%」、全量崩）；
闭环候选不要再用外观哈希签名（实测 97 个关键帧全 0 候选，ORB 换视角翻十几个 bit）。

---

## 6. 需要 `rules_update` 的新约定

1. **闭环候选选型**：用相机中心空间邻近 + PnP 几何校验，不用外观哈希签名（附实测：0 候选）。
2. **闭环回写默认关闭**：单闭环边重排整图会放大逐帧抖动，实测 ATE −1.4% / RPE +37.7%；
   复活前提是回写后重新三角化 + 局部 BA。
3. **世界点搬动公式**：`delta = new_pose * se3Inverse(old_pose)`；
   `se3Relative(old,new)` 是帧间相对位姿，用它搬世界点会把旋转绕错中心（实测只搬 0.0199 m 而非 0.2 m）。
4. **短序列不可作验收**（已有 R-028 覆盖 633 帧，可在此条下补一句折平均的判例）。

---

## 7. 关键文件索引

| 关注点 | 位置 |
|---|---|
| 局部建图流水线 | `src/system/system_mapping.cpp`（融合→三角化→BA→剔除→闭环） |
| 闭环编排 | `src/system/system_mapping.cpp` 的 `runLoopClosure` |
| 跟踪/匹配 | `src/tracking/tracker.cpp:246-302`、`src/tracking/projection_match.cpp:35-77` |
| PnP | `src/tracking/pnp_solver.cpp:78-120` |
| 局部 BA / 锚点 | `src/mapping/local_ba.{h,cpp}`（`pinNewestKeyFrame`） |
| 优化后端 | `src/optimization/g2o_optimizer.cpp`（Huber delta 单位是**像素**，不是归一化残差） |
| 配置入口 | `src/system/module_configs.{h,cpp}`（常量即配置，不读 yaml） |
| 计划书 | `docs/aegis/plans/2026-11-29-tracking-accuracy-and-throughput.md` |
| 诊断脚本 | `build/diag_rpe.js`、`diag_bins.js`、`diag_axis.js`、`diag_abs.js`、`diag_sync.js`（均在 `build/`，不入库） |
| 结果产物 | `results/`（`eval_baseline.json`、`eval_loop_final.json`、`run_*.log`，不入库） |

---

## 8. 一句话现状

吞吐目标已达成（19–30×，Release 29.97 s）；精度两项未达成，且已用数据证明
**主因是逐帧抖动而非漂移**；P1-1 深度融合与 P2 闭环都实现、测试、实测量化后
判定为负收益并默认关闭（代码保留）。下一步应当打跟踪侧 RPE，而不是继续加
全局优化器。
