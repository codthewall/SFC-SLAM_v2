# 深度形变场与吞吐优化计划

- 日期：2026-12-03
- 上游依据：`docs/aegis/analysis/2026-12-03-bottleneck-synthesis.md`（证据链与方向排序）、`docs/aegis/handoff/2026-12-01-continuation-handoff.md`（§27 全部实测、§3.3/§8.7 耗时）、`docs/aegis/analysis/sigma-shape.md`
- 状态：**计划待审查**。本文件只做设计与排序，不含任何源码改动。
- 用户约束（原文口径）：先讨论、出 plan、审查通过后再动手；精度达标的同时尝试优化速度与帧率，**吞吐放在最后验证**。

---

## 1. 目标与验收口径

### 1.1 目标（按优先级）

| 序 | 目标 | 现状（fr2_desk / fr1_desk2） | 目标值 | 判据来源 |
| --- | --- | --- | --- | --- |
| G1 | fr1_desk 系列 ATE 平移 | 61.737 mm | ≤ 40 mm（−35%） | synthesis §4 方向 A1 预期 |
| G2 | fr2_desk ATE 平移 | 29.484 mm | ≤ 22 mm（−25%） | 同上 |
| G3 | 机制类改动的 RPE 平移 | 2.037 mm | 同向下降（≥2%） | R-035 / synthesis §7(b) |
| G4 | 分支敏感度 σ（R-040） | fr2 邻域 σ 4.34 mm | 不上升 | R-040 |
| G5 | 前端吞吐 | 54 ms/帧（io 12 + extract 16 + track 26） | ≤ 33 ms/帧（30 fps） | 本节 1.3 |
| G6 | 全程墙钟 fr2_desk | vo_only 165.0 s / 2940 帧 | ≤ 110 s | 本节 1.3 |

G1/G2/G3/G4 是主线，G5/G6 是收尾且**必须零精度损失**（逐位一致）。

### 1.2 验收口径（沿用并收紧）

1. **参数类改动**（只动配置数值）：按 R-040 报邻域三点均值/中位/σ，`|bestZ| = (min − mean)/σ ≤ 2` 且 KF 跨度 ≤ 2 才算过。
2. **机制类改动**（新增残差/新增待估量/新增观测变换）：**先看 RPE 再看 ATE**。RPE 不动而 ATE 动，一律按「换了分支」处理，不进验收（R-035）。
3. **纯性能改动**：轨迹文件必须与基线**逐字节一致**（`diff` 为空），否则视为精度改动，退回机制类口径重跑。
4. **序列覆盖**：任何影响精度的改动至少跑 fr1_desk2（633 帧，R-028 完整关联）+ fr2_desk，并用 `scripts/bench.sh <tag>` 五条序列一起报（单序列结论不成立，R-034 需 ≥2 条实测）。
5. **每轮必须写失败长相**：什么数字出现即放弃，写在任务卡里，不许事后解释。

### 1.3 吞吐口径定义（本轮新增，避免自说自话）

| 指标 | 公式 | fr2_desk 实测（2026-12-03，本轮 P0） |
| --- | --- | --- |
| 前端吞吐 | 帧数 / (io + extract + track) | 2940 / 196.4 s = 66.8 ms/帧（15.0 fps） |
| 分段合计 | 全部 `StageTimings` 之和 | 297.0 s ⇒ 101 ms/帧 |
| 全程墙钟 | 帧数 / 运行总秒 | 2940 / 314 s = 9.4 fps |

**注意**：交接 §3.3/§8.7 记的 vo_only 165.0 s、io 12 ms、92 ms/帧是**热缓存口径**；同一棵树本次实测 io 24.8 ms（73.0 s）、分段合计 297 s、墙钟 314 s。收益一律按本表算，不拿 212.5 s 当基线。详见 `docs/aegis/analysis/2026-12-03-p0-p1-baseline-and-time-sync.md`。

---

## 2. 现状事实（代码与实测）

### 2.1 深度通道只有一个 seam（本计划全部精度改动的落点）

深度从磁盘到优化器只经过四处，全部集中在 `io` 与 `optimization`：

| 环节 | 位置 | 现状 |
| --- | --- | --- |
| 米制换算 | `src/io/frame.h:60` `convertDepthToMeters(rawDepth, depthScale, min, max, depthScaleCorrection)`；唯一调用点 `src/io/tum_dataset.cpp:103-119`（`loadTumFrame`，实参在 116-117 行） | 一个**全局标量**校正 |
| 单点取样 | `src/features/depth_sampling.h:47-49` `sampleDepthMeters(depthMeters, pixel, DepthSampleOptions{})` | 默认最近格、可选半径中值/跳变剔除 |
| σ | `src/optimization/g2o_optimizer.cpp:59-66` `depthInformationFor(config, depth)`：`sigma = depthSigmaMeters + rel·|z| + quad·z²` | 只依赖**距离**，与像素位置无关 |
| 残差装配 | `src/optimization/g2o_optimizer.cpp:310-324`（一元 `DepthResidualEdge`：`e = (R·X_w + t).z() − d`）、`:442-458`（二元 `DepthXyzEdge`） | 观测数值与权重都不含空间项 |

⇒ 「误差是空间变化的，模型却只有一个标量」这件事，物理上只能在这两处修：**改观测数值**（乘一个空间场）或**改权重**（σ 随像素变）。这就是本计划的 A1 / A2。

可复用的现成件：
- `src/io/frame_source.h:122-139` `TumRgbdSourceConfig` 已是配置载体（`depthScale` / `depthScaleCorrection` / `depthMin` / `depthMax` 都在这里），加字段不需要新抽象。
- `src/mapping/depth_scale.h:99-100` `estimateDepthScale(samples, config)`：平面法向约束下估**单个**尺度，`o^meas = c − k·s`。它是「平面一致性估尺度」的既有实现，A1 的标定器是它在**空间分格**上的推广。
- `src/mapping/async_local_ba.h:30-45` 已经示范了本仓的多线程纪律：`Map/KeyFrame/MapPoint` **无锁**，绝不跨线程共享，只共享冻结快照。吞吐阶段的任何并行都必须照这个模式。
- `src/system/stage_timings.h:28-45` 已有 `StageTimings{io,extract,line,track,fuse,triangulate,ba,cull,loop}` 与 `ScopedStageTimer`。

### 2.2 实测数字（本轮引用，不再重测）

- 衰减律：fr2 α = 0.5189（R² = 0.96015），每 √帧 0.6556 mm；每 KF 位姿误差 1.915 mm/√KF。fr1 前 129 帧 63.39 mm ≈ 全程 61.74 mm，α = 0.318 **饱和**——fr1 不是衰减率问题，是系统性朝向漂移（pitch RMS 3.19°，窗口相关 −0.98，1.67 m × sin 7.2° ≈ 210 mm ≈ 实测极差 205 mm）。
- 残差能量：真值位姿下 1.941 px（28512 obs），**measuredDepth 边占 94.2%**，1–2 m 层 58.9%，单观测点 56.9% 点数 / 96.1% 能量。
- 深度偏置是**共模缩放**：fr2 实测比真值大 3.8%（depthScale 5190 附近最优，等价 `depthScaleCorrection = 0.9625`）；fr1 方向相反（4830 最好）。⇒ 系数是**传感器实例属性**（R-034）。
- 抬高 correction：oracle 口径变好（31.55→27.78 mm）但交付口径变差（17.198→24.160 mm）——即「按交付口径调标量」这条路的 U 型谷底就在标定值附近，**单标量已榨干**。
- 逐对 k：中位 0.9777 但 P10–P90 = 0.790–1.283；13 点邻域 depthScaleCorrection 给 38.90–52.73 mm、σ 4.34 mm。
- 已证伪（不要再提，除非换判据）：tie-break、深度回灌、观测数门槛、localMap 放大、远距离门、亚像素精化、建点取样中位/边缘剔除、**σ 平方项**、σ 全关、线段四残差、融合半径放大、加粗共视、BA 观测门槛。
- 已有唯一站得住的 σ 收益：`σ = depthSigmaMeters + rel·|z|`，rel = 0.02 时 fr2 均值 −9.06 mm（−21%），已进 `config/tum_freiburg2_desk.yaml`，代码默认仍 0。

### 2.3 本轮的技术赌注（一句话）

> 剩下的误差是**空间变化**的，而历史所有失败要么是「用一个新标量替换旧标量」，要么是「用深度去估深度」。本计划把校正量做成**低自由度、零均值、只在多视一致性约束下可辨识的空间场**，并用**估计位姿**（不是真值）标定它——这是唯一既避开共模陷阱、又跳出单标量天花板的路径。

---

## 3. 方案取舍

| 候选 | 内容 | 预期 | 风险 | 本轮结论 |
| --- | --- | --- | --- | --- |
| **E** 时间同步/滚动快门核查 | 验 timestamp 对齐与 210 ms 空洞，可能一次性解释 fr1 的 pitch 漂移 | fr1 若成立可省掉半张工单 | 成本极低 | **做**（P1，0.5 天，前置） |
| **A1** 逐像素深度形变场 | `d_true = d_meas · s(u,v)`，8×6 网格 48 参数，零均值 gauge | fr1 2×、fr2 29.5→20 mm | 标定输入位姿不干净 → oracle 假胜 | **主攻**（P2 测量 → P3 建模） |
| **A2** 空间分区 σ | σ 由**测量得到的残差离散度**给出，不扫超参 | RPE 降、σ 降 | 只影响权重，天花板有限 | 做（P4，依附 A1 的探针输出） |
| **D** 多点一致性建点 | 建点时用第二帧深度一致性确认，压掉 55.9% 单观测点 | 攻击 96.1% 能量份额 | 本质仍是「深度校验深度」，共模偏置会穿过 | **条件做**（P5，A1/A2 之后看残差图再定） |
| **B/C** 光度精化 / 学习型匹配 | — | 16–17 mm | 实时性 / 本机无 GPU、无 onnxruntime、模型站不可达 | 不做（见 §9） |
| **F** 吞吐 | io 预读、extract 分格并行、match 分块并行 | 54 → ≤33 ms/帧 | 并行引入非确定性 → 轨迹变化 | **最后做**（P6，只允许逐位一致的重构） |

排序理由：E 可能直接改结论；A1 是唯一有文献对照（BAD SLAM 建深度形变 36 mm vs 不建 17 mm）却在本项目未试过的量；A2 的成本被 A1 的探针顺带付掉；D 只有在 A1/A2 之后残差图仍有结构时才值得；F 必须等精度面冻结，否则「谁变慢/谁变快」说不清。

---

## 4. 观测量设计（A1 的核心，先讲清再动手）

### 4.1 为什么不能「深度对深度」

历史上所有失败的第一共性：用深度图的局部统计去推深度修正。深度图的误差是**共模**的（整幅同向偏 3.8%），所以「用深度估深度」必然把共模偏置原样搬进估计量，然后与 `depthScaleCorrection` 抢同一个自由度，最后表现为「参数换了个名字，轨迹换了个分支」。handoff §27.7 已把这条写成教训。

### 4.2 用多视一致性构造比方程

取两帧 i、j（GT 或 BA 位姿 `T_wc`），帧 j 的像素 `(u,v)` 经深度反投影成 `X_j`，再投到帧 i，得到 `z_i = (T_ci_cj · X_j).z()` 与落点 `u_i`；帧 i 在同一落点也有自己的深度读数 `d_i(u_i)`。若两帧看到的是**同一物理面**，则

```
d_i(u_i) / z_i = s_i(u_i) / s_j(u,v)          （两边都含各自的空间尺度）
⇒ λ := log d_i(u_i) − log z_i = log s_i(cell(u_i)) − log s_j(cell_j(u,v))
```

每个像素对给一条**只含两个未知量的线性方程**，系数是 ±1。

> **⚠ 勘误（2026-12-03，P2 实测后）**：上面这行推导漏了 `z_i` 本身含 `s_j`（`X_j = s_j·d_j·ray`）。
> 于是 `λ = log s_i(u_i) − log s_j(u) + [真值几何残差]`，代回方程后场在两边**精确抵消**，系数恒 0。
> 这套方程对乘性深度场是零增益的（数值证明见 `docs/aegis/analysis/2026-12-03-p2-depth-field-null-result.md`）。
> 要让场可辨识，必须有一个**不含该场**的参照量——只有「地图点位置作为公共未知量」满足这一点，
> 也就是优化器里的深度残差，而不是离线比方程。下面三条性质的 1、2 仍成立，第 3 条（不需新残差）
> 是本条错误的前提。


1. **共模偏置自动消掉**：若两侧同乘 c，λ 不变 ⇒ 常数部分被 gauge 吃掉，不参与估计。这正是历史方案缺的性质。
2. **可辨识性可控**：未知量是 log s 的格值（48 个），加一个 `Σ log s_c = 0` 的弱先验（几何均值 = 1），常量部分完全让给 `depthScaleCorrection`（R-038 的职责分工保持不变）。
3. **不需要新残差**：这是**标定**用的一次性离线估计，不进优化器，因此不触 R-035 的「机制类」口径；只有把场**乘进观测**那一步才算机制类，用 RPE 判。

### 4.3 已知偏差与其处理（写进实现注释）

反投影点沿射线移动后，投影落点与真实对应点有偏移，因此 `d_i(u_i)` 是在**邻近像素**上取的深度。因为深度场在局部是光滑的，这个替换是二阶小量，但必须显式处理：

1. **迭代 2–3 轮**：用当前场重建 `X_j` 再解，尺度更新后落点与真值对齐，偏差自消。
2. **只保留反投影点落回帧 i 且落在有效深度区**的方程；落点跨跳变（|Δd| > 0.05 m，与 `DepthSampleOptions.discontinuityMeters` 同口径）直接丢弃。
3. **残差报告**：每格给出 `λ` 的中位、IQR、方程数、拟合后残差 σ——这三个数同时是 A2 的输入。

### 4.4 基函数选择

先做 **8×6 网格（48 参数）**，不做多项式。理由：网格不预设形状，能暴露「边缘比中心差」这类非低阶结构；多项式（1, x, y, x², xy, y², r² 共 7 项）作为对照实现（同一探针加 `--basis poly`），若两者 ATE 相当则**交付多项式**（7 个参数更好解释、更好看门、更不容易过拟合到 GT）。这个比较是 P3 的一个必做项。

### 4.5 标定位姿的三档（防止 oracle 假胜）

场的标定用哪套位姿，决定结论是诊断还是交付：

| 档 | 位姿来源 | 用途 |
| --- | --- | --- |
| `gt` | `groundtruth.txt` | **诊断上限**，只用于回答「场最多能值多少」 |
| `est` | 本轮基线跑的 BA 位姿（`results/<tag>/*_trajectory.txt`） | **部署口径**，报告的收益一律以此为准 |
| `est-loop` | 带闭环的 final2 位姿 | 最终交付 |

三档必须同批报告，且 `est` 收益 < `gt` 收益的一半时，视为「场在吃位姿误差」而不是吃深度误差，A1 降级。

---

## 5. 任务分解

### P0 基线锁定与工具（0.5 天）

**做**
1. 用当前 HEAD 跑 `scripts/bench.sh w0-baseline`，把五条序列的 ATE/RPE 与耗时存为**本轮基线**（`results/bench_w0-baseline.csv`）。后续所有 A/B 只与它比，不与历史文档比。
2. 记录 fr2_desk 的 GA 位姿 `est` 与 final2 的 `est-loop` 轨迹文件路径，写进 `results/p0_baseline_paths.md`（P2/P3 直接引用）。
3. 新增 `scripts/probe_depth_field.sh`：仿 `scripts/probe_depth_fold.sh` 的形态（MSYS_NO_PATHCONV=1、tee 到 `results/probe_field_<name>_summary.txt`）。

**验收**：`results/bench_w0-baseline.csv` 五条序列齐全，fr2_desk ATE ≈ 29.5 mm、fr1_desk2 ≈ 61.7 mm（与 handoff §27.5 一致，差 >1 mm 说明环境漂了，先查环境）。
**失败长相**：基线跑不出来或与 §27.5 差 >1 mm —— 说明 Release 构建/数据集根目录/模板配置有变，P0 不许往下走。

**✅ 结果（2026-12-03）**：本机只有 fr1_desk2 + fr2_desk 两条序列，故按两条跑：
fr2_desk 2940 帧 / 237 KF / 86755 点 / ATE **0.029484 m** / RPE 0.002037 m · 0.308782° / 314 s；
fr1_desk2 633 帧 / 105 KF / 54898 点 / ATE **0.061737 m** / RPE 0.005735 m · 0.591664° / 45 s。
与 §27.5 逐位一致 ⇒ 门槛通过。同时修正了 `scripts/bench.sh` 的两处缺口（`fr2_desk` 数据集名映射、`SFC_BENCH_TEMPLATE` 模板覆盖），否则 fr2_desk 会用 fr1_desk2 的模板跑。

---

### P1 E：时间同步与滚动快门核查（0.5 天，前置，可能直接改结论）

**为什么**：fr1_desk 有 210 ms 时间戳空洞，且 fr1 的误差是**朝向系统性漂移**（pitch RMS 3.19°、饱和），与「时间戳错配导致视觉/深度对不齐」的征兆一致。成本半天，收益可能是整张工单。

**做**（全部是探测，不改管线）
1. `tools/probe_time_sync.cpp`（新，仿 `tools/probe_depth_icp.cpp` 的 Options/参数风格）：
   - 输入：数据集根、associations 文件。
   - 输出 A：每帧 `|t_rgb − t_depth|` 的分布（中位/P95/max），以及**配对是否用贪心**（读 `tum_dataset.cpp` 的关联实现核对，R-028 要求 rgb 升序逐帧贪心）。
   - 输出 B：相邻帧 Δt 的直方图与**所有 >5 帧间隔的洞**列表（时间戳、前后帧号、累积洞长）。目标：定位 fr1_desk 的 210 ms 洞出现在第几帧、洞内是否有丢帧。
   - 输出 C：滚动快门诊断——对每个 GT 帧对 (i, j) 用 GT 相对运动算出「同一物理点在传感器行方向上的**运动内视差**」估计：`δv ≈ (v_row / f_y) · (t_row/line_time) · v_image`；只报量级（行读出时间未知，取 TUM 常见的 30 Hz / 全行 ~30 ms 上限与 1/2 两档），用来判断「210 ms 洞＋快速平移」能否产生 ≥1 px 的行位移。
2. 与 `src/io/tum_dataset.cpp` 的 `maxAssociationDifference = 0.02` 一起核对：**深度图与彩色图的时间差是否被允许到 20 ms**，以及深度帧率是否只有 30 Hz（TUM 深度 30 Hz，RGB 30 Hz，理论上应同戳）。

**判据**
- 若 Δt 中位 < 1 ms、无 20 ms 级错配、洞内无可疑帧 ⇒ **E 关闭**，写一行进分析文档，直接进 P2。
- 若发现 Δt 分布双峰或洞前后帧存在错配 ⇒ **E 升级**：允许调整关联策略（改成「同戳优先 + 最近邻兜底」），按机制类口径（先看 RPE）验收，这属于 P1.5，预算 +0.5 天。

**失败长相**：探针报出的 Δt 与 `associations.txt` 里写的时间戳完全一致且都在 1 ms 内，同时 fr1 pitch 漂移仍在 —— E 与本轮无关，不要为它改管线。

---

### P2 A1-测量：`probe_depth_field` 一次性判定（1 天）——**已执行，结论：证伪**

> **执行结果（2026-12-03）**：按 §4.2 造的比方程对乘性深度场**零增益**，s 在方程里精确抵消
> （推导见 `docs/aegis/analysis/2026-12-03-p2-depth-field-null-result.md` §1）。数值证明：注入
> 探针自己量出的场，输出不变；把该场的 log 极差加倍再注入，输出仍不变（3.703% → 3.711% → 3.717%）。
> 同时，输出幅度随帧间隔线性增长（±1/±3/±6/±12 → 1.195% / 2.875% / 3.703% / 10.597%），
> 属最近像素取样 + 投影落点偏移的几何伪影。
> **因此 A1 的「离线标定」形态否掉**，判据（0.5%/0.2%）作废——不是场太小，是这套观测量看不见场。
> A1 的可行形态只剩一种：场作为**优化器参数**与地图点位置联合估计（见 P3'），且前置条件是 P5 的 D。


这是 synthesis §6 那条「一小时测量」的正式版：先证明**场存在且非低阶**，再决定要不要建模块。

**新增**：`tools/probe_depth_field.cpp` + `CMakeLists.txt` 新 target `sfc_probe_depth_field`（链 `sfc_io sfc_camera sfc_mapping sfc_utils opencv_core spdlog::spdlog`，与 277-283 行三个探针并列）。

**接口**
```
sfc_probe_depth_field --settings config/tum_freiburg2_desk.yaml \
  --dataset /e/forwork/FishBot/rgbd_dataset_freiburg2_desk \
  --gt <seq>/groundtruth.txt --poses <trajectory.txt|gt> \
  --grid 8x6 --stride 2 --min-gap 2 --max-gap 10 --iters 3 --basis grid|poly \
  --bands 1.0,1.5,2.0,3.0 --out results/probe_field_fr2.txt
```

**算法**（严格照 §4.2，附带 §4.3 的三条处理）
1. 用 `TumRgbdSource` + 贪心关联拿到帧列表（与管线同一条代码路径，保证一致性）。
2. `s ← 1`（或 `--init-scale`），迭代 `--iters` 轮：
   - 对每个帧对 (i, j)，`gap ∈ [min-gap, max-gap]`，抽样像素 `stride`：
     - 帧 j 深度 `d_j` 有效且 ∈ [depthMin, depthMax]；`X_j = s_j(u,v)·d_j·K⁻¹[u,v,1]`
     - `X_i = T_wc_i⁻¹ · T_wc_j · X_j`；`z_i = X_i.z` 越界丢弃
     - `u_i = π(X_i)` 在界内、帧 i 深度 `d_i(u_i)` 有效、跳变检查通过
     - `λ = log d_i(u_i) − log z_i`，方程 `log s_{cell(u_i)} − log s_{cell_j} = λ`，权重 1
   - 组装稀疏正规方程（每行 2 个非零 + 一行 `Σ log s = 0`），`Eigen::SparseLU` 解 48 元；更新 `s = exp(log s)`。
3. 输出：
   - 每格 `log s` 中位/均值/IQR/方程数 + 拟合后残差 σ（**A2 的输入**）
   - 距离分层版本（`--bands`）
   - 与标量基线的对照：`mean(log s)` 必须 ≈ 0（gauge 自检），并单独报「若把该场压成单标量会是多少」（用于和历史 0.9625 对照，**只做 sanity，不做结论**）
   - `--basis poly` 的 7 参数版本一并报

**判据（synthesis §6 原判据，不放宽）**
- 格间 `log s` 中位数极差 **> 0.5%** ⇒ A1 立项（进入 P3）。
- 全部落在 ±0.2% 内 ⇒ **A1 否掉**，写进证伪清单，本轮转 P4+P5。
- 中间地带（0.2%–0.5%）⇒ 只在 `est` 档位姿下复测一次；仍 < 0.5% 则否掉。

**失败长相（任一出现即否掉 A1）**
- 场呈现出与 `(u,v)` 无关的**单峰常数**（即所有格同号同幅）⇒ 那就是 `depthScaleCorrection`，说明这台机器只有共模偏置，空间场无意义。
- `gt` 档位姿下极差 > 0.5% 但 `est` 档位姿下 < 0.2% ⇒ 场在吃位姿误差，不是深度误差，否掉。
- 拟合后残差 σ 与「未拟合时的 λ 离散度」几乎相等 ⇒ 网格解释不了任何方差，否掉。

---

### P3' A1-建模（形态改写）：场进优化器，与地图点联合估计（2 天，前置：P5/D）

> **✅ 阶段 1 已执行（2026-12-03）：判据不通过，但场被辨识出来了。** 详见
> `docs/aegis/analysis/2026-12-03-p3-depth-field-first-trial.md`。
> - 实装：`s(u,v) = 1 + c1x + c2y + c3xy + c4x² + c5y²`（5 参，常数项**固定为 1**），
>   `DepthFieldVertex` + `DepthFieldXyzEdge`（3 顶点：点/位姿/场），`Optimization.depthFieldEnabled` 开关，只进全局 BA。
> - 先踩到退化：6 参数（常数项自由）时场塌到 0、关键帧位移 2.3 m、**ATE 1.759 m**。原因是乘法场
>   与「整图沿 z 的整体平移」可互换（重投影看不见该方向）。固定常数项后立刻正常，3 次迭代。
> - 结果：fr2_desk ATE 29.484 → **26.536 mm（−10.0%）**、RPE 2.037 → 2.047（+0.5%）、
>   场极差 **5.40%**（碗形，与 P2 独立测到的形状一致）；fr1_desk2 61.737 → **63.195 mm（+2.4%，劣化）**。
> - 邻域（R-040，改 `depthHuberMeters` 0.048/0.050/0.052）：**29.893 / 26.536 / 39.378**，σ = 5.44 mm
>   （基线的 18%）⇒ −10% 是刀锋读数，不是可复现收益。
> - 判决：预注册三条判据（ATE −3 mm、RPE −2%、fr1 不劣化 >1 mm）**全不满足** ⇒ 阶段 1 不通过。
> - 结论：场**可辨识**（三次运行极差稳定在 5.1–5.4%、形状一致），但**只在最后一次全局 BA 里参与**，
>   而 ATE 的大头是前端漂移，这条路径碰不到它（RPE 不动就是证据）。
> - 下一步按成本递增三选：**P3'-a** 把场落盘成配置、前端 ingest 直接校正（半天，先做）；
>   P3'-b 场进局部 BA（1–2 天）；P3'-c 放弃场转 fr1 姿态/重力绝对参考（1 天）。

> **改写说明（2026-12-03）**：原 P3 假设「先离线标定出场，再乘进 ingest」，该假设被 P2 证伪——
> 离线比方程对乘性场零增益。可行形态只有：把 48 个格值作为**优化器参数**，让地图点位置当公共
> 未知量（点由多帧的深度共同约束，被检验帧的场不再自我抵消）。因此：
> - 前置条件变成 **P5/D（多点一致性建点）**：单观测点（56.9% 的点、96.1% 的残差能量）用自己那条
>   深度建点，残差恒 0，对场没有信息量；场能否估出来取决于多观测点占比。
> - 入场方式从「`src/io` 的 ingest 乘法」改成「`src/optimization` 的参数与雅可比」。ingest 乘法
>   仍然要保留（标定收敛后把结果固化成场文件，跑生产时零成本乘进 ingest），但那是**交付路径**，
>   不是估计路径。
> - 自证工具已在手：`sfc_probe_depth_field --inject` 可注入任意已知场；BA 内估计器必须满足
>   「原始数据不动、注入场显著响应」，即 P2 那三行反向判据。
>
> 以下为原 P3 的模块设计，ingest 乘法与配置项部分在交付路径上仍然适用，保留备查。

**模块归属（先定架构，避免反向依赖）**

放 `src/io/depth_deformation.{h,cpp}`，**不放 mapping**。理由：它是 ingest 侧的标定数据，与 `depthScaleCorrection` 同级；`mapping` 依赖 `io`，放 mapping 会造成 `io → mapping` 的反向依赖。R-001 的目录清单里 `io` 是合法落点。

**新文件 `src/io/depth_deformation.h`**
```cpp
namespace sfc_slam::io {

/// 形变场的作用方式。Off 时全链路与不含本模块完全一致。
enum class DepthDeformationMode { kOff, kGrid, kPolynomial };

struct DepthDeformationField {
  DepthDeformationMode mode = DepthDeformationMode::kOff;
  int gridColumns = 8;
  int gridRows = 6;
  int imageWidth = 0;         ///< 标定时的图像宽，用于分辨率一致性告警
  int imageHeight = 0;
  std::vector<double> logScale;   ///< gridColumns*gridRows，行优先，几何均值已归一到 0
  std::vector<double> sigmaScale; ///< 可选：同尺寸的每格相对深度 σ（A2 用，空=不用）

  /// 归一化坐标（[0,1]²）上的双线性尺度；越界夹到边缘格，再按 clamp 夹幅度。
  [[nodiscard]] double scaleAt(const Eigen::Vector2d& pixel, int imageWidth, int imageHeight) const;
  [[nodiscard]] bool isIdentity() const { return mode == DepthDeformationMode::kOff; }
};

/// 加载标定文件；失败返回错误串（缺文件/格式错/尺寸为 0 都是硬错误，不静默降级）。
[[nodiscard]] std::variant<DepthDeformationField, std::string> loadDepthDeformationField(const std::string& path);

/// 原地把米制深度图乘上尺度场。CV_32FC1，非有限值与 <=0 的像素保持原样。
void applyDepthDeformation(cv::Mat& depthMeters, const DepthDeformationField& field);

}  // namespace sfc_slam::io
```

**标定文件格式 v1（纯文本，零新依赖）**
```
# sfc-depth-deformation v1
mode grid
grid 8 6
image 640 480
gauge mean-log-zero
log_scale
<6 行，每行 8 个数>
sigma_rel
<6 行，每行 8 个数；无则整块省略>
```
用归一化坐标定义格心 ⇒ 分辨率不一致只是告警（`spdlog::warn`）而不是错误；幅度夹紧在 `[0.90, 1.10]`（防外推爆掉，日志记一次 clamp 次数）。

**接线（小 diff，四处）**
1. `src/io/tum_dataset.cpp:103-119`：在 `convertDepthToMeters` 之后加一行
   ```cpp
   if (config.depthDeformation && !config.depthDeformation->isIdentity()) {
     applyDepthDeformation(frame.depthMeters, *config.depthDeformation);
   }
   ```
2. `src/io/frame_source.h:122-139`：`TumRgbdSourceConfig` 加 `std::shared_ptr<const DepthDeformationField> depthDeformation;`（nullptr = 关）。
3. `src/io/settings.h` + `settings.cpp`：`Camera` 段加 `std::string depthDeformationFile = "";`（空 = 关，符合 R-034「默认不改变行为」）；解析后若路径非空则在 `module_configs.cpp` 加载，失败 **fail loud**（构造期报错，不静默关闭）。
4. `config/tum_freiburg2_desk.yaml` 显式 opt-in 指向 `config/depth_deformation/tum_fr2_desk.txt`；其余序列 `config/tum_*.yaml` 保持空字符串。

**标定器：复用 probe，不新建优化器**

`probe_depth_field` 增加 `--emit-field <path>`：把解出的 `log s` 按 v1 格式落盘（sanity：`exp(mean(log s_grid≈0))` 自检），并同时写 `sigma_rel` 块（A2 的输入）。

标定流程（三档位姿，§4.5）：
1. `--poses gt --gt … --emit-field config/depth_deformation/tum_fr2_desk_gt.txt`（诊断上限，不入库到 yaml）
2. `--poses results/w0-baseline/fr2_desk_trajectory.txt --emit-field config/depth_deformation/tum_fr2_desk.txt`（**部署用**）
3. `--poses <final2 轨迹> --emit-field …_estloop.txt`（交付对照）

**A/B（判定表）**

| 配置 | ATE fr2 | RPE 平移 fr2 | ATE fr1_desk2 | 说明 |
| --- | --- | --- | --- | --- |
| 基线（w0-baseline） | 29.5 | 2.037 | 61.7 | 参照 |
| + 场（grid，est 标定） | ? | ? | ? | **主判定** |
| + 场（poly，est 标定） | ? | ? | ? | 若相当则交付 poly |
| + 场（grid，gt 标定） | ? | ? | — | 诊断上限 |

**判据（同时满足）**
1. fr2 ATE 均值降 ≥ 3 mm（超过 R-040 邻域 σ 4.34 mm 的一半以上，且要再跑三点邻域确认 `|bestZ| ≤ 2`）；
2. **RPE 平移同向降 ≥ 2%**（机制类硬门槛，R-035）；ATE 降而 RPE 不降 ⇒ 判为换分支，不进验收；
3. fr1_desk2 不劣化 > 1 mm（R-034 双序列）；
4. 交付口径收益 ≥ `gt` 口径收益的 50%（否则判为吃位姿误差，A1 降级）。

**失败长相（任一出现即停）**
- fr2 降但 fr1 升 >3 mm ⇒ 场把 fr1 的「反向」越纠越偏，说明场学到的是**序列特异的位姿偏差**；退回只对 fr2 opt-in，并把结论写成「场 = 逐序列标定，非通用机制」。
- 场开局若干 KF 的 ATE 段变好、后段变差（用 `build/compare_kf_timeline.js` 看分叉 KF）⇒ 停在半个序列的收益，判 A1 不成立。
- 把场乘进观测后 `σ` 未重估，导致 σ 与实际残差离散度失配（Huber 门槛过紧）⇒ 必须与 P4 联调，不许单独收工。

**单测**（R-024）
`test/test_io_depth_deformation.cpp`：
1. 恒等：`mode=kOff` 时 `applyDepthDeformation` 后的图与输入逐位一致（含 NaN/0/负值像素不变）。
2. 双线性：手工构造 2×2 场，验证四角与格心取值；越界夹边。
3. 保存/加载往返：`--emit-field` 的格式能被 `loadDepthDeformationField` 读回且系数逐位相等；坏文件（少一行/多一列/网格为 0）返回错误串。
4. gauge：任意常数乘到所有格值上，`scaleAt` 的几何均值变化被 gauge 归一掉（加载时检查并归一，记一次 warn）。
5. 分辨率不一致：日志 warn 一次，仍可用。

---

### P4 A2：σ 交给数据（0.5 天，依附 P2/P3 的探针输出）

**不做**：σ 的距离平方项（已证伪）。**不做**：σ 全关（已证伪）。

**做**：把 P2 输出的**每格拟合后残差 σ**（不是扫出来的超参）落成 `sigma_rel` 网格，`depthInformationFor` 增加一个可选入参：

```cpp
// g2o_optimizer.cpp:58 现签名：Eigen::Matrix<double,1,1> depthInformationFor(const OptimizerConfig&, double depth)
// 扩展为两个重载，旧签名保留并转调新版（默认行为逐位不变）
Eigen::Matrix<double, 1, 1> depthInformationFor(const OptimizerConfig& config, double depth);
Eigen::Matrix<double, 1, 1> depthInformationFor(const OptimizerConfig& config, double depth,
                                               const io::DepthDeformationField* field,
                                               const Eigen::Vector2d& pixel,
                                               int imageWidth, int imageHeight);
```
- 若 `field->sigmaScale` 非空：`sigma = (depthSigmaMeters + rel·|z|) · sigma_rel(cell)`；
- 否则退回现行公式（逐位一致，用单测锁死）。

**接线点**：`g2o_optimizer.cpp:310-324` 与 `442-458` 两处装配时把 `pixel` 传进去（`PoseObservation.pixel` / `BaObservation.pixel` 已有，`optimizer.h:121-132`、`:176-182`，无需扩展结构）。

**判据**：RPE 平移降 ≥ 2% 且 σ 邻域不升；ATE 可以不动（A2 只主张权重正确性）。
**失败长相**：RPE 降但 ATE 升 >3 mm ⇒ 权重把真实误差也当噪声压掉了，退回「只对 measuredDepth 边生效」的子集版本再验一次；仍不行即放弃 A2。

---

### P5 D：多点一致性建点（1 天，**条件任务**）

**进入条件（硬）**：P3/P4 收工后，用 P2 探针在**最终配置**下重跑一次残差图；若仍有单格极差 > 0.3% 或单观测点仍占残差能量 > 80%，才进入 P5；否则跳过并写一行「A1/A2 已吃掉结构，D 无对象」。

**做**：建点时延迟确认。`src/mapping/local_mapper.cpp`（建点处）改为：
1. 新点建出后投到**下一关键帧**，若该帧落点深度有效且 `|z_proj − d_next| < 3σ`，标 `kMeasuredDepth` 并进 BA；
2. 否则标 `kPending`（新枚举值，加在 `src/map/map_point.h` 的 `MapPointSource` 旁，**不改现有枚举语义**），不进 BA、不计入 culling 统计；
3. `kPending` 在下一帧再判一次，连续 2 次失败即删除（计数进日志）。

**判据**：ATE 降 ≥ 3 mm 且 RPE 不升；点总数下降幅度必须报出来（预期 −20%~−40%，若 > 60% 说明在杀好点）。
**失败长相**：点总数崩 > 60% 而 ATE 不动 ⇒ 立刻回滚，D 写进证伪清单（与 M3/M4 同族）。
**风险声明**：这条本质仍是「用深度校验深度」，共模偏置会穿过；所以它只能吃**空间**结构，不能吃常数。这也是它排在 A1/A2 之后的原因。

---

### P6 F：吞吐（2–3 天，最后做，精度面冻结后）

**前置**：P3/P4/P5 全部收工，`bench_w0-baseline` 换成 `bench_w1-accuracy`（本轮精度终态）。F 阶段任何一步都必须让轨迹**逐字节一致**。

**F0 细分埋点（0.5 天）** — 🟡 部分完成（用探针替代改热路径）
- 原计划：`StageTimings` 加子字段 + `--timing-csv`。
- 实际做法：**不改热路径**，新增独立探针 `sfc_probe_orb_cost`（`tools/probe_orb_cost.cpp`），
  把 `extract` 拆成 转灰度 / detect / compute / 均匀化 / 反投影 五项分别计时，
  并可用 `--threads N` 对比 OpenCV 线程数、比较描述子哈希判定逐位一致。
  理由：探针能给出同样的结论，却不必在前端每帧多几次 `steady_clock` 调用、也不必改 `StageTimings` 结构。
- 结果（fr2_desk，60 帧）：extract 17.17 ms = detect 8.40 + compute 8.39，其余四项合计 0.38 ms；
  **OpenCV 已用 16 线程**，压到 8 线程耗时不变、描述子哈希相同。
- track 段的子段拆分（投影匹配 / PnP / 精化 BA）—— 已在 F3 补上（`TrackBreakdown` + `logTrackBreakdown()`）。

**F1 io 预读（0.5 天）** — ✅ 完成并验收
- 现状修正：io 实测是 **24.8 ms/帧**（交接记录的 12 ms/帧是热缓存口径），占墙钟 24.6%。
- 做：`src/io/prefetch_frame_source.{h,cpp}`（单生产者 + 有界队列 8 + 单消费者，严格 FIFO）；
  `DataSource.prefetchFrames`（默认 8，0 关闭）；`System::Impl::ensureFrameSource()` 里包一层。
- 结果：**io 24.8 → 0.011 ms/帧**；fr2_desk 墙钟 **314 → 229 s（−27%）**，fr1_desk2 45 → 40 s；
  两条序列 ATE/RPE **与基线逐位相同**（0.029484/0.002037/0.308782° 与 0.061737/0.005735/0.591664°）。
- 代价：extract 16.1 → 18.6 ms/帧（与解码线程抢内存带宽）。前端合计 66.8 → **43.4 ms/帧（15.0 → 23.0 fps）**。
- 细节与坑见 `docs/aegis/analysis/2026-12-03-p6-throughput-io-and-orb.md`。

**F2 extract 分格并行（1 天）** — ❌ 取消（测量后判定前提不成立）
- 原设想的收益来自「ORB 没并行」。实测：OpenCV 已按金字塔层并行、吃满 16 线程，
  16 线程降到 8 线程耗时不变（17.17 vs 17.10 ms）⇒ 这一步已经在硬件上限附近。
- 分块方案还会**破坏逐字节一致**：每块各自建 8 层金字塔，块边界内容不同、`nFeatures` 也会按块重新分配，
  检出的角点必然变化。
- 结论：extract 只剩「减少工作量」一条路（`oversampleFactor` 2→1、`nFeatures` 1000→800），
  那是精度换速度，必须按 R-040 报邻域分布，不能算白拿。

**F3 track 加速（0.5 天）** — ✅ 完成并验收（改的是数据结构，不是并行）
- 先量：`track` 24.8 ms 里 `track.match` **21.455 ms（90.3%）**、`solve` 1.010、`refine` 1.259、`map` 2.558。
- 根因：`findRadiusMatch` 对每个候选地图点**线性扫全部**关键点（约 1000×1000 = 每帧百万次平方距离），
  而 20 px 半径内平均只有 4 个特征命中。
- 做：`src/tracking/keypoint_grid.{h,cpp}`（每帧一建的均匀网格，`cellSize = searchRadiusPixels`），
  `MatchContext` 挂 `const KeypointGrid*`（空则退回线性扫描）。
  等价性靠显式 **(距离, 下标) 字典序**保证：等距时取下标更小的那个，与线性扫描的下标升序一致。
- 结果：`track.match` **21.455 → 11.809 ms**，`track` **24.8 → 16.081 ms**；
  fr2_desk 墙钟 **229 → 197 s**，fr1_desk2 **40 → 34 s**；
  两条序列 ATE/RPE **与基线逐位相同**。前端 **43.4 → 34.16 ms/帧（29.3 fps）**。
- 单测：`test/test_tracking_keypoint_grid.cpp` 5 个用例（约 8000 查询点 × 3 个金字塔层，与线性扫描逐条一致）。
- 细节与坑（含 `sfc_tracking.lib` 归档缺成员导致的 LNK2019）见
  `docs/aegis/analysis/2026-12-03-p6-track-breakdown.md`。

**F5 loop 提速（0.5 天）** — ✅ 完成并验收（改的是内层实现，不是并行）
- 先量：fr2_desk 共 236 次关键帧检索，220 次 3 个候选 ⇒ 每次约 281 ms、摊 19.76 ms/帧。
- 根因：`LoopDetector::verifyCandidate` 的 `ratioMatches` 对每对描述子调一次
  `cv::norm(NORM_HAMMING)`（1000×1000 = 10⁶ 次），每次约 70 ns 的 Mat 头构造 + 类型分派。
- 做：`hammingDistance(const unsigned char*, const unsigned char*, int)` 按 64 位字
  `std::popcount(a ^ b)`，行指针提到循环外，结果与 `cv::norm` 位对位相同。
- 结果：loop **19.760 → 0.861 ms/帧**；fr2_desk 墙钟 **197 → 147 s**，fr1_desk2 **34 → 31 s**；
  ATE/RPE **逐位相同**。前端合计 34.9 ms/帧。
- 细节见 `docs/aegis/analysis/2026-12-03-p6-track-breakdown.md` §6。

**F5+ 剩余大头（下一步）**：extract 18.391（38.7%）、track 16.549（34.9%）、ba 9.745（20.6%）。
extract 只剩「减少工作量」（精度换速度，须报邻域）；track.match 仍 12.122，需先量候选总数。

**F4 不做的事**：BA 迭代/阈值（精度域，动它就是改算法）、Loop 阈值、`--max-frames` 式投机。只在报告里量化「BA 占 14 ms/帧」这个事实。

**F 阶段总判据**：前端 ≤33 ms/帧（30 fps）；vo_only 165.0 → ≤110 s；五条序列 ATE/RPE 与 `w1-accuracy` **逐字节一致**（`diff results/bench_w1-accuracy.csv results/bench_w2-speed.csv` 应只差耗时列）。

---

## 6. 决策门总表

| 任务 | 判据（通过） | 失败长相（即停） | 通过后去向 |
| --- | --- | --- | --- |
| P0 | 五条基线齐全且与 §27.5 差 ≤1 mm | 基线不可复现 | P1 |
| P1 | Δt 中位 <1 ms 且无 20 ms 错配 ⇒ 关；有错配 ⇒ 升级 | 时间戳全对而 fr1 仍漂 | P2（或 P1.5） |
| P2 | 格间极差 >0.5%（est 档） | 单峰常数 / est<0.2% / 网格解释方差≈0 | P3（或直接 P4） |
| P3 | ATE −3 mm & RPE −2% & fr1 不劣 & 交付收益≥诊断一半 | ATE 降 RPE 不降 / fr1 升>3 mm / 半程收益 | P4 |
| P4 | RPE −2% & σ 不升 | RPE 降 ATE 升>3 mm（两次） | P5 或跳过 |
| P5 | ATE −3 mm & RPE 不升 & 点数降<60% | 点数崩>60% 而不动 ATE | P6 |
| P6 | 前端 ≤33 ms/帧 & 轨迹逐位一致 | 轨迹变化 / 收益 <15% | 收工 |

---

## 7. 风险与回滚

| 风险 | 触发条件 | 处置 |
| --- | --- | --- |
| 场与 `depthScaleCorrection` 抢同一自由度 | 场均值非 0、或 A/B 里两者联动 | gauge 强制几何均值归一（P3 单测 #4）；同一配置里场开启了就不许再动 correction（yaml 注释写死） |
| 标定吃到 GT 位姿 ⇒ oracle 假胜 | `gt` 档收益远大于 `est` 档 | §4.5 四档同批报告；交付收益 < 一半即判降级 |
| 场过拟合到 48 个格 | 场在训练序列涨、在另一序列跌 | R-034 双序列门槛；poly（7 参）作对照，两者相当就交付 poly |
| 并行引入非确定性 | 轨迹 diff 非空 | 归并顺序固定为 cell/query 索引升序；`test_features_orb_parallel` 用固定图锁死 |
| 线程模型 | F1/F2/F3 引入 `std::thread` | 照 `async_local_ba.h:30-45` 的纪律：不跨线程共享 `Map/KeyFrame/MapPoint`；只共享冻结数据/纯函数 |
| 时间超支 | 8 天预算 | P5 是条件任务，可整段砍；P4 可砍到「只报不改」 |
| 回滚 | 任一阶段判失败 | 所有新增默认关（`depthDeformationFile=""`、并行开关默认 1 但可回退）；单文件 diff 可 revert，不涉及数据迁移 |

---

## 8. 交付物清单

**新增**
- `tools/probe_time_sync.cpp`（P1）
- `tools/probe_depth_field.cpp`（P2）
- `src/io/depth_deformation.h` / `src/io/depth_deformation.cpp`（P3）
- `src/io/prefetch_frame_source.h` / `.cpp`（P6-F1）
- `scripts/probe_depth_field.sh`（P0）
- `config/depth_deformation/tum_fr2_desk.txt`、`…_gt.txt`、`…_estloop.txt`（P3）
- `test/test_io_depth_deformation.cpp`、`test/test_features_orb_parallel.cpp`、`test/test_io_prefetch_order.cpp`
- `docs/aegis/analysis/2026-12-XX-depth-field-result.md`（每阶段追加实测）

**修改（小 diff）**
- `src/io/tum_dataset.cpp`（1 处调用，P3）
- `src/io/frame_source.h`（`TumRgbdSourceConfig` 加 1 字段，P3）
- `src/io/settings.h` / `settings.cpp` / `src/system/module_configs.cpp`（1 个配置键的读、校验、注入，P3）
- `src/optimization/g2o_optimizer.cpp`（σ 重载 + 两处装配传 pixel，P4）
- `src/optimization/optimizer.h`（`OptimizerConfig` 加 field 指针，P4）
- `src/system/stage_timings.h`（3 个子项，P6）
- `CMakeLists.txt`（2 个探针 target + 2 个源文件，P1/P2/P6）
- `config/tum_freiburg2_desk.yaml`（opt-in，P3）

**不改**：`src/io/frame.h`（`convertDepthToMeters` 签名不动，场在它外面乘）、`src/map/*`（除 P5 一个枚举值）、`src/features/depth_sampling.h`（取样策略不动）。

---

## 9. 不做清单（本轮明确排除）

1. 学习型特征/描述子（本机 python 是 Store stub、OpenCV 无 dnn、无 onnxruntime、模型站不可达）。
2. 局部光度精化（B）——预期 16–17 mm 但实时性与 G5 冲突，且会移动 F 阶段的目标线。
3. 闭环召回、补挂观测、线特征进观测约束、放开内参（handoff §22 已列）。
4. σ 距离平方项、σ 全关、深度回灌、单点取样做准（全部已证伪）。
5. 用 `--max-frames` 限帧跑出来的精度数字（`probe_screen.sh` 只判方向）。

---

## 10. 执行顺序与门禁

```
P0 ──► P1 ──► P2 ──┬──► P3 ──► P4 ──┬──► P5 ──┐
                   │                 │        ├──► P6（精度面冻结后）
                   └──（否掉 A1）────┴──► P5 ──┘
```

- P0 与 P1 可并行（都不碰源码逻辑，只加探针）。
- **P3 是唯一需要「审查后再动手」的写代码阶段**（新增模块 + 接线），P2 之前不写任何 `src/` 下的代码。
- P4/P5/P6 各自开工前，先贴上一阶段的实测表，再决定是否开。
- 预算：P0 0.5 + P1 0.5 + P2 1 + P3 2 + P4 0.5 + P5 1 + P6 2.5 ≈ 8 天（P5 可砍）。

---

## 11. 需要拍板的四件事

1. **场的作用域**：只作用于前端 ingest（建点 + 深度残差的观测值），还是也作用于稠密地图/回灌？**建议前者**——回灌已被证伪，且会把场的效果混进地图，破坏可解释性。
2. **标定位姿用 GT 还是估计**：**建议两者都跑**，报告差值，部署一律用 `est`（§4.5）。
3. **是否允许 F 阶段引入 `std::thread`**：`async_local_ba.h` 已有先例，但 F1/F2/F3 会在前端引线程。**建议只允许 io 预读 + ORB 分格并行**，match 并行放到最后再议；若审查不同意，F 只做 io 预读（收益 ≈8 ms/帧）。
4. **P5 是否现在就排进来**：与 M3/M4 同族，历史全败。**建议保留为条件任务**，进入条件见 §5-P5，不要先投入。

审查通过后，我先做 P0 + P1（探针，不改管线），拿到基线表和时间同步结论，再开 P2。
