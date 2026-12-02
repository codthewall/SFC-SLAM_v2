---
schema: 1
language: cpp
updated: 2026-12-02
---

# 代码约束规则

## 1. 总则

- 可读性优先于聪明的写法。
- 显式优于隐式：接口、单位、坐标系、所有权必须写清楚，不留猜测空间。
- 改动要小，一次只解决一个问题，提交信息说明做了什么。
- 每个模块先定抽象接口再写实现；接口变更必须同步更新调用方与单测。

## 2. 文件与目录

- R-001 · MUST · 新的源码文件放在 src/ 下，按模块分目录（camera / features / map / mapping / tracking / optimization / io / system / utils），不要堆在仓库根。
- R-002 · MUST · 测试文件放在 test/ 下。模块的主测试文件命名 test_<module>.cpp；单文件超 R-012 上限时按子主题拆成 test_<module>_<subtopic>.cpp（如 test_system_trajectory.cpp、test_local_mapper_failures.cpp），子主题名说明该文件测什么。多个测试文件共用的构造助手抽到 <module>_fixture.h，放 `sfc_slam::test` 命名空间，不产生目标文件。
- R-003 · MUST · 每个模块一个目录，头文件与实现文件同目录；模块对外只暴露抽象接口头文件，实现细节用内部命名空间或 pimpl 隔离。
- R-004 · MUST · 第三方依赖统一用 vcpkg manifest（vcpkg.json）声明，不向仓库提交 vendor 源码。
- R-005 · SHOULD · 顶层只保留 src / test / config / docs / tools 几类目录。`tools/` 放不进入任何库的独立可执行工具源码（如 `tools/evaluate_trajectory.cpp` → `sfc_evaluate`），它们不属于某个模块、也不该被模块反向依赖；新增其它平行目录要说明理由。
- R-033 · SHOULD · 离线工具与出图脚本放 tools/：C++ 工具直接放 tools/<tool>.cpp 并在 CMakeLists 里建 sfc_<tool> 目标；出图脚本放 tools/figures/，同一张图按「Node 备数据 → PowerShell 出 PNG」两段式，脚本只依赖 Node 与 System.Drawing（本机没有可用的 python/matplotlib）。渲染脚本必须 ASCII-only——PowerShell 5.1 会把无 BOM 的 UTF-8 当 ANSI 解码并吞掉引号。

## 3. 命名

- R-006 · MUST · 类与结构体使用 PascalCase。
- R-007 · MUST · 函数与成员函数使用 camelCase。
- R-008 · MUST · 常量与枚举值使用 `k` 前缀加 PascalCase（如 `kDescriptorBytes`、`kVersion`、`kTracked`），与全仓库既有代码一致；宏沿用第三方约定（`CV_8U` 等不改造）。
- R-009 · MUST · 非静态成员变量以 m 前缀加 camelCase（如 mMapPoints），静态成员以 s 前缀。
- R-010 · MUST · 命名空间统一为 sfc_slam，子模块为 sfc_slam::camera、sfc_slam::features 等。
- R-011 · MUST · 头文件用 #pragma once 做包含保护。

## 4. 单文件规模上限

- R-012 · MUST · 单个源文件不超过 400 行，超出就按职责拆分。
- R-013 · MUST · 单个函数不超过 60 行，嵌套不超过 4 层。
- R-014 · SHOULD · 单个函数参数不超过 5 个，超出用结构体或配置对象封装。

## 5. 注释与文档

- R-015 · MUST · 对外公共接口（抽象类纯虚函数、模块头文件）写 Doxygen 风格注释，说明用途、参数与返回值。
- R-016 · SHOULD · 涉及数学公式或数值算法的代码（LM、BA、雅可比、SE3 运算）在旁注释推导来源或参考文献。
- R-017 · MAY · 复杂分支前写一行「为什么」，而不是复述代码做了什么。

## 6. 错误处理与日志

- R-018 · MUST · 统一用 spdlog 记录日志并按等级输出（trace/debug/info/warn/error），禁止直接 printf / std::cout 打印运行信息。
- R-019 · MUST · 不吞掉异常，捕获后至少记录一次，并保留原始错误上下文。
- R-020 · MUST · 对外函数失败时返回带原因的错误（错误码或 std::expected），不返回裸 bool 掩盖失败原因。

## 7. 并发与死锁

- R-021 · MUST · 共享状态（Map / KeyFrame / MapPoint）用 mutex 保护，持锁顺序固定为 Map → KeyFrame → MapPoint，禁止反向获取。
- R-022 · MUST · 用 std::lock_guard / std::unique_lock 管理锁生命周期，禁止手写 lock/unlock 配对。
- R-023 · MUST · 锁粒度尽量小，持锁期间不做耗时计算（特征提取、优化、IO）。

## 8. 自测与验证

- R-024 · MUST · 每个模块配套 GoogleTest 单测，提交前运行 ctest 并确保全部通过。
- R-025 · SHOULD · 新增行为先写一个会失败的测试，再让它通过。
- R-026 · MUST · 几何与数值模块（SE3/SO3、相机投影、优化求解）必须有数值对拍测试（对拍 Eigen 解析雅可比或已知真值）。
- R-027 · SHOULD · 端到端集成测试用 TUM RGB-D 数据集，记录 ATE 与 RPE 指标并写入结果文件。
- R-028 · MUST · 端到端回归必须跑数据集自带的完整关联（rgb.txt/depth.txt 全序列，desk2 为 633 帧），不许用人工截取的 80 帧关联文件代替验收；每次记录三件事：跟踪成功/失败帧数、是否进入 LOST、ATE/RPE。TUM 时间戳关联必须按 rgb 升序逐帧贪心（对当前 rgb 帧挑窗口内最近且未占用的深度帧），禁止把所有 (rgb, depth) 候选按 |Δt| 全局排序后统一认领——全局排序会让后一帧 rgb 抢走前一帧的深度帧，实测在 desk2 上丢掉 13 个中间帧（如 1305031526.739），配对在时间上不单调。
- R-029 · MUST · 改过任何 .h（新增结构体字段、改枚举、改 class 布局）之后，必须 `cmake --build --preset msvc --clean-first` 全量重编才能信任测量结果；日常改动只编目标用 `build/tmp_run_build.bat`（约 2 分钟），但涉及头文件布局改动一律走 `build/tmp_build.bat` 全量（约 10–17 分钟）。原因：build.ninja 缺 `deps = msvc`，Ninja 不跟踪 MSVC 头依赖，会出现「头改了、依赖它的 .cpp 没重编」的 stale object，症状是运行期抛 `bad variant access` 或日志字段整段消失。
- R-030 · MUST · RGB-D 建点与剔除按「深度优先」语义，三处门槛必须分开配置，禁止共用一个值：(a) 建点走 `LocalMapperConfig::useMeasuredDepth`（默认 true）——用主帧实测深度反投影直接建点，只写一条观测；三角化仅在单目配置下使用，深度洞记进 `TriangulationSummary::skippedWithoutDepth`，不做回落（回落分支拿不到 seed，永远建不出点，是死路）。(b) 剔除侧 `LocalCullingConfig::minObservationsPerPoint` 允许 1（`LocalMapping.minObservations` 默认 1），只有观测归零才是死点。(c) BA 侧 `LocalBaConfig::minObservationsPerPoint` 仍为 2（`kMinimumBaObservations`），单观测点沿射线无约束不能进 BA。(d) 建点路径必须有单测覆盖（`test/test_mapping_depth_points.cpp`、`test/test_system_module_configs.cpp`），三角化相关的既有测试用 `test::triangulationOnlyConfig()` 显式关掉深度直建。
- R-031 · MUST · 以下四处是实现「长序列不丢跟踪」的不可回退点，任何一处要改都必须先跑全量序列证明不退化（跟踪成功帧数、LOST、ATE）：(a) 跟踪必须投影局部地图——参考关键帧自身观测 + `map.bestCovisibilityKeyFrames(reference, localMapKeyFrames)` 邻居的观测，按地图点去重、同点优先参考帧的描述子（`src/tracking/local_map.cpp::collectCandidateMapPoints`）；只投影参考帧会让参考帧一换、可用点腰斩。(b) 关键帧判定必须同时有绝对内点门槛与紧急插入通道：`inlierCount < minInlierCount`(20) 直接判 `kTooFewInliers`（不用比例）；`trackedRatio < emergencyTrackedRatio`(0.25) 且 `inlierCount >= minInlierCount` 且 `framesSinceLastKeyFrame > 0` 时走 `kAcceptedEmergency`，不受 `minFramesBetweenKeyFrames` 约束，`localMappingIdle` 为假时报 `kMappingBusy`。(c) PnP 求解一律 `useExtrinsicGuess=false`（`SOLVEPNP_ITERATIVE` + RANSAC 必须在全空间找一致集），恒速预测的位姿只用于投影取候选，不进求解器。(d) 匹配用固定半径 `searchRadiusPixels`(20px) + 硬阈值 `maxHammingDistance`(64)，不要为了「多找回点」放宽阈值——实测放宽到 100 会让错误匹配抢占 `used[]`，轨迹反而更差。
- R-032 · MUST · 评测器（ATE 的 SE(3) 对齐、RPE）必须用「带真实转角」的合成轨迹对拍：构造估计 = T_offset * 真值，断言对齐后 ATE 归零且恢复的旋转等于 T_offset 的转置。纯平移偏移下 U=V=I，把旋转写成转置（V S U^T 与 U S V^T）在残差上完全看不出来——desk2 全量 ATE 因此被虚高 5.6 倍（0.1049 m 报成 0.5863 m），直到 2026-11-29 才发现。
- R-034 · MUST · 序列相关的精度参数（深度残差硬门、重力/平面先验等）必须是配置项，且代码默认值一律取「不改变既有序列行为」的一侧（关闭：`depthOutlierMeters = 0.0`、`gravityPriorEnabled = false`），需要收益的序列在 `config/tum_*_desk*.yaml` 里显式 opt-in。任何此类参数必须给出两条序列的实测数字再决定默认值（示例：0.3 m 硬门 fr2 85.706 / fr1 0.0674 vs 关闭 fr2 85.455 / fr1 0.0617；重力先验 fr2 87.71→85.46 / fr1 0.0617→0.0674）。禁止把只在一条序列上调出来的值写成 `constexpr` 常量或全局默认——第五轮即因此让 fr1_desk2 ATE 从 0.062528 静默回退到 0.069202（+10.7%），一个月内无人发现。
- R-035 · MUST · 验收指标的对齐参数化必须锁定且写进测试：ATE 一律用不含尺度的 SE(3) Umeyama（RGB-D 有度量深度，放开尺度等于把系统误差白送掉——fr2_desk 全量 ATE 0.085455 → 0.037875 m）。放开自由度（尺度、逐段仿射等）的评测只能作为诊断，默认关闭，输出行必须显式标注「不进验收」，且必须与验收值同时出现在同一次输出里并给出差值；任何报告、交接文档、commit 里引用诊断值时必须同时引用验收值。诊断开关必须配对单测：构造已知尺度偏差（估计 = 0.95×真值）断言 `similarityScale ≈ 1/0.95`、放开后残差归零、并且刚体 ATE 仍明显非零（`test/test_trajectory_evaluation.cpp::SimilarityDiagnosticRecoversKnownScale`）。
- R-036 · MUST · 精度诊断必须区分「尺度偏差」与「逐帧抖动」：任何关于尺度的结论都要在多时间跨度（至少 0.1 s / 1 s / 5 s）上分别统计位移比，只有当比值随跨度收敛到常数时才可称为尺度偏差；单帧步长比、路径总长、或 ATE 前后差值都不足以单独作判据，报告里必须同时给出跨度的收敛情况。
- R-037 · SHOULD · 改上游实现前先 A/B 基线：改写一个「默认路径不该变」的模块时，必须先 stash 回旧实现复跑一次基线数字，再对新实现跑同一探针，两者都记进交接文档；参数扫描得到的最优点依赖上游实现，上游一改（哪怕只是修一个 bug）必须重扫下游关键参数，不许沿用旧最优点。
- R-038 · MUST · 深度通道的标定系数（depthScaleCorrection 一类）必须与数据集换算常数（depthScale）分开配置、逐序列取值、默认 1.0，并在配置注释里写出标定依据的数字；禁止把标定系数写进代码默认值或跨序列复用。依据：fr2_desk 上 depthScale 5000→5190 让 ATE 79.0→33.9 mm 且 RPE 同步下降，而 fr1_desk2 偏好 ≤5000（4830→102.2、5000→61.7），方向相反——它是传感器实例属性，不是算法参数。
- R-039 · MUST · 轨迹平滑（Output.smoothTrajectory）在写盘前生效，会改写被评测的轨迹：实测 fr2 ATE 32.463→32.644 mm（−0.56%）、fr1 61.737→62.528 mm（−1.3%），而 RPE 平移被压低 2.3 倍（fr2 4.905→2.154、fr1 13.226→5.735），旋转完全不受影响。因此：验收只看 ATE；凡以 RPE 作判据的实验与文档必须注明"平滑后"，跨轮次比较 RPE 前先确认平滑设置一致。
- R-040 · MUST · 精度 A/B 必须报「邻域分布」，单点效应量必须超过邻域 σ 才算数：本仓库的跟踪链路是离散分支系统（关键帧插入与否、匹配 argmin、RANSAC 内点集），同一个二进制、同一份配置重跑逐位相同，但参数挪动 0.05% 就会跳到另一条轨迹分支。实测 fr2_desk 的 `Camera.depthScaleCorrection` 在 0.9600–0.9665（13 点）上 ATE 为 38.90–52.73 mm，均值 45.30、σ 4.34，而长期被当作「基线」的 0.9625 = 32.46 mm 是 −2.96σ 的离群值；`ORBExtractor.nFeatures` 995/1000/1005 = 61.87/32.46/36.84 mm 同样复现。因此：(a) 任何参数改动都要在同一参数邻域（≥3 点，跨度以 ±0.5% 起）上跑一组，报告均值/σ/最小/最大；(b) 单点 ATE 改善若小于该邻域 σ（当前判据：`|bestZ| = (min − mean)/σ` 的绝对值 ≤ 2 且关键帧数跨度 ≤ 2），视为噪声，不得写进验收、不得据此改默认值；(c) 分叉点要定位到具体关键帧（用 `build/compare_kf_timeline.js` 比对关键帧时间轴），只报 ATE 差值的分析不完整；(d) 降分支敏感度（σ）本身就是优化目标，与降 ATE 并列，不是附带好处。工具：`scripts/stability_probe.js`（`plan` 生成探针清单、`report` 汇总判据）、`build/probe_ensemble.sh`（串行跑完一组）。

## 9. 冻结清单

```yaml
frozen: []
```

## 变更记录

- 2026-11-29 v1 · 初始生成（探测到 cpp · 从零搭建 C++ VSLAM 项目骨架）
- 2026-11-29 v2 · R-001 改文本｜P7.1 新增 src/mapping 模块（三角化与局部建图），此前清单里没有它，按 R-001 的模块白名单补齐，否则新目录会被判为违规。
- 2026-11-29 v3 · R-005 改文本｜P8.2 新增 tools/evaluate_trajectory.cpp（评测工具，不属任何模块），把 tools/ 纳入白名单并定义其职责
- 2026-11-29 v4 · R-008 改文本｜R-008 原写「常量、枚举值与宏使用全大写加下划线」，但实测 src 内项目自有常量与枚举值 290 处全部是 k 前缀，47 处 UPPER_SNAKE 全是 OpenCV/Eigen 的宏；规则与实际相反，改规则向代码对齐。
- 2026-11-29 v5 · R-002 改文本｜P8.2 收尾按 R-012 拆出大量 test_<module>_<subtopic>.cpp 与 <module>_fixture.h，原 R-002 只允许 test_<module>.cpp，与实际结构冲突；把子主题拆分与 fixture 头的约定写进规则。
- 2026-11-29 v6 · 新增 R-028 · MUST · 端到端回归必须跑数据集自带的完整关联（rgb.txt/depth.txt 全序列，desk2 为 633 帧），不许用人工截取的 80 帧关联文件代替验收；每次记录三件事：跟踪成功/失败帧数、是否进入 LOST、ATE/RPE。TUM 时间戳关联必须按 rgb 升序逐帧贪心（对当前 rgb 帧挑窗口内最近且未占用的深度帧），禁止把所有 (rgb, depth) 候选按 |Δt| 全局排序后统一认领——全局排序会让后一帧 rgb 抢走前一帧的深度帧，实测在 desk2 上丢掉 13 个中间帧（如 1305031526.739），配对在时间上不单调。（第 8 节 自测与验证）｜80 帧人工关联文件上 80/80 全绿，换成数据集自带配对后在第 56~61 帧 LOST；修好配对算法后全量 633 帧全部跟踪成功、零失败——验收口径必须落在全序列上。
- 2026-11-29 v7 · 新增 R-029 · MUST · 改过任何 .h（新增结构体字段、改枚举、改 class 布局）之后，必须 `cmake --build --preset msvc --clean-first` 全量重编才能信任测量结果；日常改动只编目标用 `build/tmp_run_build.bat`（约 2 分钟），但涉及头文件布局改动一律走 `build/tmp_build.bat` 全量（约 10–17 分钟）。原因：build.ninja 缺 `deps = msvc`，Ninja 不跟踪 MSVC 头依赖，会出现「头改了、依赖它的 .cpp 没重编」的 stale object，症状是运行期抛 `bad variant access` 或日志字段整段消失。（第 8 节 自测与验证）｜改 tracker.h 的 TrackResult 后增量构建没有重编 tracking_session.cpp，旧对象文件与新结构体布局混用，运行直接抛 `运行失败：bad variant access`（std::get<TrackResult>），此后一整轮测量全部作废。
- 2026-11-29 v8 · 新增 R-030 · MUST · RGB-D 建点与剔除按「深度优先」语义，三处门槛必须分开配置，禁止共用一个值：(a) 建点走 `LocalMapperConfig::useMeasuredDepth`（默认 true）——用主帧实测深度反投影直接建点，只写一条观测；三角化仅在单目配置下使用，深度洞记进 `TriangulationSummary::skippedWithoutDepth`，不做回落（回落分支拿不到 seed，永远建不出点，是死路）。(b) 剔除侧 `LocalCullingConfig::minObservationsPerPoint` 允许 1（`LocalMapping.minObservations` 默认 1），只有观测归零才是死点。(c) BA 侧 `LocalBaConfig::minObservationsPerPoint` 仍为 2（`kMinimumBaObservations`），单观测点沿射线无约束不能进 BA。(d) 建点路径必须有单测覆盖（`test/test_mapping_depth_points.cpp`、`test/test_system_module_configs.cpp`），三角化相关的既有测试用 `test::triangulationOnlyConfig()` 显式关掉深度直建。（第 8 节 自测与验证）｜local_mapper 的三角化种子本就来自主帧实测深度，深度洞必然 kNoSeed，所谓「回落三角化」是不存在的分支；RGB-D 深度点只有一条观测，剔除门槛若按单目取 2 会把首次局部建图的 695 个合法点全删掉。
- 2026-11-29 v9 · 新增 R-031 · MUST · 以下四处是实现「长序列不丢跟踪」的不可回退点，任何一处要改都必须先跑全量序列证明不退化（跟踪成功帧数、LOST、ATE）：(a) 跟踪必须投影局部地图——参考关键帧自身观测 + `map.bestCovisibilityKeyFrames(reference, localMapKeyFrames)` 邻居的观测，按地图点去重、同点优先参考帧的描述子（`src/tracking/local_map.cpp::collectCandidateMapPoints`）；只投影参考帧会让参考帧一换、可用点腰斩。(b) 关键帧判定必须同时有绝对内点门槛与紧急插入通道：`inlierCount < minInlierCount`(20) 直接判 `kTooFewInliers`（不用比例）；`trackedRatio < emergencyTrackedRatio`(0.25) 且 `inlierCount >= minInlierCount` 且 `framesSinceLastKeyFrame > 0` 时走 `kAcceptedEmergency`，不受 `minFramesBetweenKeyFrames` 约束，`localMappingIdle` 为假时报 `kMappingBusy`。(c) PnP 求解一律 `useExtrinsicGuess=false`（`SOLVEPNP_ITERATIVE` + RANSAC 必须在全空间找一致集），恒速预测的位姿只用于投影取候选，不进求解器。(d) 匹配用固定半径 `searchRadiusPixels`(20px) + 硬阈值 `maxHammingDistance`(64)，不要为了「多找回点」放宽阈值——实测放宽到 100 会让错误匹配抢占 `used[]`，轨迹反而更差。（第 8 节 自测与验证）｜这四处都在本会话被实测为「去掉就回到 LOST」：只投影参考帧在换参考帧时可用点从 946 腰斩到 253；缺紧急插帧通道时崩塌后连插帧理由都没有；PnP 带外参初值让 RANSAC 围着预测找一致集。
- 2026-11-29 v10 · 新增 R-032 · MUST · 评测器（ATE 的 SE(3) 对齐、RPE）必须用「带真实转角」的合成轨迹对拍：构造估计 = T_offset * 真值，断言对齐后 ATE 归零且恢复的旋转等于 T_offset 的转置。纯平移偏移下 U=V=I，把旋转写成转置（V S U^T 与 U S V^T）在残差上完全看不出来——desk2 全量 ATE 因此被虚高 5.6 倍（0.1049 m 报成 0.5863 m），直到 2026-11-29 才发现。（第 8 节 自测与验证）｜Umeyama 对齐的旋转被写成转置，纯平移对拍测不出来；修好 src/io/trajectory_evaluation.cpp 的 R = U S V^T 并补 test_trajectory_evaluation.cpp 的 AlignmentRecoversKnownRotationOffset 用例，把这个盲区写进规矩。
- 2026-11-30 v11 · 新增 R-033 · SHOULD · 离线工具与出图脚本放 tools/：C++ 工具直接放 tools/<tool>.cpp 并在 CMakeLists 里建 sfc_<tool> 目标；出图脚本放 tools/figures/，同一张图按「Node 备数据 → PowerShell 出 PNG」两段式，脚本只依赖 Node 与 System.Drawing（本机没有可用的 python/matplotlib）。渲染脚本必须 ASCII-only——PowerShell 5.1 会把无 BOM 的 UTF-8 当 ANSI 解码并吞掉引号。（第 2 节 文件与目录）｜本轮新增 sfc_dense_map 与三个出图脚本，把「工具放哪、脚本怎么写、为什么必须 ASCII」固化下来
- 2026-11-30 v12 · 新增 R-034 · MUST · 序列相关的精度参数（深度残差硬门、重力/平面先验等）必须是配置项，且代码默认值一律取「不改变既有序列行为」的一侧（关闭：`depthOutlierMeters = 0.0`、`gravityPriorEnabled = false`），需要收益的序列在 `config/tum_*_desk*.yaml` 里显式 opt-in。任何此类参数必须给出两条序列的实测数字再决定默认值（示例：0.3 m 硬门 fr2 84.93 / fr1 0.0674 vs 关闭 fr1 0.0617；重力先验 fr2 87.71→85.46 / fr1 0.0617→0.0674）。禁止把只在一条序列上调出来的值写成 `constexpr` 常量或全局默认——第五轮即因此让 fr1_desk2 ATE 从 0.062528 静默回退到 0.069202（+10.7%），一个月内无人发现。（第 8 节 自测与验证）｜第五轮的深度硬门与重力先验都是常量/默认开，在 fr1_desk2 上合计造成 +10.7% ATE 回退；改为配置项并把默认值取关闭侧后 fr1 精确恢复到 0.061737。
- 2026-11-30 v13 · R-034 改文本｜R-034 正文与历史条目里出现了两次「R-034 · MUST ·」前缀（v12 写入时重复），顺手清掉
- 2026-11-30 v14 · 新增 R-035 · MUST · 验收指标的对齐参数化必须锁定且写进测试：ATE 一律用不含尺度的 SE(3) Umeyama（RGB-D 有度量深度，放开尺度等于把系统误差白送掉——fr2_desk 全量 ATE 0.085455 → 0.037875 m）。放开自由度（尺度、逐段仿射等）的评测只能作为诊断，默认关闭，输出行必须显式标注「不进验收」，且必须与验收值同时出现在同一次输出里并给出差值；任何报告、交接文档、commit 里引用诊断值时必须同时引用验收值。诊断开关必须配对单测：构造已知尺度偏差（估计 = 0.95×真值）断言 `similarityScale ≈ 1/0.95`、放开后残差归零、并且刚体 ATE 仍明显非零（`test/test_trajectory_evaluation.cpp::SimilarityDiagnosticRecoversKnownScale`）。（第 8 节 自测与验证）｜新增 R-035：评测器放开自由度（尺度等）只能作诊断，必须同一次输出里给出验收值与差值，防止诊断数字被当成验收结果
- 2026-12-01 v15 · 新增 R-036 · MUST · 精度诊断必须区分「尺度偏差」与「逐帧抖动」：任何关于尺度的结论都要在多时间跨度（至少 0.1 s / 1 s / 5 s）上分别统计位移比，只有当比值随跨度收敛到常数时才可称为尺度偏差；单帧步长比、路径总长、或 ATE 前后差值都不足以单独作判据，报告里必须同时给出跨度的收敛情况。（第 8 节 自测与验证）｜第十三轮：单看总路径长或逐帧步长比会把抖动误读成尺度漂移（fr2 路径比 1.05、逐段步长比 P10 0.87/P90 1.27，而真实偏差是常数比 1.044）
- 2026-12-01 v16 · 新增 R-037 · SHOULD · 改上游实现前先 A/B 基线：改写一个「默认路径不该变」的模块时，必须先 stash 回旧实现复跑一次基线数字，再对新实现跑同一探针，两者都记进交接文档；参数扫描得到的最优点依赖上游实现，上游一改（哪怕只是修一个 bug）必须重扫下游关键参数，不许沿用旧最优点。（第 8 节 自测与验证）｜第十五轮修掉平面提取器的 RANSAC 精修 bug 后，σ 1.0° 这个「最优点」变成负收益（0.0826 → 2.0° 的 0.0790），旧数字全部失效，需要一条规则固定「改上游就重扫下游」的做法
- 2026-12-01 v17 · 新增 R-038 · MUST · 深度通道的标定系数（depthScaleCorrection 一类）必须与数据集换算常数（depthScale）分开配置、逐序列取值、默认 1.0，并在配置注释里写出标定依据的数字；禁止把标定系数写进代码默认值或跨序列复用。依据：fr2_desk 上 depthScale 5000→5190 让 ATE 79.0→33.9 mm 且 RPE 同步下降，而 fr1_desk2 偏好 ≤5000（4830→102.2、5000→61.7），方向相反——它是传感器实例属性，不是算法参数。（第 8 节 自测与验证）｜本轮定位到 fr2 57% 的误差来自深度通道尺度，且两序列方向相反，必须逐序列配置
- 2026-12-01 v18 · 新增 R-039 · MUST · 轨迹平滑（Output.smoothTrajectory）在写盘前生效，会改写被评测的轨迹：实测 fr2 ATE 32.463→32.644 mm（−0.56%）、fr1 61.737→62.528 mm（−1.3%），而 RPE 平移被压低 2.3 倍（fr2 4.905→2.154、fr1 13.226→5.735），旋转完全不受影响。因此：验收只看 ATE；凡以 RPE 作判据的实验与文档必须注明"平滑后"，跨轮次比较 RPE 前先确认平滑设置一致。（第 8 节 自测与验证）｜T2 实验发现平滑把 RPE 压低 2.3 倍，历史 RPE 数字混用了两种口径
- 2026-12-02 v19 · 新增 R-040 · MUST · 精度 A/B 必须报「邻域分布」，单点效应量必须超过邻域 σ 才算数：本仓库的跟踪链路是离散分支系统（关键帧插入与否、匹配 argmin、RANSAC 内点集），同一个二进制、同一份配置重跑逐位相同，但参数挪动 0.05% 就会跳到另一条轨迹分支。实测 fr2_desk 的 `Camera.depthScaleCorrection` 在 0.9600–0.9665（13 点）上 ATE 为 38.90–52.73 mm，均值 45.30、σ 4.34，而长期被当作「基线」的 0.9625 = 32.46 mm 是 −2.96σ 的离群值；`ORBExtractor.nFeatures` 995/1000/1005 = 61.87/32.46/36.84 mm 同样复现。因此：(a) 任何参数改动都要在同一参数邻域（≥3 点，跨度以 ±0.5% 起）上跑一组，报告均值/σ/最小/最大；(b) 单点 ATE 改善若小于该邻域 σ（当前判据：`|bestZ| = (min − mean)/σ` 的绝对值 ≤ 2 且关键帧数跨度 ≤ 2），视为噪声，不得写进验收、不得据此改默认值；(c) 分叉点要定位到具体关键帧（用 `build/compare_kf_timeline.js` 比对关键帧时间轴），只报 ATE 差值的分析不完整；(d) 降分支敏感度（σ）本身就是优化目标，与降 ATE 并列，不是附带好处。工具：`scripts/stability_probe.js`（`plan` 生成探针清单、`report` 汇总判据）、`build/probe_ensemble.sh`（串行跑完一组）。（第 8 节 自测与验证）｜新增 R-040：本轮实测证明 fr2 基线 32.46 mm 是 2.96σ 离群值，此前所有 <5 mm 的 A/B 结论都不可信，必须把「邻域分布 + 效应量」立成硬约束
