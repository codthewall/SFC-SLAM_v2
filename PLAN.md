# SFC-SLAM_v2 实现计划

> 状态：**规划稿 v1**（尚未开始写实现代码）
> 目标：从零实现一个模块化、可替换、类似 ORB-SLAM3 的视觉 SLAM 库；首版只支持 RGB-D（深度图 + 彩色图），优化用 LM（g2o），单线程、无回环，核心代码用 C++ 完成，真实相机后续再接。

---

## 1. 目标与范围

### 1.1 首版范围（P0–P8 里程碑）

| 维度 | 首版决定 | 依据 |
| --- | --- | --- |
| 相机 | 仅 RGB-D（深度图 + 彩色图） | ADR-0006 |
| 线程模型 | 单线程串行（跟踪 → 局部建图） | ADR-0005 |
| 特征 | OpenCV ORB | ADR-0003 |
| 优化 | g2o LM（PnP / MotionOnlyBA / LocalBA） | ADR-0004 |
| 回环 | 不做（跟踪丢失走占位逻辑） | ADR-0006 |
| 工具链 | Windows + MSVC + CMake + Ninja + vcpkg | ADR-0001 |
| 架构 | 模块化抽象接口，可逐块替换 | ADR-0002 |
| 评测 | 合成数据单测 + TUM RGB-D 数据集 ATE/RPE | Q8 |

### 1.2 明确不在首版范围

- 回环检测与回环闭合、本质图优化（P2 及以后）
- 单目 / 双目初始化与跟踪
- 三线程并行（跟踪 / 局部建图 / 回环）
- 重定位完整实现（首版仅留占位接口）
- 真实相机 / ROS 接入
- 自研 FAST/BRIEF/LM（P4 阶段替换）

### 1.3 成功标准（首版里程碑完成时）

1. `cmake --preset` + `cmake --build` 一次通过，`ctest` 全部绿。
2. 在 TUM RGB-D 序列（如 `freiburg1_xyz`、`freiburg2_desk`）上跑出完整轨迹。
3. ATE（绝对轨迹误差）数量级对标 ORB-SLAM2/3 RGB-D 报告值（同序列误差相差在一个合理倍率内，首版不做硬性对齐，只记录指标并观察趋势）。
4. 每个模块都有独立单测，几何/数值模块有对拍测试（R-026）。

---

## 2. 总体架构

### 2.1 模块划分与目录

```
SFC-SLAM_v2/
├── src/
│   ├── system/        # System 编排、Frame、跟踪状态机、Map 生命周期
│   ├── camera/        # Camera 抽象、PinholeCamera(RGB-D)、畸变模型
│   ├── features/      # FeatureExtractor 抽象、OrbExtractor(OpenCV)、FeatureMatcher
│   ├── map/           # MapPoint、KeyFrame、Map、CovisibilityGraph
│   ├── tracking/      # Tracker、MotionModel、Initializer(RGB-D)、关键帧决策
│   ├── mapping/       # LocalMapper、三角化、局部 BA、冗余剔除
│   ├── optimization/  # Optimizer 抽象、G2oOptimizer、顶点/边定义
│   ├── io/            # Settings(配置加载)、TUM 数据集读取、轨迹写入
│   └── utils/         # SE3/SO3 数学、计时、随机数
├── test/              # GoogleTest 单测，test_<module>.cpp 与模块一一对应
├── config/            # YAML 配置样例（相机内参、ORB 参数、阈值）
├── docs/              # 计划、ADR、术语表
├── CMakeLists.txt     # 顶层构建
├── CMakePresets.json  # 构建预设（msvc/ninja + vcpkg toolchain）
├── vcpkg.json         # 依赖 manifest
├── CODE-RULES.md      # 编码约束
└── GLOSSARY.md        # 领域术语
```

### 2.2 抽象接口（可替换性的核心，先定接口后写实现）

> 每个接口是「契约」，实现可替换；这是底层框架的骨架，也是后续自研替换 FAST/BRIEF/LM 的边界。

- **`Camera`**：`project3Dto2D` / `unproject2Dto3D` / `distort` / `undistort` / `hasDepth`；实现 `PinholeRgbdCamera`。
- **`FeatureExtractor`**：`extract(const cv::Mat& img) -> Features`；实现 `OrbExtractor`（OpenCV）。
- **`Optimizer`**：`solvePnP(...)` / `motionOnlyBA(...)` / `localBA(...)` /（预留 `poseGraphOptimization`）；实现 `G2oOptimizer`。
- **`FrameSource`**：`next() -> std::optional<Frame>` / `isDone()`；实现 `TumRgbdSource`，未来接真实相机也实现此接口。

### 2.3 数据流（首版单线程）

```
FrameSource ──► Frame(RGB + Depth)
                    │
                    ▼
            FeatureExtractor ──► 特征点 + 描述子
                    │
                    ▼
               Tracker（恒速模型 → PnP → MotionOnlyBA）
                    │
                    ├─ 位姿成功 ─► 关键帧判定 ─► KeyFrame 插入 Map
                    │                              │
                    ▼                              ▼
             (丢失 → 占位)                   LocalMapper（三角化 → LocalBA → 剔除）
```

### 2.4 关键数据契约（跨模块共享的类型）

- `Frame`：时间戳、RGB/Depth 图、特征点（`KeyPoint`）、描述子、当前位姿、`MapPoint` 关联。
- `MapPoint`：世界坐标、法向量、描述子、被哪些 `KeyFrame` 观测。
- `KeyFrame`：位姿、特征、观测的地图点、共视邻接关系。
- `Map`：`MapPoint` 集合 + `KeyFrame` 集合 + 共视图。
- 坐标系约定：**世界坐标系为右手系，深度为米制，图像坐标为像素（左上原点）**；写入 GLOSSARY 与代码头注释。

---

## 3. 实施阶段与步骤（每步含验收标准 + 回退点）

> 每步都是「一个原子 commit + 一个 tag」，回退 = `git checkout <tag>` 或 `git reset --hard <tag>`。
> 只有当前步验收标准**全部满足**才进入下一步；不满足则回退到上一步 tag 修完再进。

### P0 — 工程环境与骨架

#### 步骤 0.1：工具链与依赖就绪
- **目标**：MSVC Build Tools、CMake、Ninja 装好；clone vcpkg 并 bootstrap；`vcpkg install` OpenCV、Eigen、g2o、yaml-cpp、gtest、spdlog。
- **产出**：本机可用的工具链 + vcpkg 实例。
- **验收标准**：
  - `cl`、`cmake --version`、`ninja --version`、`vcpkg version` 均可用。
  - `vcpkg install` 六项依赖无报错完成。
- **回退点**：`tag p0.1-env`（环境本身不入库，仅记录；工具链重装即回退）。

#### 步骤 0.2：工程骨架
- **目标**：搭好目录结构、`CMakeLists.txt`、`CMakePresets.json`、`vcpkg.json`；一个空 `system` 模块 + 一个 smoke 测试。
- **产出**：可构建、可测试的空工程。
- **验收标准**：
  - `cmake --preset msvc` configure 成功。
  - `cmake --build --preset msvc` 编译成功。
  - `ctest` 跑通 1 个 smoke 测试（`test_system.cpp`）。
- **回退点**：`tag p0.2-skeleton`。

---

### P1 — 数学与相机模型

#### 步骤 1.1：SE3/SO3 数学工具
- **目标**：封装 Eigen 的 SE3/SO3 运算（旋转、平移、李代数 exp/log、坐标变换、左乘扰动）。
- **产出**：`src/utils/se3.h` + `test/utils/test_se3.cpp`。
- **验收标准**：
  - 对拍测试通过：与 Eigen 解析雅可比数值差分误差 < 1e-5；已知真值变换往返误差 < 1e-9。
  - 覆盖 exp/log 往返、乘法结合律、扰动求导。
- **回退点**：`tag p1.1-se3`。

#### 步骤 1.2：相机模型（针孔 + 畸变 + 深度）
- **目标**：`Camera` 抽象 + `PinholeRgbdCamera` 实现（TUM 标准：fx fy cx cy k1 k2 p1 p2 k3 + depthScale）。
- **产出**：`src/camera/camera.h`、`src/camera/pinhole_rgbd_camera.h/.cpp` + 单测。
- **验收标准**：
  - 投影→反投影往返误差 < 1e-6（有效域内）；畸变/去畸变对拍。
  - 用 TUM 样例内参构造相机，一个已知 3D 点投影到图像坐标与手算一致。
  - 畸变有效域之外的像素必须返回空值，不得返回 NaN 或带残差的近似坐标。
- **实施记录**：
  - 反解畸变用**牛顿法 + 解析 2×2 雅可比**，不用定点迭代。TUM freiburg1 的
    k2 = -0.9531 让定点迭代的微分增益 1 + 3k1r² + 5k2r⁴ 在 r ≈ 0.5 处趋近 0，
    图像外围发散；牛顿法在有效域内二次收敛，最坏往返误差 < 1e-6。
  - 该镜头径向映射在 r ≈ 0.740 折返，r_d 上界 0.6348（距主点约 328px）。
    图像四角 r_d ≈ 0.79 已超出上界，无唯一解 —— 归为模型定义域边界，
    由 `unproject` 返回 `std::nullopt`。帧处理阶段应丢弃这类角点。
  - 这条边界已用 `ValidDomainBoundaryMatchesClosedFormFoldBack` 与
    `CornersFallOutsideDistortionValidDomain` 两个用例固定成可回归的数字。
- **回退点**：`tag p1.2-camera`。

---

### P2 — 特征提取与匹配

#### 步骤 2.1：特征提取器
- **目标**：`FeatureExtractor` 抽象 + `OrbExtractor`（OpenCV ORB）实现，输出角点 + 描述子，按 ORB-SLAM3 的四叉树/网格分布方式做特征点均匀化（先用 OpenCV 输出 + 网格筛选取代，后续自研）。
- **产出**：`src/features/feature_extractor.h`、`src/features/orb_extractor.h/.cpp` + 单测。
- **验收标准**：
  - 同一图像两次提取结果一致（确定性）。
  - 特征点数量在配置目标值 ±合理偏差内；特征点空间分布均匀（分格统计无大块空白）。
  - 旋转/缩放后的图仍能提取到足够特征（≥ 配置下限）。
  - 关键点与描述子行数严格相等；每个关键点的 bearing 投回原像素误差 < 1e-6。
- **实施记录**：
  - 均匀化没有照搬分层四叉树，改成「**过采样 + 网格轮询**」：先提 nFeatures ×
    oversampleFactor 个点，按 gridCellSize 划网格，第 r 轮从每个非空网格各取
    第 r 优的点直到凑够目标数。均匀性接近四叉树，但 `selectUniformly` 是纯静态
    函数，不构造图像和相机就能单测——密集网格每轮最多贡献 1 个点这条性质被
    1000 点挤一格的构造直接验证（最终只拿到 5/100 名额）。
  - `bearing`（去畸变归一化射线）在**提取阶段**就算好并存入 KeyPoint：
    跟踪与三角化每帧都要用，放在提取阶段算一次比跟踪时重复牛顿迭代便宜得多。
  - 落在畸变有效域外的角点在提取阶段直接丢弃，保证下游拿到的 bearing 恒有效。
    这一条与 P1.2 的有效域边界是同一个约束，在此处落实。
- **回退点**：`tag p2.1-features`。

#### 步骤 2.2：特征匹配器
- **目标**：描述子匹配（Hamming 距离 + 最近邻距离比）+ 基础矩阵几何校验（RANSAC）。
- **产出**：`src/features/feature_matcher.h/.cpp` + 单测。
- **验收标准**：
  - 两帧已知位姿下匹配点正确率 ≥ 阈值（合成数据对拍）。
  - 距离比阈值剔除明显错误匹配；RANSAC 内点数与真值一致。
  - 描述子与关键点数量不一致、描述子类型非 CV_8U、两帧描述子字节数不同时必须返回空结果而不是越界读取。
  - 基础矩阵校验的 `inlierMask` 与返回的内点集合必须一致；RANSAC 求不出模型时返回空，不得放行全部输入。
- **实施记录**：
  - 匹配是**暴力 + 双向交叉检验**：1000 点规模是 1e6 次 Hamming 距离，比 FLANN
    建树更划算；点数涨到万级再换 LSH。Hamming 用 C++20 `std::popcount`，
    不用 `__popcnt`（MSVC 专有）也不用 `cv::norm(NORM_HAMMING)`（每对匹配构造
    Mat，分配开销大于计算）。
  - 最优/次优候选用 `BestCandidate{distance, index}` 把距离与索引一起记住。
    第一版只存距离，事后还得重扫一遍 O(n²) 才拿回索引——这个坑已在实现中修掉。
  - 交叉检验走**反向映射表**（O(train) 一张表），不重算一遍 findBestTwo。
  - **ratio test 取严格判据**「最优 >= nnRatio × 次优 即拒绝」，与 ORB-SLAM2 的
    `bestDist1 < nnratio * bestDist2` 一致。宽松的 `>` 只在「最优与次优完全相等」
    时表现不同：那时 ratio 是 0/0，无优劣可分，必须拒绝。这条差异被
    `RatioTestRejectsExactTie` 抓出来，改判据后通过。
  - 描述子字节数从 `descriptors.cols` 取，不写死 ORB 的 32 —— 换 64 字节的
    描述子（BEBLID 等）时匹配器不用改。
  - RANSAC 无模型时**返回空**而不是返回全部输入：放行错误匹配比丢帧更危险。
  - 坑：`EXPECT_THROW(FeatureMatcher(cfg), ...)` 里的 `FeatureMatcher(cfg)` 会被
    C++ 当成变量声明（most vexing parse），要求默认构造函数。必须写成
    `EXPECT_THROW(FeatureMatcher{cfg}, ...)`。
- **回退点**：`tag p2.2-matcher`。

---

### P3 — 配置与数据输入

#### 步骤 3.1：配置加载
- **目标**：`Settings` 值对象，用 yaml-cpp 读相机内参/畸变、ORB 参数、关键帧阈值、LM 迭代次数。
- **产出**：`src/io/settings.h/.cpp`、`config/tum_rgbd.yaml` + 单测。
- **验收标准**：
  - 解析样例 YAML 无报错，字段与定义一致；缺失字段给出明确错误。
  - 非法值（负焦距、depthScale=0）报错并拒绝启动。
  - 多处同时非法时一次返回全部错误，不逐条试错。
- **回退点**：`tag p3.1-settings`。

> **实施记录**
> - **偏离原计划：不做单例。** 原稿写的是 `Settings` 单例，落地改成值对象 + 参数传递。理由是单例让每个模块都隐式依赖全局状态，测试无法并行、也无法为不同用例配不同参数；而配置本来就该是「构造时传进去的东西」。字段全部必填（缺即报错），避免换了数据集却悄悄沿用旧默认值。
> - **不抛异常，用 `SettingsResult = std::variant<Settings, SettingsErrors>`。** 配置错误往往是好几条（换数据集少写几个字段），一次报全比逐条试错快；这也符合 R-020「返回带原因的错误，而不是裸 bool」。
> - **`checkIntAtLeast` 与 `checkDoubleAtLeast` 刻意拆成两个名字、不做重载。** 做成重载时 `checkAtLeast(field, 1e-9)` 会被隐式转成 `int 0`，负值就静默放过了。
> - `test_settings.cpp` 用 `TempYaml` 落真实临时文件再加载，而不是直接测内存解析：`loadSettings` 的对外契约就是「从路径读」，绕过文件入口会漏掉文件不存在、无权限这些分支。
> - 该测试要读仓库里那份 `config/tum_rgbd.yaml`，通过 `SFC_SOURCE_DIR` 编译定义注入源码目录绝对路径，避免 ctest 在不同工作目录启动时找不到文件。

#### 步骤 3.2：TUM RGB-D 数据集读取器
- **目标**：`FrameSource` 抽象 + `TumRgbdSource` 实现（读 `rgb.txt`/`depth.txt` 时间戳关联，读图 + 时间戳对齐）。
- **产出**：`src/io/tum_rgbd_source.h/.cpp` + 单测（用少量合成文件）。
- **验收标准**：
  - 能按时间戳正确配对 rgb 与 depth；错序/缺失帧按策略处理并记日志。
  - 读出的深度值除以 depthScale 后为米制。
  - 深度图必须按原样读（16 位量化值不能经 IMREAD_COLOR 压成 8 位）。
  - 读取失败的帧跳过并计数，不中断整条序列，也不静默丢弃。
- **回退点**：`tag p3.2-io`。

> **实施记录**
> - **拆成三层，而不是一个 `tum_rgbd_source.cpp` 全包。** `src/io/frame.h/.cpp` 放 `Frame` 数据契约与 `convertDepthToMeters`（纯像素运算）；`src/io/frame_source.h/.cpp` 放 `associateByTimestamp`（纯配对，不碰磁盘）、`parseTimestampFile` / `parseAssociationsFile`（纯文本解析）、`TumRgbdSource`（才做文件 IO）。这样「配对算错」和「图读不到」是可分辨的失败；纯函数也能穷举边界。
> - **配对用「枚举候选 + 按差值升序贪心」，不用单遍双指针。** TUM 的 depth 流比 rgb 流早约 15ms、两路时间戳互相交叉，单遍「指针不回退」会把已跳过的条目永久丢弃，起步那几帧直接配不上。候选生成阶段仍用滑窗保证 O(n·k)。并列差值时用时间戳兜底排序，保证同输入必得同输出。
> - **深度在读取层就换算成米制**（`Frame::depthMeters` 为 CV_32FC1、0 表示无效）。depthScale/depthMin/depthMax 是数据集属性，让每个下游各自换算迟早出现两处阈值不一致，而这种不一致在轨迹上只表现为「莫名其妙的精度下降」。
> - **深度必须 `IMREAD_UNCHANGED` 读。** TUM 深度 PNG 是 16 位量化值，`IMREAD_COLOR` 会把它压成 8 位，量程直接损失 256 倍。
> - **踩到的实质 bug：float 除法的边界掉值。** 原先写 `meters /= static_cast<float>(depthScale)` 再用 float 比较范围，结果 `500/5000` 在 float 下略小于 `0.1f`，量程下限那一圈像素被静默裁成无效。改成在 double 里做除法与范围比较后通过。`KeepsBoundaryValues` 这个用例就是钉这条的。
> - `test_frame_source.cpp` 59 个用例里 34 个属于本步，覆盖：量化值换算、逐像素独立值、范围裁剪、闭区间边界、浮点输入按米制处理、空输入/非法参数/多通道拒绝、时间戳文件解析（注释/空行/字段不足/非数字/空文件/文件缺失）、关联文件解析、配对（最近邻、深度流领先、超容差、竞争取最小差、一对一、空输入、输出排序、并列确定性、负容差）、数据源（正常读取、关联文件优先、损坏帧跳过并计数、目录缺失、时间戳文件缺失、深度参数非法、无法配对）。

---

### P4 — 地图数据结构

#### 步骤 4.1：Map / KeyFrame / MapPoint + 共视图
- **目标**：三个核心数据结构 + 共视图构建与查询（`getBestCovisibilityKeyFrames`、加/删观测）。
- **产出**：`src/map/map_point.h/.cpp`、`src/map/key_frame.h/.cpp`、`src/map/map.h/.cpp`、`src/map/covisibility_graph.h/.cpp` + 单测。
- **验收标准**：
  - 构造/销毁无泄漏（必要时用 sanitizer/内存检查）。
  - 共视图查询结果与手工构造的观测关系一致；观测增删后图同步更新。
  - 加锁顺序满足 R-021（Map → KeyFrame → MapPoint）。
  - 跨 Map 的同编号对象必须被拒绝，不能仅凭编号认亲。
  - 摘除关键帧/地图点后两侧观测与共视图都不留残留（`edgeCount`/`nodeCount` 归零）。
- **实施记录**：
  - **观测关系的写权限收进 `Map` 一个入口。** `KeyFrame::addObservation` 与
    `MapPoint::addObservation` 都是 private，`Map` 是唯一 friend；两者互相只存
    非拥有裸指针，`Map` 用 `shared_ptr` 独占持有。任何一处漏同步，症状都不是崩溃，
    而是「局部建图少优化了几帧」或「地图点被误剔除」，表现为精度缓慢劣化——这种
    bug 只能靠把不变量收进单一入口来预防。
  - **共视图单独成类，只允许增量修改。** 权重是观测关系的派生量；派生量散落在各个
    KeyFrame 里手写更新，一旦某条路径忘了维护就永久不一致，所以图只保留一份，
    且只有 `addWeight` 一个修改口。权重降到 0 及以下时**连边和空节点一起摘掉**，
    这样 `nodeCount`/`edgeCount` 才是可断言的数字。
  - **顺序必须可复现。** 邻接表用 `std::map` 而非哈希容器，邻居排序是「权重降序、
    并列时按关键帧编号升序」。并列时若不定序，同一份观测数据在不同运行下会取到
    不同的前 N 个邻居，局部建图结果随之漂移，问题会伪装成「精度不稳」。
  - **踩到的 bug 一：按编号认亲。** 初版 `addObservation` 只查 `mKeyFrames.find(id)`
    是否存在，于是两个不同 `Map` 各自从 1 发号、编号撞上时，外部对象被当成自己的。
    改成**比对指针身份**（`slot->second.get() == keyFrame`）。跨 Map 的用例
    `AddObservationRejectsForeignObjects` 钉这条。
  - **踩到的 bug 二：`setBad()` 之后再 `erase` 是无意义的。** `Map` 是唯一所有者，
    `eraseMapPoint` 返回时对象已析构，标记无人能读到。「坏点」这个状态该由
    LocalMapping 在请求摘除**之前**自己置上（P7.3），那是给同一帧内还在读它的代码看的。
    测试里改为按编号查 `mapPoint(id) == nullptr` 来断言，而不是解引用已释放指针。
  - **`eraseMapPoint` 用两两枚举减权重，不走逐条 `eraseObservation`。** 后者是逐条
    减，减到最后一对时 `mapPoint` 已经没有剩余的观测者，中间那些配对会被漏掉。
  - 编号从 1 开始、永不复用，`0` 保留为「无效编号」哨兵——日志里出现
    `keyFrame=0` 就能一眼看出是未初始化而非某个真实帧。
  - `revision()` 在所有结构变化处自增（`touch()` 统一打点），给上层做「地图变了没」
    的廉价判断，不作时间戳或持久化依据。
  - 本步不做内部加锁：首版单线程（ADR-0005），P2 拆三线程时按 R-021 的
    Map → KeyFrame → MapPoint 顺序加锁，**调用顺序不变**，因此现在写好的调用路径不用改。
- **回退点**：`tag p4.1-map`。

---

### P5 — 优化后端

#### 步骤 5.1：Optimizer 抽象 + g2o 实现
- **目标**：`Optimizer` 抽象，`G2oOptimizer` 实现 PnP（3D-2D）、MotionOnlyBA（固定地图点优化单帧位姿）、LocalBA（优化局部关键帧位姿 + 地图点），LM 求解。
- **产出**：`src/optimization/optimizer.h/.cpp`、`src/optimization/reprojection_edge.h/.cpp`、`src/optimization/g2o_optimizer.h/.cpp` + 单测（`test/test_optimizer.cpp` 配置与位姿精化、`test/test_optimizer_ba.cpp` 局部 BA、`test/test_reprojection_edge.cpp` 雅可比对拍、`test/optimizer_scene.h` 共享场景、`test/synthetic_geometry.h` 共享几何工具）。
- **验收标准**：
  - 合成数据：已知真值位姿 + 加噪声，优化后恢复到位姿误差 < 阈值（PnP/MotionOnlyBA）。
  - LocalBA 在少量关键帧 + 地图点上收敛，重投影误差下降。
  - 与直接手写 LM 对拍（或与 g2o 内置解析雅可比数值差分 < 1e-5）。
  - 位姿不够约束（有效观测 < 3 条）、初值非刚体变换、观测下标越界时必须返回带原因的错误，不做静默钳制。
  - 相机背后或落在畸变有效域外的观测必须被跳过并计数，不能进入残差。
- **实施记录**：
  - **接口吃 `camera::Camera` 而不是只吃内参。** 观测像素是**未去畸变**的原始坐标，
    归一化平面测量由 `Camera::unproject` 给出。若让调用方自己换算，早晚出现
    「有人传去畸变后的像素、有人传原始像素」的混用，而这种错误在轨迹上只表现为
    「精度缓慢劣化」，不会崩。
  - **重投影边必须自己写，不能用 g2o 的 `EdgeProjectXYZ2UV`。** 那个边只接受单个
    `focal_length`（隐含 fx == fy），而 TUM 是 fx=517.3 / fy=516.5。取平均会让主点
    以外的点在 u 方向产生系统性偏差，表现为「BA 收敛了但轨迹一直往外漂」。
    自写边同时是「解析雅可比 vs 数值差分」这条验收的载体。
  - **误差定义在归一化平面，信息矩阵取 `diag(fx², fy²)`。** 归一化平面里的
    「1 个单位」在不同焦距下对应不同像素数；乘上 `diag(fx², fy²)` 后 chi² 的量纲
    回到像素平方，Huber 的 delta 才能按「像素」直觉地给（默认 1.0 px）。
  - **项目位姿方向与 g2o 相反，必须在边界转换。** 本项目 `utils::Mat4` 是
    `T_world_camera`（`X_w = R·X_c + t`）；g2o 的 `VertexSE3Expmap` + 重投影约定是
    `Y_camera = R·X_w + t`，即 `T_camera_world`。`toSe3Quat` 取逆、`fromSe3Quat`
    再取逆。不转不会崩，症状是「优化跑满迭代、chi2 纹丝不动」——因为初值把相机
    放在了完全错误的位置。同理 `isInFront` 必须用 `Rᵀ(X_w − t)`。
  - **鲁棒核的所有权归边自己。** `OptimizableGraph::Edge::~Edge()` 里调
    `release(_robustKernel)`，即边会在析构时 delete 它。所以每条边独立
    `new g2o::RobustKernelHuber()` 交给 `setRobustKernel`，**绝不能**再放进
    外部的 `unique_ptr` 容器管一次（会 double free，表现为空栈的 0xC0000005）。
    也不共享同一个核实例：`setDelta` 是核的成员状态，共享后调一次 delta 全部边跟着变形。
  - **`_jacobianOplusXi/Xj` 是 `Eigen::Map`，只有在 g2o 的 `linearizeOplus(JacobianWorkspace&)`
    流程里才被 placement-new 分配。** 直接调 `edge.linearizeOplus()`（无参数版）写的是
    空指针。因此 `ReprojectionEdge` 额外暴露 `jacobianWithRespectToPoint()` /
    `jacobianWithRespectToPose()` 两个返回普通矩阵的 getter，`linearizeOplus()` 内部
    改为调它们赋值；单测走 getter，不碰 Map。
  - **逐轮收敛检测要把 lambda 写回 `setUserLambdaInit`。** 为检查 chi² 相对下降而反复
    调 `optimizer.optimize(1)` 时，每次进入 `solve` 都以 `iteration == 0` 开头，于是
    `_currentLambda = computeLambdaInit()` 被重置。若不把上一轮的 `currentLambda()`
    写回 `setUserLambdaInit()`，自适应阻尼每轮清零，LM 退化成固定阻尼的 Gauss-Newton，
    在噪声稍大的场景会来回震荡。
  - **求解器用 `BlockSolverX`（Dynamic）+ `LinearSolverEigen`（SimplicialLLT）。**
    motion-only BA 没有点顶点、local BA 帧数可变，Dynamic 一份代码覆盖两种形状；
    不用 CHOLMOD 是为了避免 Windows 上再背一套 SuiteSparse DLL，局部窗口规模下
    Eigen 的 LLT 够快。
  - **测试用的 `rotationError` 必须走 `AngleAxisd::angle()`，不能用
    `acos((trace−1)/2)`。** 后者在夹角趋近 0 时导数发散，双精度 trace 的舍入会被
    放大成约 1e-8 弧度——于是「已经收敛到机器精度」被断言成「没收敛」。这个坑最初
    伪装成「优化器把位姿推远了 2.4 米」，实际残差只有 2.1e-8。
  - **共享场景与确定性随机抽到 `test/optimizer_scene.h`。** 位姿精化与局部 BA 两个
    测试文件必须用同一套撒点与扰动方式，否则「同样 40 点、同样 0.04m 扰动」在两边
    含义不同，阈值无法互相参照；同时满足 R-012 的单文件 400 行上限。
- **回退点**：`tag p5.1-optimizer`。

---

### P6 — 跟踪

#### 步骤 6.1：RGB-D 初始化（首帧建图）
- **目标**：首帧作为第一个 `KeyFrame`，用深度反投影生成初始 `MapPoint` 集合。
- **产出**：`src/tracking/initializer.h/.cpp` + 单测（`test/test_initializer.cpp`、`test/test_initializer_errors.cpp`、`test/initializer_fixture.h`）。
- **验收标准**：
  - 合成首帧 + 已知深度，反投影出的地图点 3D 坐标与真值一致。
  - 深度缺失区域的地图点被正确跳过。
  - 三类跳过（图像外 / 深度为 0 / 超量程）分别计数，不静默丢弃。
  - 点数不足时返回带原因的错误，**且地图保持不变**（不留半成品）。
- **实施记录**：
  - **先空跑再写地图**。实现分两遍：第一遍只统计可用点，达到 `minMapPoints` 才在第二遍真正创建关键帧与地图点。理由：一旦先建了关键帧再发现点数不足，地图就处于半成品状态 —— 上层既不能重试（会重复建帧）也不能继续（跟踪必然凑不够内点），只能整图丢弃重来。`test_initializer_errors.cpp` 的 `expectCleanFailure` 把这条钉成断言。
  - **深度是光轴 Z，不是欧氏距离**。相机系坐标 = `bearing * depth(Z)`。TUM 的 16 位深度量化值就是沿光轴的 Z，若按欧氏距离缩放，图上越靠边缘的点偏得越多，而症状只是「初始化后精度不佳」。`FirstFramePoseBecomesWorldOrigin` 直接断言 `position().z() == depth`。
  - **`bearing` 复用提取阶段的去畸变结果**。`features::KeyPoint::bearing` 在 P2.1 提取时就填好了归一化射线，初始化不必再对每个特征做牛顿迭代去畸变；落在畸变有效域外的像素在提取阶段已被丢弃，因此这里不会出现「射线无效」的第四类跳过。
  - **深度图类型必须是 `CV_32FC1`**。上游若忘了走 `convertDepthToMeters`（16 位原始量化值），错误的量级是 5000 倍，但症状又会伪装成「初始化成功、跟踪全崩」。所以这里直接拒绝非 `CV_32FC1` 输入，并在错误文本里点名该先调哪个函数。
  - **深度范围取闭区间**。`[depthMin, depthMax]` 两端都保留，`KeepsDepthRangeBoundaries` 用 0.1 / 10.0 两个边界值固定这条。
  - **配置校验在构造时抛 `std::invalid_argument`**。深度范围反转、`minMapPoints == 0`、`depthMin < 0` 都是编程错误，属启动期就该暴露的问题，不该等到跑数据时才以「初始化失败」的形式出现。
- **回退点**：`tag p6.1-init`。

#### 步骤 6.2：恒速模型 + PnP 跟踪
- **目标**：恒速运动模型预测初值 → 投影上一关键帧地图点到当前帧 → `solvePnPRansac` → `MotionOnlyBA` 精化位姿。
- **产出**：`src/tracking/tracker.h/.cpp`、`src/tracking/motion_model.h/.cpp` + 单测。
- **验收标准**：
  - 合成连续帧（已知运动），跟踪位姿误差 < 阈值。
  - 内点数不足时正确判定跟踪失败并进入丢失分支。
- **实施记录**：
  - **外推必须写成 `T_first * D^α`（右乘），不是世界系左乘 `V^α * T_last`**。后者在 α=1 时恰好正确，α=2 时会把末位姿多乘一次，预测点指数级偏离；症状是「前几帧正常，几十帧后突然跟丢」，而单帧测试根本看不出来。`test_motion_model.cpp` 的 `ExtrapolatesConstantTranslation` 直接用 α=2 钉住这条。
  - **速度取窗口首尾两个采样，不是最后两帧**。窗口内取首尾相当于对位移求平均，单帧抖动（PnP 偶发几毫米误差）不会被直接放大成速度尖峰。`UsesWindowEndpointsNotJustLastTwo` 用 window=3、首尾跨 2s、问 t=3 的 α=1.5 来区分两种实现。
  - **内点不用 RANSAC 的 `inliers.size()`，改用最终位姿重投影重算**。RANSAC 的内点集是在若干候选模型里挑出的那个最优模型上统计的，与 BA 之后的位姿不是同一口径。两个口径混着比，会把「BA 让内点变多」判成「变少」，于是每次精化结果都被无谓丢弃——表现是 `refined` 永远为 false，但精度看不出明显问题，极难发现。
  - **BA 只在「内点不减少」时才采纳**。优化器在病态配置下（阻尼初值过大、观测近乎共面）可能把位姿推远。无条件接受会让本可成功的帧出现无故丢失，而且日志里只有一句「内点不足」，看不出是优化器干的。失败只记 `warn`，保留 PnP 解。
  - **参考帧与当前帧的相机模型必须是同一实例**。混用两套内参时投影全部偏掉，症状只是「内点很少」，无从回溯。这条被提成 `kInvalidInput` 而非计入跳过数。
  - **拆成 projection_match / pnp_solver / tracker 三个文件**（R-012）。更重要的是失败原因分层：对应不够（匹配问题）、求不出解（PnP 问题）、解的质量不够（内点问题）三类错误在日志里必须能区分，全塞进一个函数最后只剩一句「跟踪失败」。
  - **OpenCV 外参方向与项目相反，在边界双向取逆**。项目统一 `T_world_camera`，OpenCV 的 `(rvec, tvec)` 是 world→camera。写反了 PnP 会「求解成功但位姿完全不对」，且在单位阵附近看不出来——所以转换只在 `pnp_solver.cpp` 的两个函数里做，其他地方不碰 Rodrigues。
  - **第 1 帧必然没有速度预测**。只有一个采样时 `predict()` 返回 `nullopt` 是设计使然，此时退化成零速度假设、直接拿参考帧位姿当初值。测试最初把这条当失败，属于断言写错而非实现错误。
- **回退点**：`tag p6.2-track`。

#### 步骤 6.3：关键帧插入判定
- **目标**：照搬 ORB-SLAM3 判定：距上关键帧 ≥ N 帧 且 局部建图空闲 且 跟踪质量（地图点比例/内点数）达标。
- **产出**：`src/tracking/keyframe_decision.h/.cpp` + 单测。
- **验收标准**：
  - 边界条件（帧数阈值、建图忙、内点比例）逐条命中测试通过。
  - 判定输出与配置阈值严格一致。
- **实施记录**：
  - **输入全用「计数」，比例在判定器内部算**。调用方各自算比例时，分母取谁也不统一（参考帧可见点数？上一帧跟踪成功数？），而比例算错只会表现为「插入节奏不对」，极难定位。
  - **分母为 0 一律判不插入，不是「0/0 算达标」**。参考帧没有可见地图点时，跟踪比例不存在；此时插进去的关键帧观测不到东西，只会给 P7 的三角化制造垃圾。`RejectsWhenReferenceHasNoMapPoints` 与 `RejectsWhenNoCorrespondences` 分别钉住两个分母。
  - **闸门顺序即日志优先级**：帧数 → 建图忙 → 跟踪比例 → 内点比例。前两条与场景质量无关，把这两类拦截排前面，日志里出现质量类原因时就不必怀疑是不是调用节奏问题。
  - **与 ORB-SLAM3 的差别，写在这里而不是藏着**。原版是 `(c1 || c2) && c3` 的析取形式，其中 c2 允许「跟踪变弱」时无视帧数间隔强行插帧。首版还没有那一路信号（跟踪强弱要到 P6.4 的 LOST 状态才成型），按 PLAN 的显式描述取合取。代价是快速运动时可能插得偏晚。**已在 P8.2 补齐 c1b（强制插帧）并修正 c2 的判据方向**，详见步骤 8.2 实施记录；现行实现与 ORB-SLAM3 同为析取形式。
  - **状态机留在调用方**。「距上一关键帧多少帧」由上层持有，判定器是纯函数——这样单测不需要构造时间序列，也避免了「判定器自己维护计数器、外部又改一次」的双重真相。
  - **阈值与 `config/tum_rgbd.yaml` 的 Tracking 段一一对应**（20 / 0.9 / 0.25），`DefaultConfigMatchesSettings` 用字面量固定这层对应关系，避免以后改默认值时两边漂移。
- **回退点**：`tag p6.3-keyframe`。

#### 步骤 6.4：跟踪丢失占位
- **目标**：丢失时置 `LOST` 状态，输出日志，不做重定位（留接口 `relocalize()` 占位）。
- **产出**：`src/tracking/tracker` 状态机扩展 + 单测。
- **验收标准**：
  - 连续丢帧进入 LOST；不崩溃、不产生脏地图；接口可调用且返回「未实现」。
- **实施记录**：
  - **状态机没有塞进 `Tracker`，而是新开 `TrackingSession`**（`src/tracking/tracking_session.h/.cpp`）。`Tracker` 是无状态的纯求解器——同一次输入跑两遍必须给出同一位姿（`TrackingIsRepeatable` 钉住这条）。把「连续失败几帧」这类跨帧计数放进去，`Tracker` 就变成有状态对象，两次调用结果不再可比，也无法在测试里单独构造「第 2 帧失败」的场景。改动落在 `tracker` 目标之外，但同属 tracking 模块，回退点仍对应本步骤。
  - **LOST 期间直接短路，不调 `Tracker::track`**。旧参考帧与当前视野已经对不上，硬解会产出「PnP 成功、内点数达标、位姿完全错」的结果——比明确失败危险得多，那条位姿一旦进地图就再也纠不回来。`LostShortCircuitsBeforeTrackerValidation` 传 `camera = nullptr` 断言返回的是 `kLost` 而不是 `kInvalidInput`，确保短路发生在校验之前。
  - **只有迁移那一帧打 `error`，其后的失败打 `warn`**。丢失后每帧都刷 `error` 会把日志淹没，恰好埋掉「什么时候丢的」这个唯一有用的信息。`FailureCounterSaturatesInLost` 顺带断言计数停在阈值上而非无限累加，否则日志里的「连续失败 N 次」会失去意义。
  - **`enterLost` 是瞬时事件，不是状态**。它只在越过阈值的那一帧为 `true`，后续帧为 `false`。上层用它决定「要不要建新关键帧/清空参考帧」，用 `state()` 决定「这一帧该不该跟」——两件事分开，不必让调用方自己比较前后状态。
  - **`relocalize()` 明说未实现，且不改状态**。占位接口返回 `kRelocalizationUnavailable` 而非 `false`/空位姿：后者会让调用方以为「试过但失败了」，前者才能表达「这条路还没通」。调用它也不恢复状态，避免「调用过就当已恢复」的误判。
  - **失败路径不碰地图**。跟踪与状态机全程只读地图（`LostLeavesMapUntouched` 断言 `revision()`/关键帧数/地图点数均不变）。地图只有 `Map` 一个写入口，这条约束在 P5 就已成立，这里补测把它固化下来。
- **回退点**：`tag p6.4-lost`。

---

### P7 — 局部建图

#### 步骤 7.1：三角化新地图点
- **目标**：新关键帧与共视关键帧匹配，三角化生成新 `MapPoint`，做深度/重投影/视差校验。
- **产出**：`src/mapping/local_mapper.h/.cpp`（三角化部分）+ 单测。
- **验收标准**：
  - 合成两帧已知位姿 + 匹配，三角化 3D 点与真值误差 < 阈值。
  - 视差过小/深度异常的匹配被剔除。
- **实施记录**：
  - **三角化拆成 `triangulation`（几何）+ `local_match`（配对）+ `local_mapper`（编排）三层**。原始写法把三件事塞在一个文件里，实测 458 行，直接撞上 R-012。更要紧的是职责不同：`triangulation.h` 是纯函数——给两视角观测，出世界坐标或被拒理由，不碰地图也不碰特征；`local_match` 负责「在伙伴帧的几十像素窗口里找描述子最近且未被占用的特征」；`local_mapper` 只做编排（取共视邻域、逐特征尝试、成功就写地图）。分开之后三角化可以脱离地图单独对拍，这也是 `test_triangulation.cpp` 能摆出画面成像不了的极端几何（正交射线 90° 视差）的原因。
  - **没有复用 `FeatureMatcher`**。它是整帧对整帧的通用匹配：全量 Hamming 距离、双向校验、ratio test 一律照做。局部建图的场景窄得多——两端位姿已知、候选能用深度投到伙伴帧、搜索能收到几十像素、且必须跳过「已关联地图点」的特征。硬套通用匹配会先在全图里找一遍再筛，既慢又会把远处的重复纹理拉进候选。`local_match.cpp` 因此只保留一次窗口内扫描 + 单向 ratio test。
  - **窗口内只有一个候选时不做 ratio test，直接放行**。标准做法是「次近邻不存在则拒绝」，但这里搜索窗被几何收窄到几十像素，窗内只有一个特征往往意味着该位置确实只有一个特征，拒绝会白白丢掉大量正确配对。真正的守门人是后续的视差/深度/重投影三道几何校验——它们能拦住错误配对，而 ratio test 拦不住。`RejectsMatchesWithTooSmallParallax` 就是「匹配通过、几何拒绝」这条路径的证明。
  - **校验顺序是视差 → 深度 → 重投影 → 实测深度比对，不能换**。视差小时解本身没有可信度，此时报「深度越界」只会误导诊断——真正的病因是两帧几乎在同一条射线上。实测深度比对放在最后，因为它是最强也最贵的判据：只有几何解已经可信，拿它跟深度图对比才有意义。`ParallaxIsCheckedBeforeMeasuredDepth` 钉住这条顺序。
  - **视差用 `atan2(|a×b|, a·b)` 而不是 `acos(a·b)`**。后者在接近 0 和 π 时会把舍入误差放大成好几度，而 1° 的视差下限恰好就工作在「接近 0」这一段——用 `acos` 会让边界判定随噪声抖动。这条与 `se3`/`so3` 里避免 `acos((trace−1)/2)` 是同一个理由。
  - **种子点只用新关键帧的深度，伙伴帧深度只用于验证**。种子点决定三角化从哪儿出发，两个来源混用会让「点建在哪」依赖哪一帧先被处理。伙伴帧的深度改作独立证据：解出的深度与它的差超过 `max(minDepthDiscrepancyMeters, maxDepthDiscrepancyRatio × |measured|)` 就拒绝。这个容差是相对的——远处点的绝对误差天然更大，用固定阈值会把整片远景判死。
  - **一个特征只跟第一个成功的伙伴帧建点，成功即 `break`**。继续试其余伙伴帧只会得到同一个 3D 点的近似副本，却会把共视权重虚增（`Map::addObservation` 每加一条观测就给共视边 +1），让共视图失真。失败时记录**第一个**伙伴帧的失败原因而非最后一个：它是共视最强的那个，病因比最后一个更有诊断价值。
  - **标记为 `bad` 的地图点不占位**。`mappedFeatureMask` 跳过 `isBad()` 的点，让对应特征重新成为候选。否则地图里会永远留着一个错点，而那个特征也再也不更新——这是 `ReTriangulatesMapPointsMarkedBad` 要防的退化。
  - **一次调用内先把伙伴帧和占用掩码快照下来**。三角化途中地图会不断新增点，边遍历边查会让结果依赖遍历顺序；快照之后同一份输入永远给出同一份输出，`RepeatedCallsDoNotDuplicatePoints` 用它钉住「第二次调用一点不建」。
  - **`TriangulationSummary` 把失败分成四类而不是一个总数**。`skippedWithoutDepth`（深度图的洞）、`skippedWithoutMatch`（描述子没匹配上）、`rejectedByGeometry`（匹配上了但几何不过关）、`rejectedByUnprojection`（像素越界或去畸变不收敛）分别对应完全不同的修法。混成一个数字就只能猜地图为什么稀疏。`FailureCountsAccountForEveryCandidate` 断言四类之和加上建成的点数恰好等于候选数，多算漏算都会被抓住。
- **回退点**：`tag p7.1-triangulate`。

#### 步骤 7.2：Local BA
- **目标**：调用 `Optimizer::localBA` 优化当前关键帧及其共视邻域位姿 + 地图点。
- **产出**：`src/mapping/local_ba.h/.cpp` + 单测（计划原文写的是 `local_mapper.h/.cpp` 的 LocalBA 部分，偏离理由见实施记录第 1 条）。
- **验收标准**：
  - 局部重投影误差优化后下降；与 g2o 直接调用结果一致（对拍）。
- **实施记录**：
  - **LocalBA 另开文件 `local_ba.h/.cpp`，没塞进 `local_mapper.h/.cpp`**。计划原意是让它跟三角化共处一个模块文件，但 `local_mapper.cpp` 在 P7.1 结束时已经 319 行，再塞进取窗口 + 组装 + 校验 + 回填的约 280 行会直接撞 R-012。除了行数，两者依赖也不同：三角化是闭式几何，不需要 `sfc_optimization`；LocalBA 的整个存在意义就是那一次 `localBundleAdjustment` 调用。文件分开才能让 `sfc_mapping` 的链接依赖说得清（P7.2 起这个目标才链上 `sfc_optimization`）。模块仍是 mapping，回退点不变。
  - **窗口分成「自由帧」和「固定帧」两堆，当前关键帧被钉死在自由帧首位**。少任何一边都会退化：全部自由时整窗可以平移旋转而残差不变（BA 的零空间）；全部固定时又什么都没优化。钉住当前关键帧消掉窗口整体的位姿自由度，固定帧（自由帧的共视邻居）把窗口里的点接到地图其余部分——没有它们，窗口可以连同所有点一起缩放而残差同样不变，解会毫无意义地塌陷。`FixedFramesKeepTheirPoses` 断言窗口里至少有一个固定帧，就是防这条退化。
  - **固定帧与自由帧用同一个 `std::set<std::uint64_t>` 去重**。收集固定帧时要同时做两件事：排除已经成为自由帧的关键帧（否则同一个 KeyFrame 会拿到两个不同的 `BaFrame` 下标，观测被拆到两处），以及固定帧之间去重（两个自由帧可能共享同一个邻居）。这两个职责天然是同一个集合操作，`excluded.insert(id).second` 一次判断同时完成。
  - **`LocalBaSummary` 保留 `window` / `windowPoints` 的顺序**。这两个 vector 的下标就是交给求解器的 `BaFrame` / `BaPoint` 下标——只有保留它，`MatchesDirectG2oCall` 才能拿同一份输入直调 g2o 再按位比对。若只返回「优化了几帧几个点」这种统计量，对拍就退化成「两边都跑一遍然后比最终地图」，中间任何一步的错位都查不出来。
  - **求解结果先整体校验，再整体回填（全有或全无）**。`validateResult` 逐帧查 `isRigidTransform`、逐点查 `allFinite`，任何一条不过就整批丢弃、地图一个字节都不改。半途写回的危害是地图进入「部分优化」状态：帧 A 用了新位姿、帧 B 还是旧的，三角化会据此建出错误的点，而且这种损坏不可回滚。`DiscardsNonRigidSolution` 构造一个 `pose(0,0)=2.0` 的非刚体解，断言一帧都没被写回。
  - **失败路径统一走 `std::variant<LocalBaSummary, OptimizationError>`，不抛异常**。局部优化失败（求解器不收敛、观测全被跳过）在长序列上是正常分支，用异常表达会逼调用方在每个关键帧外面套 try/catch。错误码沿用 `optimization::OptimizationErrorCode`，不另起一套枚举——调用方已经在 `Tracker` 里处理过同一族的错误。
  - **固定帧只回填「不动」这件事，但仍出现在 summary 里**。`applyResult` 对 `frames[index].fixed` 的帧跳过 `setPose`，却照样 push 进 `window`。理由是诊断：出问题时需要知道窗口究竟覆盖了哪些帧、哪一帧是锚点；如果 summary 只报自由帧，看到「优化了 3 帧」就无从判断锚点在哪。
  - **观测按「地图点编号升序」组装**。`collectPoints` 用 `std::map<std::uint64_t, ...>` 累积再按序输出，而不是走 `std::unordered_map` 或多轮遍历。求解器对边顺序敏感（LM 的数值路径会变），编号序让同一份地图两跑逐位相同，对拍才有 1e-9 的意义。
  - **`minObservationsPerPoint` 的下限是 2，不是 1**。只有一条观测的点在 BA 里是纯自由变量：残差只约束它沿射线方向的位置，垂直方向完全无约束，优化会把它推到任意远处。这类点该在 P7.3 被剔除，不该在 P7.2 参与优化。
  - **`RecordingOptimizer` 作为测试夹具而不是给生产代码留钩子**。对拍需要「交给求解器的原始输入」这份中间产物，但生产路径没有任何理由把它存下来。测试里用装饰器模式包一层 `G2oOptimizer`，既拿到了输入又不污染 `adjustLocalMap` 的签名——这也是 `adjustLocalMap` 吃 `const Optimizer&` 而不是吃具体 `G2oOptimizer` 的直接收益。
- **回退点**：`tag p7.2-localba`。

#### 步骤 7.3：冗余关键帧/地图点剔除
- **目标**：剔除观测不足的地图点、冗余关键帧（90% 以上地图点被 ≥3 关键帧观测则剔除）。
- **产出**：`src/mapping/local_culling.h/.cpp` + 单测（计划原文写的是 `local_mapper.h/.cpp` 的剔除部分，偏离理由见实施记录第 1 条）。
- **验收标准**：
  - 冗余判定命中条件逐条测试；剔除后 Map 与共视图一致。
- **实施记录**：
  1. **剔除另开文件 `local_culling.h/.cpp`，没塞进 `local_mapper.h/.cpp`**。`local_mapper.cpp` 在 P7.1 结束时已 319 行，剔除的判定 + 执行约 260 行会撞 R-012；更要紧的是依赖不同：剔除只读 `Map` 的观测与共视接口，既不碰相机也不碰几何，和三角化没有任何共用代码。文件分开后 `local_culling` 不需要新增任何链接依赖，`sfc_mapping` 的链接列表没变。
  2. **判定与执行分成两层公开函数**：`decideKeyFrameRemoval` 吃一个 `KeyFrameCullingInput` 快照、返回 `KeyFrameCullingDecision`，完全不碰地图。这样四条闸门（坏帧 → 当前帧 → 点数不足 → 比例未达阈值）可以逐条单测，不需要为每条造一张地图；地图层的 `cullMapPoints` / `cullKeyFrames` 只负责「统计快照 → 调判定 → 执行摘除」。
  3. **闸门顺序是坏帧 → 当前帧 → 点数 → 比例**。坏帧排在当前帧之前：两个标记同时成立时若报「当前帧保留」，调用方就不会清掉这个已失效的帧，地图里留着一条永远不被处理的记录。点数闸门排在比例之前：2 个点全冗余也是 100%，样本太小没有统计意义。
  4. **比例判据是严格大于 `redundantKeyFrameRatio`，不是大于等于**。等于 0.9 时该帧还有 10% 的点是独有的，摘掉就永久丢了这部分约束；`KeepsWhenRatioEqualsThreshold` 钉住这条边界。
  5. **`liveObserverCount` 不用 `MapPoint::observationCount()`**。后者是观测条数，包含已判坏的帧；坏帧不再贡献任何约束，把它算进「已充分约束」会让冗余比例虚高，把该保留的帧判成冗余。`IgnoresObservationsFromBadKeyFrames` 与 `SkipsBadObserversWhenCountingSupport` 各钉一侧。
  6. **先 `setBad()` 再 `erase`，两步都要**。Map 是唯一所有者，`eraseMapPoint` 之后对象立即析构，指针立刻悬垂；`Map` 自己刻意不 `setBad`（`src/map/map.cpp` 注释写明判定属于局部建图）。先置坏让并发的跟踪/邻域查询立刻跳过它，再摘除让地图与共视图收敛。
  7. **`CullingSummary` 记编号不记指针**。剔除之后 `MapPoint*` / `KeyFrame*` 全部悬垂，`removedMapPointIds` / `removedKeyFrameIds` 用编号才能让调用方安全地回查「这个对象还在不在」（`map.keyFrame(id) == nullptr`）。
  8. **先摘点再摘帧，顺序不能交换**。先摘点会减小关键帧的有效观测数，反序则判定吃的是含待删点的乐观计数。`CullsPointsThenFrames` 用「点 0 只有第 0 帧观测」把这条钉住：先摘点，第 0 帧才够格被判冗余。
  9. **一轮剔除不保证收敛，只保证每一步判据成立**。摘掉独有点后，只剩该点观测者的帧也会变冗余并被摘掉，共享点的观测者数随之降到 1。`UnderConstrainedPointsReturnAfterFramePass` 显式钉住这个已知行为，并要求第二轮摘点后归零——把它写成「一轮就该收敛」会让人误以为是 bug 去修一个正确的实现。
  10. **点数太少时宁可不动地图**。默认 `minKeyFrameObservations = 20`，`SmallMapIsANoOp` 用 2 帧 × 4 点的场景验证：点少到没有统计意义时两条闸门都不放行，`revision()` 不变。
  11. **测试不能把 `CullingOutcome` 临时对象直接喂给 `cullingSummaryOf`**。本轮踩到过：`cullingSummaryOf(mapping::cullMapPoints(map))` 返回的指针指向临时 variant 内部，语句结束即析构，之后读到的是栈上垃圾（`.size()` 为 0、`describe()` 是乱码、`.front()` 触发 `vector` 断言）。所有用例改成先绑具名 `const mapping::CullingOutcome outcome = ...`。**这是 C++ 里 `variant` + 返回内部指针的通用陷阱，后续任何 `xxxOf(outcome)` 式夹具都按此写法。**
- **回退点**：`tag p7.3-culling`。

---

### P8 — 系统集成与端到端评测

#### 步骤 8.1：System 编排
- **目标**：`System` 类串起 FrameSource → Tracking → LocalMapping，管理状态与 Map 生命周期；提供 `TrackRgbd()` 主入口。
- **产出**：`src/system/system.h/.cpp`、`src/system/module_configs.h/.cpp`、`src/system/trajectory_sink.h/.cpp`、`src/mapping/local_fuse.h/.cpp` + 集成测试（计划原文只写了 `src/system/system.h/.cpp`，多出的三个文件见实施记录第 1、2 条）。
- **验收标准**：
  - 全链路跑通 TUM 短序列不崩溃，输出轨迹文件。
  - 模块之间只通过抽象接口交互（可替换性验证：换一个 FakeExtractor 能跑）。

- **实施记录**（完成于 2026-11-29）：

  - **`system.cpp` 拆成三个文件，而不是一个**：编排 + 配置投影 + 轨迹落盘的原始写法 568 行，直接撞 R-012。按职责切开后各有独立边界——`module_configs` 只回答「YAML 的哪个字段喂给哪个模块」，`trajectory_sink` 只回答「一行轨迹长什么样、写到哪里」，`system.cpp` 只回答「这些模块按什么顺序调用」。轨迹落盘单独成文件还有额外好处：P8.2 接入评测时改的是 `trajectory_sink`，不用碰编排逻辑。

  - **新增 `src/mapping/local_fuse.h/.cpp`（局部融合），这一步不在计划原文里**。三角化只给「从未建过点的特征」建点；而新关键帧刚插入时一个观测都没有，它看到的地图点全都已存在于旧关键帧上，三角化的伙伴帧占用掩码会把这些特征全部判为「已占用」而跳过。结果是新帧成为一张**空图**：它当参考帧的第一帧就找不到任何对应点。融合补的正是这个缺口——把已有的 3D 点投影到新帧、找半径内最近的空余特征、建立观测。**没有这一步，全链路走不通**，这不是可选的优化。

  - **融合必须能拿到「种子帧」，只靠共视邻居会恒为 0**。这是实现过程中踩到的真实 bug：首版 `fuseNewKeyFrame` 只从 `map.bestCovisibilityKeyFrames(&keyFrame, N)` 取候选，而刚插入的关键帧在共视图里是孤点（没有任何观测 → 没有任何边）→ 候选集恒空 → 融合恒 0。症状是「第 3 帧跟踪失败：可用 3D-2D 对应仅 0 个」，随后 3 帧连续失败转 LOST，且 `mapPointCount()` 归零（初始点只有一个观测者，被 `minObservationsPerPoint = 2` 判为欠约束后全部摘掉）。修法是给 `fuseNewKeyFrame` 加 `const map::KeyFrame* seedFrame` 参数，`System::Impl::insertKeyFrame` 在覆盖 `currentKeyFrame` **之前**先存下 `previousReference` 并传进去。种子帧观测的点正是新帧该继承的那批。

  - **`local_fuse` 与 `local_match` 的取舍**：融合只比像素距离、不比描述子。`MapPoint` 目前不存描述子（它被多帧观测过，本质上是一簇），所以融合只能靠几何。半径默认 4 像素是刻意的**宁可漏挂也不错挂**——漏挂只让这个点少一个观测，错挂会让点绑定到错误像素、后续 BA 把位置拉歪且再也纠不回来。

  - **局部建图四步顺序：融合 → 三角化 → 局部 BA → 剔除，四步都不能换**。融合排第一是因为它决定三角化看到的占用掩码是否完整；三角化必须在 BA 之前（BA 需要新点参与）；剔除放最后，否则会把刚建出来、还没被第二帧观测到的点立刻摘掉。

  - **`FrameStatus` 是七态枚举而不是 bool**。混成一个「成功/失败」分不清「跑完了」「还没初始化」「正在丢」「刚插了关键帧」——调用方和测试都需要区分这几种情况才能定位问题。`trackRgbd` 对空帧返回 `kIdle` 且**不计入 `framesProcessed`**（没处理任何东西），对提取为空返回 `kTrackFailed` 且计入失败（确实处理了，只是没提出来）。

  - **`System::Impl` 用 pimpl 而不是把成员写进头文件**。成员横跨十个模块，写进 `system.h` 会让每个包含它的翻译单元都拖进整条依赖链（尤其 g2o 与 OpenCV），编译时间会翻几倍。代价是 `System` 的拷贝被删除、析构必须在 `.cpp` 里定义。

  - **集成测试必须自己实现 `FrameSource` 与 `FeatureExtractor`，不能开 TUM 数据集**。验收标准之一就是「换 FakeExtractor 能跑」，直接读真实数据集验证的是「某一版数据能跑」，反而绕过了可替换性。`test/system_fixture.h` 用 `ReplayFrameSource` + `SequenceExtractor` + 合成序列（匀速直线平移、所有点在所有帧可见、只给首帧前 120 个点写深度）覆盖全链路；`EmptyFrameSource`/`EmptyExtractor` 覆盖空分支。

  - **合成序列的深度只写在首帧的前 N 个点上是刻意的**。要让「三角化确实建出了初始地图之外的点」这条可断言，必须让一部分点在建图初期没有 3D 位置（首次初始化只建能看到深度的那些），留给后续关键帧去三角化。若所有点首帧就有深度，`TriangulationAddsPointsBeyondTheInitialMap` 就永远测不出东西。

  - **集成测试里 `redundantKeyFrameRatio = 1.0`**。剔除判据是「冗余比例严格大于阈值」，取 1.0 即永不摘帧，这样流水线测试才能断言「插入几帧地图里就有几帧」。剔除规则本身由 `test_local_culling*` 两条文件逐条覆盖，不需要在集成测试里重复。

  - **踩过的坑：`spdlog` 必须在每个 include 了它的目标里显式链接**。`sfc_tracking`/`sfc_mapping` 的翻译单元 include 了 `<spdlog/spdlog.h>` 但 CMake 里没链 `spdlog::spdlog`，那些 TU 会退回 **header-only 模式**并把函数编译成非内联强符号；一旦同一可执行文件里既有 header-only 又有编译版库，链接期必然 `LNK2005: default_logger_raw 已经在 ... 中定义`（一次报 6 个符号）。修法是给 `sfc_tracking` 补 `spdlog::spdlog`。

  - **回退点**：`tag p8.1-system`。

#### 步骤 8.2：轨迹输出 + TUM 评测
- **目标**：写 `trajectory.txt`（时间戳 + SE3），用官方 TUM 评测工具 / `evo` 算 ATE 与 RPE，写进结果文件。
- **产出**：`src/io/trajectory_writer.h/.cpp`、`tools/evaluate.py`（封装 evo 或 tum 工具）+ 结果样例。
  - **实际产出**（按 P8.2 实施记录第 1、2、5 条改写）：`src/io/trajectory_writer.h/.cpp`（读写同一份格式）、`src/io/trajectory_evaluation.h/.cpp`（关联 + 对齐 + ATE/RPE）、`tools/evaluate_trajectory.cpp`（→ `sfc_evaluate.exe`，不依赖 Python）、`tools/evaluate.py`（走 evo 的可选路径）、`config/tum_freiburg1_desk2.yaml`（本机唯一可用序列的专用配置）+ 结果样例。
  - 计划原文写的 `src/system/trajectory_sink.h/.cpp` 被收缩：`.cpp` 删除，`.h` 退化为纯类型别名（见第 6 条）。
- **验收标准**：
  - 在 `freiburg1_xyz` 跑出 ATE，数值合理（记录并对照 ORB-SLAM 报告）。
    - **实际执行**：本机不存在 `freiburg1_xyz` 序列（`data/` 目录也没有），改用本机唯一的 `freiburg1_desk2`，其自带内参 fx=fy=525.0、cx=319.5、cy=239.5、畸变全 0，与 `config/tum_rgbd.yaml` 的 xyz 那套不能混用，故新增 `config/tum_freiburg1_desk2.yaml`。
  - RPE 平移/旋转分量均能输出。

- **实施记录**（完成于 2026-11-29）：

  - **轨迹读写放进同一个模块同一个文件（`io/trajectory_writer`），不再让 system 自己实现一遍**。P8.1 时格式化与落盘在 `system/trajectory_sink.cpp` 里，而 P8.2 的评测必须把系统写出的东西读回来。写和读分处两个模块、各写一次，迟早会在四元数顺序或小数位数这种细节上分叉——而那种分叉在数字上完全看不出来（四元数模仍接近 1，位姿也「像那么回事」）。读写同源，`FormatMatchesTumConvention` 与 `RoundTripsThroughFile` 两条断言才真正有意义。

  - **评测另开 `io/trajectory_evaluation`，没塞进 writer**。两者关心的问题不同：writer 只回答「位姿 ↔ 文本」，evaluation 回答「两条轨迹怎么比」。塞在一起会让 writer 拖上 Umeyama 与统计量，也让「只想写一条轨迹」的调用方链上整套评测代码。分开后 `sfc_evaluate` 只需链 `sfc_io` 一个目标。

  - **ATE 用 SE(3) 对齐，不用 Sim(3)**。RGB-D 有度量深度，尺度本来就知道。放开尺度会把估计轨迹缩到真值大小、让 ATE 凭空变小，恰好掩盖真实存在的尺度漂移——而首版最该看见的就是这类问题。

  - **RPE 用相邻关联对的相对位姿差，不做全局对齐**。ATE 是「整条轨迹的一致性」，RPE 是「局部漂移」，后者必须不受对齐影响才有独立信息量；两者都对齐等于同一个指标算两遍。

  - **按时间戳关联，不能按序号配对**。真值 30 Hz、估计只在处理过的帧上有一条，两边长度几乎从不相等。同序号配对等于把第 100 条估计对到第 100 条真值，而它们可能差好几秒——算出来的误差与精度无关。实现用双指针 + `maxTimeDifference`（默认 0.02 s）上限，关联不上就丢弃。

  - **`tools/evaluate_trajectory.cpp` → `sfc_evaluate.exe` 的存在理由：本机没有 Python**。`python`/`python3` 只有 WindowsApps 占位符（执行返回 9009），`py` 不存在，所以 `tools/evaluate.py`（evo 封装）在本机跑不了。C++ 版与 Python 版读同一份 TUM 八列、用同一套指标定义（ATE 对齐后平移 RMSE、RPE 相邻对相对位姿的平移/旋转分量），数字可直接对照。Python 版保留给有 evo 的环境做交叉验证。

  - **`system/trajectory_sink.h` 退化为纯类型别名 `using TrajectoryEntry = io::TrajectorySample;`**，`.cpp` 删除。**为什么不能在 system 命名空间里转发同名函数**：试过 `using io::writeTrajectoryFile;` 与 inline 包装两种写法，`System::shutdown()` 那行调用都会报 C2668「对重载函数的调用不明确」——实参里的 `std::vector<io::TrajectorySample>` 把 `io` 拉进 ADL 候选集，「system 里的同名符号」与「io 的原函数」签名完全相同、无法择一。结论是调用点直接写 `io::writeTrajectoryFile` 前缀，不要再「优化」回去。保留该头而不是让调用方直接 include io，是为了不让 `system` 公开接口的类型名因为「格式定义搬了家」而改变。

  - **c2 方向修正 + c1b 补齐，是 P8.2 评测暴露的真实功能缺陷，不是测试问题**。原实现把 ORB-SLAM3 的 `thRefRatio = 0.9`（相对参考帧**丢了多少点**的变弱判据）读成「跟踪保持 90% 以上才配插帧」，方向反了：跟踪越顺利越不插帧 → 参考帧永远是首帧、视差恒为零 → 一滑出首帧视野就永久丢失。同时 c1b（`mMaxFrames` 兜底强制插帧）完全缺失，遇到一直健康的序列就永远不插。现行闸门顺序（`src/tracking/keyframe_decision.cpp:96` 起）：跟踪变弱或超间隔 → 帧数间隔 → 建图空闲 → 内点比例（**强制插帧也不例外**，位姿不可靠时插进去会把错位观测写进地图）→ 插入，reason 区分 `kForcedByMaxInterval` 与 `kAccepted`。修完 desk2 上关键帧 1 → 3，ATE 0.1055 → 0.0778 m。

  - **端到端实测（desk2，2026-11-29）**：620 帧数据源，首帧初始化 946 点，跟踪成功 40 帧后连续 3 帧失败转 LOST（时间戳 1305031528.208 起，PnP 内点 19 / 16，低于下限 20），轨迹写出 40 行，地图 3 关键帧 264 点；评测关联 33 对，ATE RMSE 0.077752 m、中位数 0.061086 m、最大 0.167756 m、离群 0；RPE 32 步，平移 RMSE 0.015623 m、旋转 RMSE 1.121388 deg。**验收 1 是「通过但受限」**：ATE/RPE 均能输出且数值量级合理（存活段内真值净位移约 0.65 m，即「走 0.65 m 偏 7.8 cm」），但跟踪只覆盖前 40 帧（约 1.4 s），远未覆盖 24.86 s 全序列。失败点明确是内点数差一点，不是匹配崩掉，故不改阈值来「通过」，留给 v0.1.0 之后处理。

  - **刻意保留的一条 debug 日志**：`src/system/system_frame.cpp:179` 的 `spdlog::debug("System: 时间戳 {:.3f} 关键帧判定 {}（帧数 {}，跟踪 {}/{}，内点 {}/{}）", ...)` 把帧数、跟踪比例、内点比例一次打全（P8.2 收尾拆分前它在 `src/system/system.cpp:201`，随 `afterTracking` 一起搬到了 `system_frame.cpp`）。只看到「一直不插」时无法反推是被哪条闸门拦下的，而这三者的修法完全不同——本轮 c2 方向缺陷正是靠它定位的。debug 级别不影响默认 info 输出。

  - **收尾时按 R-012 又拆了一轮，五个文件全部降到 400 行以内（提交 `c080e9b`）**。之前一直以为合规，是因为用 `Get-Content` 数行——PS 5.1 下它按 ANSI 解码，会把中文行尾的换行吞掉，系统性少算（`system.cpp` 数出 389，实际 423）。改用 `[System.IO.File]::ReadAllLines($path).Count` 复核才发现 P8.1 基线时就已经超限。拆分方式：
    - `src/system/system.cpp` 423 → `system.cpp` 173（生命周期 / 配置加载 / 帧入口 / getter）+ `system_frame.cpp` 199（`ensureFrameSource`/`initializeFrame`/`trackFrame`/`afterTracking`，按**调用频率**分界）+ `system_mapping.cpp` 82（`insertKeyFrame`/`runLocalMapping`，按**时间尺度**分界）+ `system_impl.h` 90（`struct System::Impl` 完整定义）。`Impl` 单独放头文件是因为三份 .cpp 都要用它，放在任一 .cpp 里都会被其余两份复制一份，迟早分叉。
    - 测试按**子主题**拆，共用构造助手抽到 fixture 头（`namespace sfc_slam::test`，不产生目标文件）：`test_system` 426 → 128/106/117/82（pipeline/trajectory/wiring/config）+ `system_pipeline_fixture.h`；`test_feature_matcher` 423 → 255/136 + `feature_matcher_fixture.h`；`test_triangulation` 403 → 152/215 + `triangulation_fixture.h`；`test_local_mapper` 426 → 189/150/88 + `local_mapper_fixture.h`。**用例总数保持 444 不变**——拆分只搬代码，不增删断言。
    - 同步把 R-002（允许 `test_<module>_<subtopic>.cpp` 与 `<module>_fixture.h`）和 R-008（常量命名由「全大写加下划线」改为 `k` 前缀 PascalCase，因为 `src` 内项目自有常量与枚举值 290 处全是 `k` 前缀、47 处 UPPER_SNAKE 全是 OpenCV/Eigen 宏）写进 `CODE-RULES.md`。
    - 验证：clean 全量重建零 error 零 warning，`ctest` 9/9 passed，`src`/`test`/`tools` 下超 400 行文件数为 0。

- **回退点**：`tag p8.2-eval` = 首版里程碑 `v0.1.0`。

---

## 4. Git 版本与回退策略

### 4.1 分支模型
- 单人开发，`main` 线性推进；每步一个原子 commit。
- 里程碑结束打 `milestone-<name>` 标签；每步打 `p<phase>.<step>-<name>` 标签。

### 4.2 回退规则
- 任一步验收不通过 → 不提交该步，`git checkout` 回上一步 tag 修完重做。
- 已提交但后续发现缺陷 → 新开 `fix/...` 分支修复，回 `main` 合并，打补丁 tag。
- 关键里程碑（P0/P1/P5/P8）提交前跑完整 `ctest` + 关键序列评测作为「准入门槛」。

### 4.3 提交信息规范
- 格式：`<type>(<module>): <简述>`，type ∈ {feat, fix, test, refactor, docs, chore}。
- 首版每个 tag 都在 commit 信息里写清「本步验收标准 + 通过情况」。

---

## 5. 风险与缓解

| 风险 | 影响 | 缓解 |
| --- | --- | --- |
| Windows 上 g2o/vcpkg 编译兼容性 | 阻塞 P5 | 步骤 0.1 先验证 g2o 可装；必要时回退到 Ceres（备选，走 ADR-0004 的备选记录） |
| 首版精度达不到对标 | 里程碑不达标 | 分模块单测定位（P1 相机、P5 优化、P6 跟踪），用合成数据对拍隔离误差来源 |
| 抽象接口过度设计拖慢进度 | 周期变长 | 接口只覆盖「当前会用到的能力」，预留方法用注释标 `@reserved`，不提前实现 |
| TUM 序列下载/IO 异常 | 评测受阻 | 步骤 3.2 单测用合成小文件；真实序列作为评测资源不入库（已 gitignore） |

---

## 6. 待确认 / 后续决策（不阻塞开工）

- 评测工具最终选 `evo` 还是 TUM 官方脚本（默认 `evo` + 官方 `evaluate_ate.py` 二者都支持）。
- 首版 ATE 对标目标是否设硬阈值（默认先只记录观察趋势，不设硬门槛）。
- 关键帧判定里的 `N`（默认 20 帧）等阈值是否需要用配置暴露（默认全部进 YAML）。

> 以上三项不影响 P0–P5 的推进，可在到达对应步骤前再定。
