# SFC-SLAM_v2

一个从零实现、模块化可替换的视觉 SLAM（VSLAM）库。首个里程碑对标 ORB-SLAM3 的 RGB-D 单线程「前向跟踪 + 局部建图」能力，运行于 Windows/MSVC 工具链，后续阶段再补齐回环、多线程与自研算法。

## Language

### 地图与数据

**MapPoint**:
世界坐标系下的一个三维特征点，由多个关键帧三角化得到，记录三维坐标、法向量、描述子与观测关系。
_Avoid_: 3D 点、landmark、路标点

**KeyFrame**:
从连续帧流中按策略选出的代表性帧，携带相机位姿、特征与地图点观测，是地图构建与位姿优化的基本单元。
_Avoid_: 关键帧、KF

**Covisibility Graph**:
以关键帧为节点、以「两帧共享地图点数量」为边权的图，用于快速检索局部共视帧。
_Avoid_: 共视图

**Essential Graph**:
仅保留每个关键帧与其共视权重最高邻接边得到的稀疏图，是全局位姿优化（本质图优化）的骨架。
_Avoid_: 本质图

**Map**:
系统维护的全部关键帧、地图点及其拓扑关系的容器，是状态估计的后端载体。
_Avoid_: 地图、world map

**Observation**:
「某个关键帧的某个特征看到了某个地图点」这一条三元关系。它是共视权重的唯一来源，因此增删必须经 `Map` 一个入口同步两侧，不能各自维护。
_Avoid_: 观测记录、匹配、match

**Covisibility Weight**:
两个关键帧共同观测到的地图点数量，是共视图的边权，由观测关系派生而非独立存储。权重降到 0 时边与空节点一并消失。
_Avoid_: 共视数、共享点数、shared count

**Map Revision**:
地图结构版本号，任何关键帧/地图点/观测/共视图变化都自增。用途仅是「地图变了没」的廉价判断，不是时间戳，也不能用于持久化。
_Avoid_: 版本、version、dirty flag

### 跟踪与建图

**Tracking**:
逐帧估计当前相机位姿并决定是否插入关键帧的前端过程。
_Avoid_: 前端跟踪、tracker

**Local Mapping**:
新关键帧插入后维护局部地图：三角化新地图点、局部束调整、剔除冗余关键帧与地图点。
_Avoid_: 局部建图、局部地图构建

**Motion Model**:
由历史若干帧位姿（恒速假设）外推当前帧位姿初值的模型。
_Avoid_: 运动模型、恒速模型

**PnP**:
由一组 3D 地图点到 2D 像素的对应关系解算相机位姿的方法。
_Avoid_: Perspective-n-Point

**Relocalization**:
跟踪丢失后，用当前帧特征在已有地图中重新估计位姿、恢复跟踪。
_Avoid_: 重定位、reloc

**Relocalization Ambiguity**:
重定位在多个关键帧上都解得通、且内点数接近（次优不优于最优的固定倍数）时的判定：此时不认回。认错一次会把地图污染成两条互相矛盾的位置，比继续丢失更贵。
_Avoid_: 相似度不足、多解

**Visible Reference Points**:
当前帧里，参考关键帧自己贡献的地图点中投影落在图像内、且描述子行号合法的数量。它是「跟踪比例」的分母：分母只能用本帧真的看得见的东西，用关键帧的观测总数会让比值恒定偏低。
_Avoid_: 参考点数、reference count

**Parallax Gate**:
关键帧插入判定中的一道闸门：当前帧与参考关键帧的中位视差低于阈值时不插帧——纯旋转插进来的关键帧三角化不出新点，只会让地图膨胀。强制间隔与紧急补帧不受它约束。
_Avoid_: 视差校验、baseline gate

**Median Parallax**:
本帧每条对应点在「参考相机中心」与「当前相机中心」两条视线间的夹角，取中位数。用中位数是为了让远处点和错配点都不把整体拉偏。
_Avoid_: 基线角、parallax angle

**Relaxed FAST Threshold**:
正常提取的特征数塌到一半以下时，下一帧改用更低的 FAST 阈值再提一次。只降主阈值（OpenCV ORB 没有 iniThFAST/minThFAST 的双阈值回溯），恢复后自动回到正常阈值。
_Avoid_: 降级提取、低阈值、adaptive ORB

**Pyramid Match**:
先用更大半径、只在高层的特征里找候选（粗匹配），细匹配为空时再回落到它。高层特征抗模糊但位置精度差，因此**细匹配优先**：按描述子距离择优会让位姿变糙（实测全量 ATE 0.0625 → 0.078）。
_Avoid_: 多尺度匹配、coarse-to-fine

### 优化

**Bundle Adjustment (BA)**:
联合优化相机位姿与三维点位置，使重投影误差平方和最小的非线性最小二乘问题。
_Avoid_: 束调整

**Local BA**:
只对当前关键帧及其共视邻域内的关键帧位姿与地图点做束调整。
_Avoid_: 局部束调整、local bundle adjustment

**Global BA**:
对地图中全部关键帧位姿与地图点做束调整，通常仅在后端空闲时触发。
_Avoid_: 全局束调整、GBA

**Pose Graph Optimization**:
仅优化关键帧位姿（地图点固定），以相邻位姿的相对约束为边的优化，用于回环后的全局一致性。
_Avoid_: 位姿图优化、PGO

**Reprojection Error**:
地图点按当前位姿投影到图像平面后，与观测像素坐标的欧氏距离。
_Avoid_: 重投影误差

**Levenberg-Marquardt (LM)**:
一种带阻尼的 Gauss-Newton 变体，在梯度下降与 Gauss-Newton 步长间自适应折中，是本项目优化后端的默认求解器。
_Avoid_: LM、列文伯格-马夸尔特

**Normalized Measurement**:
观测像素经去畸变后落在 z=1 归一化平面上的坐标。优化器的残差定义在这里而不是像素平面，因为归一化坐标与内参解耦，换相机不用改残差。
_Avoid_: 归一化坐标、bearing、单位平面坐标

**Pixel Information Matrix**:
重投影边信息矩阵取 `diag(fx², fy²)`，把归一化平面的残差换算成像素量纲，使 chi² 与鲁棒核阈值可以按像素理解。
_Avoid_: 权重矩阵、weight

**Robust Kernel Ownership**:
鲁棒核由「边自己」持有并释放（`Edge::~Edge()` 里 `release`）。因此每条边必须独立 `new`，不能放进外部智能指针再管一次，也不能多边共享同一实例（`setDelta` 是核的成员状态）。
_Avoid_: 鲁棒核、Huber 权重、loss function

**Pose Convention Boundary**:
项目内位姿统一为 `T_world_camera`，而 g2o 的 SE3 顶点/重投影约定是 `T_camera_world`。两者在「进出优化器」这一处边界上做一次显式取逆，其余代码不感知 g2o 的方向。
_Avoid_: 位姿方向、pose direction、坐标转换

**Anchor Frame**:
BA 中位姿固定的那一帧。它钉住整体平移/旋转的规范自由度，否则 Hessian 奇异、整张图会漂走。
_Avoid_: 固定帧、fixed frame、基准帧

### 跟踪

**Initialization**:
用首帧的深度图把特征反投影成一批世界坐标已知的地图点，同时把该帧定为世界原点。这是地图从无到有的唯一入口。
_Avoid_: 启动、bootstrap、首帧建图

**Depth Along Optical Axis**:
RGB-D 的深度值是沿光轴方向的 Z，不是到相机中心的欧氏距离。反投影时用它缩放那条 z=1 的归一化射线；按欧氏距离缩放会让越靠图像边缘的点偏得越多。
_Avoid_: 深度距离、depth distance、range

**Clean Failure**:
初始化失败时不向地图写入任何东西。地图一旦处于「有帧没点」的半成品状态，上层既不能重试也不能继续，只能整图丢弃重来，所以宁可先空跑统计再决定是否落笔。
_Avoid_: 部分成功、partial init、软失败

### 相机与输入

**RGB-D**:
彩色图与深度图已配准对齐的相机模型，深度提供每个像素的米制距离。
_Avoid_: 深度相机、RGBD

**Depth Scale**:
深度图原始整数值到米制距离的换算系数（TUM 数据集为 5000，即原始值 5000 对应 1 米）。
_Avoid_: 深度尺度、depthScale

**Distortion Valid Domain**:
使 Brown-Conrady 径向映射 r_d = r(1 + k1 r² + k2 r⁴ + k3 r⁶) 保持单调的归一化半径范围。k2 为较大负值时（TUM freiburg1 的 k2 = -0.9531）该映射在 r ≈ 0.740 处折返，r_d 上界约 0.635；超出上界的像素没有唯一的无畸变坐标，去畸变必须返回空值而不是近似解。
_Avoid_: 畸变范围、去畸变失败、迭代不收敛

**Frame**:
一帧已配对、已换算成米制的 RGB-D 输入；`depthMeters` 是 CV_32FC1、0 表示该像素无有效深度。下游只需区分「有效 / 无效」，不必再记一套哨兵值。
_Avoid_: 图像帧、image pair

**Frame Source**:
按时间顺序提供 `Frame` 的抽象输入；数据集播放与真实相机都是它的实现，因此替换输入不影响跟踪流程。
_Avoid_: 数据读取器、reader、dataset loader

**Timestamp Association**:
把 RGB 流与深度流按最近时间戳配成对的过程：枚举容差内全部候选、按时间差升序贪心取用、每侧条目最多用一次，结果按 RGB 时间戳升序输出。
_Avoid_: 时间戳对齐、帧同步、sync

**Valid Depth**:
落在 `[depthMin, depthMax]` 闭区间内的深度值；区间外（含 0 与超量程噪声）统一置 0，表示无效。
_Avoid_: 有效深度范围、depth mask

### 架构

**Module**:
一个职责单一、通过抽象接口对外暴露、可被独立替换的代码单元（如特征提取、相机模型、优化后端）。
_Avoid_: 模块、component

**Optimization Backend**:
负责状态估计的优化后端，接口固定、实现可替换（g2o 或后续自研 LM）。
_Avoid_: 优化器、optimizer
