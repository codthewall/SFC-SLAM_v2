#pragma once

/**
 * @file optimizer.h
 * @brief 优化后端的抽象接口：单帧位姿精化（motion-only BA）与局部 BA。
 *
 * 坐标与单位约定（全项目统一）：
 * - 位姿是 4x4 齐次矩阵，方向为 T_world_camera（X_w = T * X_c），右手系、米、弧度。
 * - 观测像素是**原始图像坐标**（未去畸变），左上角原点，x 向右、y 向下。
 *
 * 为什么接口吃像素、由优化器内部去畸变：
 * 去畸变规则属于相机模型（camera::Camera::unproject 已经把畸变、有效性判断、
 * 有效域外的空值都封装好了）。如果让每个调用方自己换算成归一化坐标，
 * 迟早出现「有的地方用去畸变坐标、有的地方用原始坐标」的混用，
 * 而这种错误在轨迹上只表现为精度缓慢劣化，很难回溯。
 *
 * 误差定义在归一化平面：
 *   e = (X/Z, Y/Z) - undistort(pixel)
 * 信息矩阵取 diag(fx^2, fy^2)，因此 chi2 的量纲回到像素平方，
 * 鲁棒核阈值也就能直接按「像素」理解。这样边里没有畸变项，
 * 雅可比是闭式的，也才能用数值差分对拍（R-026）。
 */

#include <cstddef>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include <Eigen/Core>

#include "camera/camera.h"
#include "utils/se3.h"

namespace sfc_slam::optimization {

/// 优化器失败原因分类，便于调用方按类别决定「丢帧 / 报警 / 修参数」。
enum class OptimizationErrorCode {
  kInvalidConfig,       ///< 配置非法（迭代次数、阈值等越界）
  kInvalidInput,        ///< 输入自相矛盾（索引越界、位姿非刚体）
  kTooFewObservations,  ///< 有效观测不足以约束位姿（少于 3 个）
  kTooFewPoints,        ///< BA 中没有可优化的地图点
  kSolverFailure,       ///< 求解器拒绝了初值（法方程无法分解）
};

/**
 * @brief 带原因的错误对象。
 *
 * 刻意不抛异常：优化失败是运行期的正常分支（跟踪丢失、观测不足都会走到），
 * 用返回值传递能强迫调用方处理；异常则容易被上层 `catch (...)` 吞掉（违反 R-019）。
 */
struct OptimizationError {
  OptimizationErrorCode code = OptimizationErrorCode::kInvalidInput;
  std::string message;

  /// 生成便于日志输出的单行文本。
  [[nodiscard]] std::string describe() const;
};

/// 优化器配置，默认值与 config/tum_rgbd.yaml 的 Optimization 段一致。
struct OptimizerConfig {
  int maxIterations = 20;              ///< 迭代次数上限
  double convergenceThreshold = 1e-3;  ///< chi2 相对下降低于此值即认为收敛
  double lambdaInitial = 1e-5;         ///< LM 阻尼初值
  double huberDelta = 1.0;             ///< Huber 核阈值，单位是归一化坐标下的残差范数
  /**
   * @brief 深度残差的标准差（米）；<= 0 表示不装配深度边。
   *
   * 取值 0.02 的依据：Kinect 在 1~3 m 的量级上深度噪声约 2~5 mm，
   * 但地图点的位置本身有 1~2 cm 误差，把 σ 压得更小会让位姿被点误差牵着走。
   */
  double depthSigmaMeters = 0.005;
  /**
   * @brief 深度残差标准差的**随距离增长项**（米/米）：`σ(z) = depthSigmaMeters + 本项·z`。
   * 0 表示与旧实现一致（所有观测共用常数 σ）。
   *
   * 为什么要有这一项：RGB-D 的量测误差近似 `σ ≈ a + b·z²`（结构光/ToF 随距离平方增长），
   * 在 1~5 m 的工作范围里用单个常数 σ 等于「近处过松、远处过紧」。fr2_desk 全量实测
   * 深度残差 RMS 0.154 m，而 σ 取 0.005 m ⇒ 边被压得比残差紧 31 倍，LM 的正规方程
   * 会被"看起来全都离谱"的深度残差主导，位姿反而被噪声拽着走。
   *
   * 默认 0：改了它就会改变所有既有序列的轨迹，按 R-034 必须留在关闭侧，由 A/B 决定
   * 是否在具体序列的 YAML 里打开（`Optimization.depthSigmaRelativeMeters`）。
   *
   * 注意：`depthSigmaMeters == 0` 时深度边整条不装配，此时本项配成多少都不生效。
   */
  double depthSigmaRelativeMeters = 0.0;
  /**
   * @brief 深度残差标准差的**平方项**（米/米²）：`σ(z) = a + b·z + c·z²`。
   * 0 表示不加平方项。
   *
   * 为什么是平方项而不是继续加线性项：结构光/ToF 的深度误差来自视差量化，
   * `σ_z ≈ z²·σ_d/(f·b)` 本身就与 z² 成正比；线性项只是它在 1~5 m 里的一阶近似。
   * 只有一个线性项时，"近处"和"稍远处"被同一个斜率约束，拟合不了真实曲线。
   *
   * 与 `depthSigmaRelativeMeters` 的关系：两者同时生效，取和。物理上应该只留一样，
   * 但保留线性项才能让已有配置（fr2 的 0.02）继续有用，A/B 再决定谁该归零。
   */
  double depthSigmaQuadraticMeters = 0.0;
  /// 深度边的 Huber 阈值（米）；0 表示深度边不使用鲁棒核。
  double depthHuberDeltaMeters = 0.05;
  /**
   * @brief 深度残差硬门（米）：|残差| 超过它的深度边整条摘掉（误差与雅可比一起归零）；
   * `<= 0` 表示关闭硬门，所有深度边按原样进残差。
   *
   * 为什么需要它：RGB-D 在窗边、反光面、深度洞边缘会给出完全失效的读数，残差能到
   * 几米；Huber 只压权重不改方向，错方向的梯度照样进正规方程。fr2_desk 全量实测
   * 深度残差 RMS 0.154 m / 最大 6.4 m，加 0.3 m 硬门后 ATE 90.5 → 84.9 mm。
   *
   * 为什么必须是可配置项而不是常量：硬门的收益依赖「深度失效帧的占比」。fr1_desk2
   * 是近距离慢速桌面序列，失效读数少，摘掉 0.3 m 以外的边等于把本来有效的约束
   * （地图点位置偏差 + 相机沿视线漂移）一起丢掉，全局 BA 变弱、ATE 反而回退
   * （0.0617 → 0.0674）。两条序列的正确取值不同，只能落到 YAML 的
   * `Optimization.depthOutlierMeters`，代码默认取「关闭」，需要收益的序列显式打开。
   */
  double depthOutlierMeters = 0.0;
  /**
   * @brief 是否把深度形变场（6 项多项式，见 `optimization/depth_field.h`）作为额外未知量
   * 与位姿、地图点一起求解（P3' 阶段 1，默认关闭）。
   *
   * 为什么必须在优化器里而不是离线：P2 实测（2026-12-03）证明离线多视比方程对场零增益
   * ——把深度乘上已知场、甚至乘两遍，方程输出一位不动，因为场在方程两边精确抵消。
   * 优化器内不同：`z_pred(X, T) - s(u,v)·d_meas` 对 `s` 的导数不为零，且同一格被上千条
   * 观测共享。
   *
   * 关闭时装配路径与代码完全不变（走 `DepthXyzEdge`），既有序列轨迹逐位一致（R-034）。
   */
  bool depthFieldEnabled = false;
  /// 形变场归一化用的图像宽度（像素）；<= 0 时按 640 处理。
  double depthFieldImageWidth = 640.0;
  /// 形变场归一化用的图像高度（像素）；<= 0 时按 480 处理。
  double depthFieldImageHeight = 480.0;
  bool verbose = false;  ///< 是否让 g2o 打印每次迭代
};

/// 一条 3D-2D 观测：已知世界点与它在当前帧的原始像素坐标。
struct PoseObservation {
  Eigen::Vector3d pointWorld = Eigen::Vector3d::Zero();
  Eigen::Vector2d pixel = Eigen::Vector2d::Zero();
  /**
   * @brief 该点在当前帧的实测深度（米，相机系 z）。
   *
   * 0 或负值表示这一条没有深度：要么数据源没有深度图，要么该像素是深度洞。
   * 有值时除重投影边之外再补一条深度边，用来约束重投影管不到的那个自由度
   * （见 depth_edge.h 的退化说明）。
   */
  double measuredDepthMeters = 0.0;
};

/**
 * @brief 单帧位姿的软先验：把优化后的位姿拴在预测位姿附近。
 *
 * 存在的理由（实测）：没有先验时每帧位姿是独立估计的，白噪声直接进轨迹。
 * fr1_desk2 全量 633 帧上，真值步长 < 3 mm 的静止帧里系统仍报 12.2 mm 的位移
 * （6.2 倍），逐帧增量误差 RMS 12.8 mm，其中 58% 的能量落在 > 0.25 周期/帧的
 * 高频段。这类高频抖动靠先验压，靠调匹配阈值压不住（matchRatioTest 0.80、
 * pnpReprojectionError 3.0、depthSigma 0.01/0.02 实测都让 ATE 变差）。
 *
 * 先验强度按 1σ 给：σ 越大越不约束，σ→0 退化成「位姿就等于预测」。
 */
struct PosePrior {
  utils::Mat4 pose = utils::identityTransform();  ///< 预测位姿（常速模型的输出）
  double translationSigmaMeters = 0.03;           ///< 平移允许偏差（1σ，米，各向同性）
  double rotationSigmaDeg = 1.0;                  ///< 旋转允许偏差（1σ，度，各轴）
};

/// 一个关键帧的平面量测：相机系下指向相机的单位法向。
struct GravityPriorObservation {
  std::size_t frameIndex = 0;                       ///< 对应 frames 里的下标
  Eigen::Vector3d normalCamera = Eigen::Vector3d::UnitY();  ///< 相机系单位法向
};

/// 重力先验：世界系重力方向 + 每帧的平面量测。
struct GravityPrior {
  Eigen::Vector3d worldDirection = Eigen::Vector3d::UnitY();  ///< 世界系单位向量
  double sigmaDegrees = 2.0;  ///< 平面法向与重力方向允许的偏差（1σ，度）
  std::vector<GravityPriorObservation> observations;
};

/// BA 中的一帧：位姿初值 + 是否固定（固定帧只提供约束，不被更新）。
struct BaFrame {  utils::Mat4 pose = utils::identityTransform();
  bool fixed = false;
};

/// BA 中的一个地图点：位置初值 + 是否固定。
struct BaPoint {
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  bool fixed = false;
};

/// BA 中的一条观测，用下标而不是对象指针引用帧与点，避免优化器依赖 map 模块。
struct BaObservation {
  std::size_t frameIndex = 0;
  std::size_t pointIndex = 0;
  Eigen::Vector2d pixel = Eigen::Vector2d::Zero();
  /// 该点在观测帧里的实测深度（米）；<= 0 表示没有深度，不产生深度残差。
  double measuredDepthMeters = 0.0;
};

/// 局部 BA 的输出。
struct OptimizationResult {
  std::vector<utils::Mat4> poses;       ///< 与 frames 同序的优化后位姿
  std::vector<Eigen::Vector3d> points;  ///< 与 points 同序的优化后位置
  double initialChi2 = 0.0;             ///< 优化前的平方误差和（像素平方）
  double finalChi2 = 0.0;               ///< 优化后的平方误差和（像素平方）
  int iterations = 0;                   ///< 实际执行的迭代次数
  bool converged = false;               ///< 是否因 chi2 收敛而提前结束
  std::size_t skippedObservations = 0;  ///< 去畸变有效域外被跳过的观测数
};

/// 单帧位姿精化的结果类型。
using PoseOutcome = std::variant<utils::Mat4, OptimizationError>;

/// 局部 BA 的结果类型。
using BaOutcome = std::variant<OptimizationResult, OptimizationError>;

/**
 * @brief 优化后端抽象。
 *
 * 存在抽象层的意义写在 ADR-0004：先用 g2o 跑通系统，后续自研 LM 只需实现本接口，
 * 上层（跟踪、局部建图）完全不需要改动。
 */
class Optimizer {
 public:
  virtual ~Optimizer() = default;

  /// 读取当前配置，供上层记录日志或复用到子优化器。
  [[nodiscard]] virtual const OptimizerConfig& config() const = 0;

  /**
   * @brief 单帧位姿精化（motion-only BA）：地图点固定，只优化相机位姿。
   *
   * @param camera 相机模型，用来把像素去畸变成归一化坐标并取内参。
   * @param initialPose 位姿初值，通常来自恒速模型预测或 PnP。
   * @param observations 3D-2D 观测集合；落在畸变有效域外的会被跳过并计数。
   * @param prior 可选的软先验（见 PosePrior）；传空表示不约束，位姿完全由观测决定。
   * @return 精化后的位姿，或带原因的错误。
   */
  [[nodiscard]] virtual PoseOutcome refinePose(
      const camera::Camera& camera, const utils::Mat4& initialPose,
      const std::vector<PoseObservation>& observations,
      const std::optional<PosePrior>& prior = std::nullopt) const = 0;

  /**
   * @brief 局部 BA：同时优化一组关键帧位姿与它们观测到的地图点。
   *
   * @param camera 相机模型，同一批次内所有帧共用（单目系里就是同一台相机）。
   * @param frames 参与的帧，`fixed` 为真的帧位姿保持不变。
   * @param points 参与的地图点，`fixed` 为真的点位置保持不变。
   * @param observations 观测集合；索引越界视为输入错误。
   * @param gravity 重力先验；为空表示不加平面/重力约束（默认）。
   * @return 优化结果（含优化后的位姿与点位置），或带原因的错误。
   */
  [[nodiscard]] virtual BaOutcome localBundleAdjustment(
      const camera::Camera& camera, const std::vector<BaFrame>& frames,
      const std::vector<BaPoint>& points,
      const std::vector<BaObservation>& observations,
      const GravityPrior* gravity = nullptr) const = 0;
};

/// 校验配置是否合法，返回空字符串表示通过。
[[nodiscard]] std::string validateConfig(const OptimizerConfig& config);

}  // namespace sfc_slam::optimization
