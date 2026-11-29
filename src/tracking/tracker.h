#pragma once

/**
 * @file tracker.h
 * @brief 帧间跟踪：恒速模型给初值 → 投影匹配 → PnP RANSAC → motion-only BA。
 *
 * 本模块只做「给定参考关键帧与当前帧，求当前帧位姿」。关键帧插入判定（P6.3）
 * 与丢失状态机（P6.4）都在上层，所以这里不碰 Map 的结构，只在成功时把
 * 跟踪结果交回去。这么切的理由：跟踪失败是每帧都可能发生的正常分支，
 * 让它去改地图结构，一旦中途失败就会留下半成品（P6.1 的同一教训）。
 *
 * 两段式求解的理由（照 ORB-SLAM3）：
 * 1. `solvePnPRansac` 只用少量点就能出解，但对初值敏感、离群点只靠阈值挡；
 * 2. motion-only BA 用全部内点做一次最小二乘，把 PnP 的离散内点判定误差摊平。
 * 只做 PnP 会在角点稀疏区产生几像素的系统偏差；只做 BA 则无法从零点起步。
 *
 * 坐标系约定（全项目统一）：
 * - 位姿是 `T_world_camera`，米、弧度。
 * - 匹配用的像素是**原始图像坐标**（未去畸变），去畸变交给 Camera::unproject。
 * - 地图点位置是世界坐标。
 */

#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include <Eigen/Core>

#include "features/feature_extractor.h"
#include "map/key_frame.h"
#include "map/map_point.h"
#include "optimization/optimizer.h"
#include "utils/se3.h"

namespace sfc_slam::camera {
class Camera;
}

namespace sfc_slam::map {
class Map;
}

namespace sfc_slam::tracking {

/**
 * @brief 跟踪失败的原因分类。
 *
 * 刻意把「点不够」与「内点不够」分开：前者是地图/视野问题（该插关键帧或转场），
 * 后者是匹配质量问题（该调阈值或怀疑运动过快）。混成一个码，日志里就只剩
 * 「跟踪失败」四个字，排查时无法区分该改哪里。
 */
enum class TrackingErrorCode {
  kInvalidInput,        ///< 输入自相矛盾（位姿非刚体、特征与描述子不匹配）
  kNoReferenceFrame,    ///< 参考关键帧为空或没有任何可投影的地图点
  kTooFewProjected,     ///< 投影落在图内且匹配成功的对应太少
  kPnpFailure,          ///< PnP RANSAC 无法求出解
  kTooFewInliers,       ///< 内点数低于 minInliers
  kOptimizationFailure  ///< motion-only BA 失败（保留 PnP 解，仅记 refined=false）
};

/// 跟踪失败时返回的错误（带原因，不抛异常；R-020）。
struct TrackingError {
  TrackingErrorCode code = TrackingErrorCode::kInvalidInput;
  std::string message;

  /// 拼成一句可读的错误文本。
  [[nodiscard]] std::string describe() const;
};

/**
 * @brief 跟踪参数。
 *
 * 默认值与 config/tum_rgbd.yaml 的 Tracking 段一致，避免「代码默认值与
 * 配置默认值不同」这种只有跑真实数据才暴露的偏差。
 */
struct TrackerConfig {
  /// PnP RANSAC 重投影误差上限（像素）。
  double pnpReprojectionError = 4.0;
  /// PnP RANSAC 最大迭代次数。
  int pnpIterations = 200;
  /// PnP RANSAC 置信度。
  double pnpConfidence = 0.99;
  /// 判定跟踪成功所需的最少内点数。
  int minInliers = 30;
  /**
   * 投影匹配的搜索半径（像素）：以投影位置为中心，在该半径内找当前帧特征。
   *
   * 恒速模型预测准确时 20 像素足够；给太大则近邻搜索会跨过重复纹理，
   * 给太小则快速运动下直接匹配不到。
   */
  double searchRadiusPixels = 20.0;
  /// 投影匹配允许的最大描述子 Hamming 距离；0 表示不设上限。
  int maxHammingDistance = 64;
  /// 是否用 motion-only BA 精化 PnP 结果（关掉只剩 PnP，用于对拍）。
  bool refineWithBa = true;
};

/// 一条被投影匹配上的对应：世界点 + 当前帧特征索引 + 当前帧像素。
struct TrackedCorrespondence {
  Eigen::Vector3d pointWorld = Eigen::Vector3d::Zero();
  std::size_t featureIndex = 0;
  Eigen::Vector2d pixel = Eigen::Vector2d::Zero();
};

/**
 * @brief 跟踪的一次输入。
 *
 * 打包成结构体以满足 R-014（单函数参数不超过 5 个）。
 */
struct TrackInput {
  /// 当前帧时间戳，单位秒。
  double timestamp = 0.0;
  /// 当前帧特征（像素已填，bearing 不参与本步）。
  features::Features features;
  /// 位姿初值，通常来自 MotionModel::predict 或参考帧位姿。
  utils::Mat4 initialPose = utils::identityTransform();
  /// 参考关键帧：它有位姿、特征与它观测到的地图点。
  const map::KeyFrame* reference = nullptr;
  /// 成像相机模型。
  const camera::Camera* camera = nullptr;
  /**
   * 局部地图来源。为空时只投影参考关键帧自己观测的点（单帧参考跟踪）。
   *
   * 必须给：单帧参考跟踪会让可用地图点随关键帧切换断崖式缩水——参考帧换成新
   * 关键帧后，只有它自己匹配成功的点还能用（实测 946 → 253 → 174 → 73），
   * 内点数随之单调下跌直到 LOST。接上局部地图后，参考帧的共视邻居仍在投影。
   */
  const map::Map* map = nullptr;
  /// 局部地图最多纳入多少个共视关键帧（含参考帧）；0 表示不扩到邻居。
  std::size_t localMapKeyFrames = 10;
};

/// 跟踪成功后的产物。
struct TrackResult {
  /// 精化后的位姿，`T_world_camera`。
  utils::Mat4 pose = utils::identityTransform();
  /// 最终内点数（用最终位姿重算重投影，仍低于阈值的对应数）。
  std::size_t inlierCount = 0;
  /// 参与求解的对应总数（投影匹配之后的规模）。
  std::size_t correspondenceCount = 0;
  /// 投影阶段被跳过的地图点数（出图 / 在相机后方 / 参考帧无该特征）。
  std::size_t skippedProjection = 0;
  /// 匹配阶段被丢弃的地图点数（半径内无特征 / 距离超限 / 特征已被占用）。
  std::size_t skippedMatch = 0;
  /// 是否成功执行了 motion-only BA。false 表示关闭或 BA 失败后回退到 PnP。
  bool refined = false;
};

using TrackOutcome = std::variant<TrackResult, TrackingError>;

/**
 * @brief 单帧跟踪器。
 *
 * 无内部可变状态：同一实例可反复调用，也可被多线程并发调用（所有方法 const）。
 * 优化后端通过构造注入，因此换一个 LM 实现不需要改本模块（ADR-0004）。
 */
class Tracker {
 public:
  /// 用默认的 g2o 后端构造。
  /// @throws std::invalid_argument 参数越界（阈值为负、minInliers <= 0 等）。
  explicit Tracker(TrackerConfig config = {});

  /// 用指定的优化后端构造（传空等价于不带后端，此时不做位姿精化）。
  /// @throws std::invalid_argument 参数越界。
  Tracker(TrackerConfig config, std::shared_ptr<const optimization::Optimizer> optimizer);

  [[nodiscard]] const TrackerConfig& config() const { return mConfig; }

  /**
   * @brief 求当前帧位姿。
   *
   * 流程：参考帧地图点按位姿初值投影 → 在投影位置附近按描述子匹配当前帧
   * 特征 → `solvePnPRansac` →（可选）motion-only BA → 用最终位姿重算内点。
   *
   * @param input 帧数据、位姿初值与参考关键帧。
   * @return 成功返回位姿与内点统计；失败返回带原因的错误。
   */
  [[nodiscard]] TrackOutcome track(const TrackInput& input) const;

 private:
  /// 投影 + 匹配阶段的结果。
  struct MatchingResult {
    std::vector<TrackedCorrespondence> correspondences;
    std::size_t skippedProjection = 0;
    std::size_t skippedMatch = 0;
  };
  /**
   * @brief 把候选地图点投影到当前帧，并在投影邻域内做描述子匹配。
   *
   * 候选点由 `tracking/local_map.h` 给出（参考帧 + 共视邻居，去重）。
   * PnP 求解本身在 `tracking/pnp_solver.h` 里，与这里分开：一个是「谁和谁配对」，
   * 一个是「给定配对解位姿」，分开后两边的失败原因不会互相掩盖。
   *
   * @param input 当前帧输入。
   * @param reference 参考关键帧。
   * @param camera 相机模型。
   */
  [[nodiscard]] MatchingResult collectCorrespondences(const TrackInput& input,
                                                      const map::KeyFrame& reference,
                                                      const camera::Camera& camera) const;

  TrackerConfig mConfig;
  std::shared_ptr<const optimization::Optimizer> mOptimizer;
};

}  // namespace sfc_slam::tracking
