#pragma once

/**
 * @file relocalizer.h
 * @brief 丢失恢复：不依赖位姿初值，直接在整张地图里认回当前帧。
 *
 * ## 与 Tracker 的分工
 * `Tracker::track` 是「有初值」的跟踪：先按初值把地图点投影到图上，再在投影像素
 * 的邻域里找特征。初值一旦跑到几十像素之外，候选整批落空——这正是 desk2 第 149
 * 帧之后特征塌方→单帧失败→连续 3 帧→LOST 的机制。
 *
 * 重定位反过来做：**不假设位姿**，把当前帧的每个描述子在全部关键帧观测到的
 * 地图点里做全局最近邻，拿描述子本身的判别力换来一组 3D-2D 对应，再交给 PnP
 * RANSAC 自己解位姿。代价是慢（每次要把全图描述子过一遍），收益是丢失之后还能
 * 自己站起来，不必上层重建整段地图。
 *
 * ## 为什么必须做「歧义否决」
 * 桌面上有成排的键盘按键、纸面文字、显示器边框，这些纹理互相之间 Hamming 距离
 * 只有几十位。全局匹配在这种场景下很容易让两三个关键帧都解出「内点 40+、位姿
 * 自洽但互相矛盾」的结果。挑内点最多的那个，有一半概率挑错，而错位姿一旦被当成
 * 恢复成功写进轨迹，后面的跟踪会沿着错误的世界位置继续跑。因此：最优关键帧的
 * 内点数必须显著高于次优（≥ ambiguityMargin 倍），否则宁可继续丢，等下一帧再试。
 */

#include <cstddef>
#include <cstdint>
#include <string>
#include <variant>
#include <vector>

#include "features/feature_extractor.h"
#include "utils/se3.h"

namespace sfc_slam::camera {
class Camera;
}

namespace sfc_slam::map {
class Map;
class KeyFrame;
class MapPoint;
}  // namespace sfc_slam::map

namespace sfc_slam::tracking {

/**
 * @brief 重定位参数。
 *
 * 默认值对应 desk2 的实测：Lowe 比值 0.80 比跟踪时的 0.90 更严（全局匹配没有
 * 几何先验兜底，错配的代价高得多）；内点下限 30 与 Tracker 默认一致，内点比例
 * 0.5 用来排除「对应很多但一半是同一块纹理」的情形。
 */
struct RelocalizerConfig {
  /// Lowe 比值检验阈值：最近邻距离须优于次近邻的该比例。落在 [0, 1]，0 关闭。
  double matchRatioTest = 0.80;
  /// 描述子 Hamming 距离上限，超过即视为不可能同名。
  int maxHammingDistance = 64;
  /// PnP 的 RANSAC 重投影误差上限（像素）。
  double pnpReprojectionError = 4.0;
  /// RANSAC 最大迭代次数。
  int pnpIterations = 200;
  /// RANSAC 置信度，落在 (0, 1)。
  double pnpConfidence = 0.99;
  /// 进入 PnP 之前的最低匹配数：低于它连解都不值得解。
  std::size_t minCorrespondences = 12;
  /// 接受重定位所需的最少内点数。
  std::size_t minInliers = 30;
  /// 接受重定位所需的最少内点比例（内点 / 对应）。
  double minInlierRatio = 0.5;
  /// 最优关键帧内点数相对次优的倍数下限；低于它判为歧义并拒绝。
  double ambiguityMargin = 1.3;
  /// 最多对多少个「匹配数最多」的关键帧真跑 PnP。全局匹配后通常只有几个候选
  /// 值得求解，逐个求解会把一次恢复拖到几百毫秒。
  std::size_t maxCandidateKeyFrames = 8;
};

/// 重定位失败原因。
enum class RelocalizeErrorCode {
  kInvalidInput,      ///< 特征/相机为空，或描述子行数与关键点数不符
  kEmptyMap,          ///< 地图里没有可用的关键帧
  kNoCandidate,       ///< 没有任何关键帧拿到足够匹配
  kRejected,          ///< 有匹配但内点数/内点比例不达标
  kAmbiguous,         ///< 最优与次优关键帧难分伯仲，宁可继续丢
};

/// 重定位失败。
struct RelocalizeError {
  RelocalizeErrorCode code = RelocalizeErrorCode::kNoCandidate;
  std::string message;

  /// 拼成一句可读的错误文本。
  [[nodiscard]] std::string describe() const;
};

/// 重定位成功的结果。
struct RelocalizeResult {
  /// 解出的 T_world_camera 位姿。
  utils::Mat4 pose = utils::identityTransform();
  /// 认回的关键帧编号（上层据此把参考帧切过去）。
  std::uint64_t keyFrameId = 0;
  /// 参与 PnP 的 3D-2D 对应数。
  std::size_t correspondenceCount = 0;
  /// 重投影内点数。
  std::size_t inlierCount = 0;
  /// 内点比例（内点 / 对应）。
  double inlierRatio = 0.0;
  /// 次优关键帧的内点数，用于日志与阈值回溯。
  std::size_t runnerUpInliers = 0;
};

/// 重定位结果：成功或带原因失败。
using RelocalizeOutcome = std::variant<RelocalizeResult, RelocalizeError>;

/**
 * @brief 无初值的全局重定位器。
 *
 * 线程安全性：`relocalize` 是 const 且不持有可变状态，同一实例可被并发调用
 * （每次调用各自建局部缓冲）。构造后参数不可变。
 */
class Relocalizer {
 public:
  /**
   * @param config 参数。
   * @throw std::invalid_argument 参数越界（比例不在 [0, 1]、内点下限为 0 等）。
   */
  explicit Relocalizer(RelocalizerConfig config = {});

  /// 当前参数。
  [[nodiscard]] RelocalizerConfig config() const { return mConfig; }

  /**
   * @brief 在整张地图里认回一帧。
   *
   * 流程：遍历全部关键帧 → 该帧观测到的地图点描述子与当前帧做双向最近邻
   * （Lowe 0.80 + 互唯一）→ 按匹配数取前若干关键帧 → PnP RANSAC → 内点数与
   * 内点比例闸门 → 与次优比较歧义倍数。
   *
   * @param features 当前帧特征（描述子行数必须等于关键点数）。
   * @param map 地图，提供全部关键帧与地图点。
   * @param camera 当前帧的成像模型（内参与畸变）。
   * @return 成功给出位姿与认回的关键帧；失败给出具体原因。
   */
  [[nodiscard]] RelocalizeOutcome relocalize(const features::Features& features,
                                             const map::Map& map,
                                             const camera::Camera& camera) const;

 private:
  RelocalizerConfig mConfig;
};

/**
 * @brief 一次性重定位（内部构造一个 `Relocalizer`）。
 *
 * 便于调用方与测试直接按参数调用，不必先持有对象。
 *
 * @param features 当前帧特征。
 * @param map 地图。
 * @param camera 相机模型。
 * @param config 参数。
 * @return 同 `Relocalizer::relocalize`。
 */
[[nodiscard]] RelocalizeOutcome relocalize(const features::Features& features, const map::Map& map,
                                           const camera::Camera& camera,
                                           const RelocalizerConfig& config = {});

}  // namespace sfc_slam::tracking
