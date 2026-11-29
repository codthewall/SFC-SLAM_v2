#pragma once

/**
 * @file local_culling.h
 * @brief 局部建图的剔除环节：摘掉观测不足的地图点与冗余关键帧。
 *
 * 剔除接在三角化与局部 BA 之后，做两件互相牵制的事：
 * 1. 摘掉观测次数不足的地图点——这类点的深度沿射线没有约束，留着只会把局部 BA 拖成病态方程；
 * 2. 摘掉冗余关键帧——某帧观测到的地图点若绝大多数已被足够多的其他帧观测到，这帧对地图
 *    不再贡献新约束，留着只增加计算量。
 *
 * 两步的顺序不能交换：先摘点会减小关键帧的有效观测数，后判冗余用的才是剔除后的真实统计。
 * 反过来做，判定吃的是包含待删点的乐观计数，会把本该保留的帧判成冗余。
 *
 * 本文件只做剔除，不做三角化（local_mapper）也不做优化（local_ba）。
 */

#include <cstddef>
#include <cstdint>
#include <string>
#include <variant>
#include <vector>

namespace sfc_slam {

namespace map {
class KeyFrame;
class Map;
}  // namespace map

namespace mapping {

/**
 * @brief 冗余判定的命中条件。
 *
 * 每个取值对应一个可以单独验证的闸门，便于失败时定位是哪一条判据把帧判掉（或保下来）的。
 */
enum class CullingReason {
  kRemoved,              ///< 冗余比例达到阈值，已剔除。
  kCurrentKeyFrame,      ///< 当前关键帧，恒不剔除。
  kAlreadyBad,           ///< 之前已被标记为坏帧。
  kTooFewObservations,   ///< 帧上有效地图点太少，比例没有统计意义。
  kRatioBelowThreshold,  ///< 冗余比例未达阈值。
};

/**
 * @brief 剔除段的配置。
 */
struct LocalCullingConfig {
  /// 地图点少于这个观测次数就被摘除。与 io::LocalMappingSettings::minObservations 同名同义。
  std::size_t minObservationsPerPoint = 2;
  /// 地图点被这么多帧观测时算「已充分约束」。必须大于 minObservationsPerPoint。
  std::size_t redundantObservationThreshold = 3;
  /// 冗余比例阈值：严格大于它才剔除。与 io::LocalMappingSettings::redundantKeyFrameRatio 同义。
  double redundantKeyFrameRatio = 0.9;
  /// 帧上有效地图点少于这个数时不做冗余判定。
  std::size_t minKeyFrameObservations = 20;
  /// 判定范围限定在当前关键帧的前这么多个共视邻居内。
  std::size_t maxCovisibleKeyFrames = 10;
};

/**
 * @brief 冗余判定所需的统计量（与地图解耦，便于逐条测试判据）。
 */
struct KeyFrameCullingInput {
  /// 该帧观测到的有效地图点数（已排除坏点）。
  std::size_t observedMapPoints = 0;
  /// 其中被 redundantObservationThreshold 个以上关键帧观测的点数。
  std::size_t redundantMapPoints = 0;
  /// 是否为当前关键帧。
  bool isCurrentKeyFrame = false;
  /// 是否已被标记为坏帧。
  bool isBad = false;
};

/**
 * @brief 冗余判定的结论。
 */
struct KeyFrameCullingDecision {
  /// 是否应当剔除。
  bool remove = false;
  /// 命中的条件。
  CullingReason reason = CullingReason::kRatioBelowThreshold;
  /// 冗余比例（redundantMapPoints / observedMapPoints，分母为 0 时取 0）。
  double redundantRatio = 0.0;
  /// @brief 生成中文说明，用于日志与测试断言。
  [[nodiscard]] std::string describe() const;
};

/**
 * @brief 剔除段的成果统计。
 *
 * 记录的是编号而不是指针：Map 是地图对象的唯一所有者，erase 之后对象立即析构，
 * 返回裸指针等于返回悬垂指针。
 */
struct CullingSummary {
  std::vector<std::uint64_t> removedMapPointIds;
  std::vector<std::uint64_t> removedKeyFrameIds;
  std::size_t examinedMapPoints = 0;
  std::size_t examinedKeyFrames = 0;
};

/**
 * @brief 剔除失败的原因码。
 */
enum class CullingErrorCode {
  kInvalidConfig,
  kInvalidInput,
};

/**
 * @brief 剔除失败的错误值。不抛异常：剔除失败是运行期正常分支。
 */
struct CullingError {
  CullingErrorCode code = CullingErrorCode::kInvalidInput;
  std::string message;
  /// @brief 生成中文说明。
  [[nodiscard]] std::string describe() const;
};

/// 剔除结果：成功给统计，失败给带原因的错误。
using CullingOutcome = std::variant<CullingSummary, CullingError>;

/**
 * @brief 校验剔除配置。
 * @param config 待校验的配置。
 * @return 合法时返回空串，否则返回第一条不满足的原因。
 */
[[nodiscard]] std::string validateLocalCullingConfig(const LocalCullingConfig& config);

/**
 * @brief 统计某关键帧的冗余相关计数。
 * @param keyFrame 待统计的关键帧。
 * @param config 提供 redundantObservationThreshold。
 * @return 填好 observedMapPoints / redundantMapPoints / isBad 的输入结构；
 *         isCurrentKeyFrame 由调用方决定（此函数不知道谁是当前帧）。
 *
 * 坏点不计入：它们正要被 cullMapPoints 摘掉，算进分母会让冗余比例虚低。
 */
[[nodiscard]] KeyFrameCullingInput inspectKeyFrame(const map::KeyFrame& keyFrame, const LocalCullingConfig& config);

/**
 * @brief 纯判定：给定的统计量是否构成冗余。
 * @param input 统计量。
 * @param config 提供阈值。
 * @return 判定结论。
 *
 * 闸门顺序：坏帧 → 当前帧 → 点数不足 → 比例未达阈值 → 剔除。顺序有意义：先排除根本不该判的帧，
 * 再谈统计，否则「2 个点里 2 个冗余」也会给出 100%。
 */
[[nodiscard]] KeyFrameCullingDecision decideKeyFrameRemoval(const KeyFrameCullingInput& input,
                                                           const LocalCullingConfig& config);

/**
 * @brief 摘掉观测次数不足的地图点。
 * @param map 目标地图。
 * @param config 提供 minObservationsPerPoint。
 * @return 统计或错误。
 */
[[nodiscard]] CullingOutcome cullMapPoints(map::Map& map, const LocalCullingConfig& config = {});

/**
 * @brief 摘掉当前关键帧共视邻域内的冗余关键帧。
 * @param map 目标地图。
 * @param current 当前关键帧，恒不剔除，同时决定判定范围。
 * @param config 提供阈值与邻居上限。
 * @return 统计或错误。
 *
 * 先快照全部判定结论再统一执行删除：边删边算会让后面的帧看到已被改小的观测数，
 * 结果依赖邻域遍历顺序，同一份地图两次跑出不同结果。
 */
[[nodiscard]] CullingOutcome cullKeyFrames(map::Map& map, const map::KeyFrame& current,
                                           const LocalCullingConfig& config = {});

/**
 * @brief 剔除主入口：先摘劣质地图点，再摘冗余关键帧。
 * @param map 目标地图。
 * @param current 当前关键帧，恒不剔除。
 * @param config 剔除配置。
 * @return 统计或错误。
 */
[[nodiscard]] CullingOutcome cullLocalMap(map::Map& map, map::KeyFrame& current,
                                          const LocalCullingConfig& config = {});

}  // namespace mapping
}  // namespace sfc_slam
