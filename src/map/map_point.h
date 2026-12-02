#pragma once

/**
 * @file map_point.h
 * @brief 地图点：世界坐标系下的一个 3D 路标，以及它在各关键帧中的观测。
 *
 * 所有权约定（全模块统一）：
 * - MapPoint 由 Map 通过 std::shared_ptr 独占持有，是唯一的所有者。
 * - MapPoint 内部保存的是**非拥有**的裸指针 `const KeyFrame*`，只在该
 *   KeyFrame 仍登记在 Map 中时有效。
 * - 因此观测关系的增删**只能通过 Map 的接口**进行：Map 在移除关键帧时会
 *   同步擦掉所有指向它的观测，裸指针不会悬空。
 */

#include <cstdint>
#include <map>
#include <optional>
#include <vector>

#include <Eigen/Core>

namespace sfc_slam::map {

class KeyFrame;

/**
 * @brief 地图点的建点来源。
 *
 * 记这个字段的唯一理由是事后归因：同样一条重投影残差，来自「实测深度反投影」
 * 与来自「两帧三角化」的成因完全不同——前者只受深度噪声与位姿影响，后者还叠着
 * 匹配误差与基线的几何稳定性。不记来源时两者在统计里混成一坨，改哪一端都只能
 * 靠猜（交接文档 T1 就是要回答这个问题）。
 *
 * `kUnknown` 是默认值，供不关心来源的调用方与旧测试沿用。
 */
enum class MapPointSource {
  /// 未标注（测试构造或第三方代码直接建点）。
  kUnknown,
  /// 首帧初始化时按实测深度反投影建的点。
  kInitialization,
  /// 局部建图按新关键帧的实测深度直接反投影建的点（只有一条观测）。
  kMeasuredDepth,
  /// 局部建图用两帧匹配三角化建的点（通常有两条观测）。
  kTriangulation,
};

/**
 * @brief 一个地图点在某个关键帧中的观测记录。
 *
 * 目前只承载「在那帧的哪个特征上被看到」。像素坐标与金字塔层不在此重复存
 * 一份——它们已经在该关键帧的 features 里，按 featureIndex 取即可，重复保存
 * 迟早出现两边不一致。
 */
struct Observation {
  /// 该地图点在该关键帧特征列表中的索引。
  std::size_t featureIndex = 0;
};

/**
 * @brief 地图点。
 *
 * 线程安全性：本类**不做内部加锁**。首版是单线程（ADR-0005），所有访问都在
 * Map 的锁内进行；P2 引入三线程后再按 R-021 的固定顺序 Map → KeyFrame →
 * MapPoint 逐层加锁，届时不需要调整调用顺序。
 */
class MapPoint {
 public:
  /**
   * @brief 构造一个地图点。
   * @param id 全局唯一编号，由 Map 分配。
   * @param position 世界坐标系下的 3D 位置，单位米。
   */
  MapPoint(std::uint64_t id, const Eigen::Vector3d& position);

  /// 全局唯一编号。
  [[nodiscard]] std::uint64_t id() const { return mId; }

  /// 世界坐标系下的位置，单位米。
  [[nodiscard]] Eigen::Vector3d position() const { return mPosition; }

  /// 更新位置（三角化或 BA 之后调用）。
  void setPosition(const Eigen::Vector3d& position) { mPosition = position; }

  /**
   * @brief 用一次「像素 + 实测深度」量到的世界点参与位置的多观测平均。
   *
   * 位置按 1/n 的运行平均更新（n 为含初始值在内的样本数），而不是直接覆盖：
   * 覆盖会让点位在相邻关键帧之间来回跳，BA 每次都要重新收敛；平均则单调收敛，
   * 且单帧位姿误差按 1/√n 被摊薄。
   *
   * @param positionFromDepth 由该关键帧位姿与深度反投影得到的世界坐标（米）。
   * @note 非有限值直接忽略，不污染已有点位。
   */
  void foldDepthObservation(const Eigen::Vector3d& positionFromDepth);

  /// 已参与位置平均的深度样本数（初始位置计为 1）。
  [[nodiscard]] std::uint32_t depthObservationCount() const { return mDepthObservationCount; }

  /// 观测到本点的关键帧数量。
  [[nodiscard]] std::size_t observationCount() const { return mObservations.size(); }

  /// 是否被指定关键帧观测到。
  [[nodiscard]] bool isObservedBy(const KeyFrame* keyFrame) const;

  /// 某关键帧对本点的观测记录；未被观测返回 std::nullopt。
  [[nodiscard]] std::optional<Observation> observationOf(const KeyFrame* keyFrame) const;

  /**
   * @brief 观测到本点的所有关键帧。
   * @return 按关键帧编号升序排列的快照，调用方持有指针期间需保证这些帧仍在 Map 中。
   */
  [[nodiscard]] std::vector<const KeyFrame*> observingKeyFrames() const;

  /// 是否已标记剔除。
  [[nodiscard]] bool isBad() const { return mBad; }

  /// 标记剔除。真正从 Map 中摘除由 Map::removeMapPoint 负责。
  void setBad() { mBad = true; }

  /// 建点来源（默认 `kUnknown`，由建点方在建点时标注）。
  [[nodiscard]] MapPointSource source() const { return mSource; }

  /// 标注建点来源。只应在建点后紧接着标一次，不用于后期改写。
  void setSource(MapPointSource source) { mSource = source; }

 private:
  // 观测关系的唯一修改入口是 Map，保证 Map 的版本号能覆盖所有结构变化。
  friend class Map;

  /// 新增一条观测；已存在时覆盖 featureIndex。
  void addObservation(const KeyFrame* keyFrame, const Observation& observation);

  /// 删除一条观测；不存在时无操作。
  void eraseObservation(const KeyFrame* keyFrame);

  std::uint64_t mId;
  Eigen::Vector3d mPosition;
  std::map<const KeyFrame*, Observation> mObservations;
  /// 参与位置平均的深度样本数；构造时置 1，把初始位置本身算作第一个样本。
  std::uint32_t mDepthObservationCount = 1;
  /// 建点来源；建点方标注，默认未知。
  MapPointSource mSource = MapPointSource::kUnknown;
  bool mBad = false;
};

}  // namespace sfc_slam::map
