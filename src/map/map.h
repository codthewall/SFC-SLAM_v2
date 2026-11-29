#pragma once

/**
 * @file map.h
 * @brief 地图：关键帧与地图点的唯一所有者，也是观测关系与共视图的唯一写入口。
 *
 * 全模块的所有权模型（务必读完再调用）：
 *
 * - `Map` 用 `std::shared_ptr` 独占持有 `KeyFrame` 与 `MapPoint`。
 * - `KeyFrame` / `MapPoint` 互相之间只存**非拥有裸指针**，且这两个类的观测
 *   增删接口都是 private，`Map` 是唯一 friend。
 * - 于是「谁能改观测」只有一个答案：`Map`。它每次改动都会同步两侧 + 共视图，
 *   不存在「只改了一边」的中间态。
 *
 * 为什么把观测关系的写权限收得这么紧：观测关系是三元组
 * （KeyFrame, MapPoint, featureIndex）加一个派生的共视图权重。任何一处遗漏
 * 同步，症状都不是崩溃，而是「局部建图少优化了几帧」「地图点被误剔除」，
 * 表现为轨迹精度缓慢劣化——这种 bug 只能靠把不变量收进单一入口来预防。
 *
 * 线程安全性：不做内部加锁。首版单线程（ADR-0005），P2 引入三线程时按
 * R-021 的固定顺序 Map → KeyFrame → MapPoint 加锁，调用顺序不变。
 */

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include "features/feature_extractor.h"
#include "map/covisibility_graph.h"
#include "map/key_frame.h"
#include "map/map_point.h"
#include "utils/se3.h"

namespace sfc_slam::camera {
class Camera;
}

namespace sfc_slam::map {

/**
 * @brief 地图。
 *
 * 编号从 1 开始单调递增，永不复用——`0` 保留为「无效编号」的哨兵值，
 * 这样日志里出现 `keyFrame=0` 就能一眼看出是未初始化而不是某个真实帧。
 */
class Map {
 public:
  Map() = default;
  Map(const Map&) = delete;
  Map& operator=(const Map&) = delete;

  /**
   * @brief 新增一个关键帧。
   * @param timestamp 时间戳，单位秒。
   * @param pose T_world_camera 位姿。
   * @param features 该帧特征（会被移动进来）。
   * @param depthMeters 米制深度图，可为空矩阵。
   * @param camera 成像相机模型，可为空指针。
   * @return 新关键帧的非拥有指针；生命周期到 eraseKeyFrame 或 Map 析构为止。
   */
  KeyFrame* addKeyFrame(double timestamp, const utils::Mat4& pose,
                        features::Features features, cv::Mat depthMeters,
                        const camera::Camera* camera);

  /**
   * @brief 新增一个地图点。
   * @param position 世界坐标系位置，单位米。
   * @return 新地图点的非拥有指针；生命周期到 eraseMapPoint 或 Map 析构为止。
   */
  MapPoint* addMapPoint(const Eigen::Vector3d& position);

  /**
   * @brief 记录一条观测：某关键帧的某个特征看到了某地图点。
   *
   * 会同步更新两侧，并给该关键帧与该地图点其它观测者之间各加 1 的共视权重。
   * 若这条观测已存在，只更新特征索引，共视权重不变（避免重复计数）。
   *
   * @return 两个对象都不为空且都在本图中时返回 true。
   */
  bool addObservation(KeyFrame* keyFrame, MapPoint* mapPoint, std::size_t featureIndex);

  /**
   * @brief 删除一条观测，并把共视权重减回去。
   * @return 该观测原本存在时返回 true。
   */
  bool eraseObservation(KeyFrame* keyFrame, MapPoint* mapPoint);

  /**
   * @brief 从地图中摘除一个关键帧。
   *
   * 它会先清掉自己所有的观测（顺带把对应共视权重减回去），再摘除节点。
   * @return 该关键帧属于本图时返回 true。
   */
  bool eraseKeyFrame(KeyFrame* keyFrame);

  /**
   * @brief 从地图中摘除一个地图点。
   *
   * 它会先清掉所有对它自己的观测（并按差值的组合减去共视权重），再摘除。
   * @return 该地图点属于本图时返回 true。
   */
  bool eraseMapPoint(MapPoint* mapPoint);

  /// 关键帧数量。
  [[nodiscard]] std::size_t keyFrameCount() const { return mKeyFrames.size(); }

  /// 地图点数量。
  [[nodiscard]] std::size_t mapPointCount() const { return mMapPoints.size(); }

  /// 是否为空（既无关键帧也无地图点）。
  [[nodiscard]] bool empty() const { return mKeyFrames.empty() && mMapPoints.empty(); }

  /**
   * @brief 按编号取关键帧。
   * @return 不存在时返回空指针。
   */
  [[nodiscard]] KeyFrame* keyFrame(std::uint64_t id) const;

  /**
   * @brief 按编号取地图点。
   * @return 不存在时返回空指针。
   */
  [[nodiscard]] MapPoint* mapPoint(std::uint64_t id) const;

  /// 全部关键帧，按编号升序。
  [[nodiscard]] std::vector<const KeyFrame*> keyFrames() const;

  /// 全部地图点，按编号升序。
  [[nodiscard]] std::vector<const MapPoint*> mapPoints() const;

  /// 共视图（只读）。
  [[nodiscard]] const CovisibilityGraph& covisibility() const { return mCovisibility; }

  /**
   * @brief 共视最强的前若干关键帧（不含查询帧自身）。
   * @param keyFrame 查询的关键帧。
   * @param maxCount 最多返回多少个。
   */
  [[nodiscard]] std::vector<const KeyFrame*> bestCovisibilityKeyFrames(
      const KeyFrame* keyFrame, std::size_t maxCount) const;

  /**
   * @brief 结构版本号，每次关键帧/地图点/观测/共视图发生变化都自增。
   *
   * 给上层做「地图变了没」的廉价判断用（例如缓存共视邻居），
   * 不要拿它当时间戳或持久化依据。
   */
  [[nodiscard]] std::uint64_t revision() const { return mRevision; }

 private:
  /// 结构变化统一在这里打版本号，避免某条路径忘了加。
  void touch() { ++mRevision; }

  std::map<std::uint64_t, std::shared_ptr<KeyFrame>> mKeyFrames;
  std::map<std::uint64_t, std::shared_ptr<MapPoint>> mMapPoints;
  CovisibilityGraph mCovisibility;
  std::uint64_t mNextKeyFrameId = 1;
  std::uint64_t mNextMapPointId = 1;
  std::uint64_t mRevision = 0;
};

}  // namespace sfc_slam::map
