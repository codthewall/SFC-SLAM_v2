#pragma once

/**
 * @file key_frame.h
 * @brief 关键帧：一帧被选入地图的图像，携带位姿、特征与它观测到的地图点。
 *
 * 所有权约定与 map_point.h 相同：
 * - KeyFrame 由 Map 通过 std::shared_ptr 独占持有。
 * - 内部保存的地图点指针是**非拥有**的裸指针，观测关系的增删只能走 Map 的
 *   接口，Map 会保证被摘除的一方同步清理所有反向引用。
 */

#include <cstdint>
#include <map>
#include <optional>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include "features/feature_extractor.h"
#include "features/world_line.h"
#include "utils/se3.h"

namespace sfc_slam::camera {
class Camera;
}

namespace sfc_slam::map {

class MapPoint;

/**
 * @brief 关键帧。
 *
 * 位姿方向与全项目一致：`pose()` 是 T_world_camera（X_w = T * X_c）。
 *
 * 线程安全性：不做内部加锁，理由同 MapPoint。
 */
class KeyFrame {
 public:
  /**
   * @brief 构造关键帧。
   * @param id 全局唯一编号，由 Map 分配。
   * @param timestamp 该帧的时间戳，单位秒。
   * @param pose T_world_camera 位姿。
   * @param features 该帧的特征提取结果（会被移动进来）。
   * @param depthMeters 米制深度图，CV_32FC1，0 表示无有效深度；可为空矩阵。
   * @param camera 该帧成像所用的相机模型，非拥有指针；空表示不具备反投影能力。
   */
  KeyFrame(std::uint64_t id, double timestamp, const utils::Mat4& pose,
           features::Features features, cv::Mat depthMeters, const camera::Camera* camera);

  /// 全局唯一编号。
  [[nodiscard]] std::uint64_t id() const { return mId; }

  /// 时间戳，单位秒。
  [[nodiscard]] double timestamp() const { return mTimestamp; }

  /// T_world_camera 位姿。
  [[nodiscard]] const utils::Mat4& pose() const { return mPose; }

  /// 更新位姿（BA 之后调用）。
  void setPose(const utils::Mat4& pose) { mPose = pose; }

  /// 该帧的特征。
  [[nodiscard]] const features::Features& features() const { return mFeatures; }

  /// 米制深度图（CV_32FC1，0 表示无效）；未提供时为空矩阵。
  [[nodiscard]] const cv::Mat& depthMeters() const { return mDepthMeters; }

  /// 成像相机模型；可能为空。
  [[nodiscard]] const camera::Camera* camera() const { return mCamera; }

  /// 本帧观测到的地图点数量。
  [[nodiscard]] std::size_t observationCount() const { return mObservations.size(); }

  /// 本帧是否观测到该地图点。
  [[nodiscard]] bool observes(const MapPoint* mapPoint) const;

  /// 某地图点在本帧中的特征索引；未被观测返回 std::nullopt。
  [[nodiscard]] std::optional<std::size_t> featureIndexOf(const MapPoint* mapPoint) const;

  /// 本帧观测到的全部地图点，按地图点编号升序。
  [[nodiscard]] std::vector<const MapPoint*> observedMapPoints() const;

  /// 是否已标记剔除。
  [[nodiscard]] bool isBad() const { return mBad; }

  /// 标记剔除。真正从 Map 中摘除由 Map::eraseKeyFrame 负责。
  void setBad() { mBad = true; }

  /**
   * @brief 本帧的世界系线段（已按本帧位姿反投影到世界坐标）。
   *
   * 与地图点是两套独立结构：线段不参与共视图、不被 BA 直接优化，只在
   * `LINE-1` 的位姿精化里作为「形状约束」被使用。之所以允许由外部直接写入
   * （而不是像地图点那样必须走 Map），是因为它没有任何反向引用需要维护——
   * 写进去就是一份不可变的几何快照。
   *
   * 为空表示该帧没有线段通道输出（线段通道关闭、或该帧没有通过的线段）。
   */
  [[nodiscard]] const std::vector<features::WorldLine>& worldLines() const { return mWorldLines; }

  /// 设置本帧的世界系线段（覆盖）。
  void setWorldLines(std::vector<features::WorldLine> lines) { mWorldLines = std::move(lines); }

 private:
  // 观测关系的唯一修改入口是 Map，保证 Map 的版本号能覆盖所有结构变化。
  friend class Map;

  /// 记录一条对地图点的观测；已存在时覆盖特征索引。
  void addObservation(const MapPoint* mapPoint, std::size_t featureIndex);

  /// 删除对地图点的观测；不存在时无操作。
  void eraseObservation(const MapPoint* mapPoint);

  std::uint64_t mId;
  double mTimestamp;
  utils::Mat4 mPose;
  features::Features mFeatures;
  cv::Mat mDepthMeters;
  const camera::Camera* mCamera;
  std::map<const MapPoint*, std::size_t> mObservations;
  std::vector<features::WorldLine> mWorldLines;
  bool mBad = false;
};

}  // namespace sfc_slam::map
