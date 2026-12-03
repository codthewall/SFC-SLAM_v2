/**
 * @file system_observation.cpp
 * @brief 观测层的装配实现。
 *
 * 这里只做「搬运 + 投影」两件事，不含任何判定逻辑：内点与否由跟踪器给出
 * （`TrackResult::inlierMask`），增量由编号水位线给出。装配层一旦开始自己做
 * 判断，屏幕上看到的和日志里记的就成了两套口径。
 */

#include "system/system_observation.h"

#include <algorithm>
#include <utility>

#include "camera/camera.h"
#include "features/feature_extractor.h"
#include "map/key_frame.h"
#include "map/map.h"
#include "map/map_point.h"
#include "tracking/tracker.h"

namespace sfc_slam::system {
namespace {

/// 把世界点投到参考关键帧图像上，取像素；无法投影时返回空。
[[nodiscard]] std::optional<camera::Pixel> projectIntoReference(const ObservationInput& input,
                                                                const Eigen::Vector3d& pointWorld) {
  if (input.referenceKeyFrame == nullptr || input.camera == nullptr) {
    return std::nullopt;
  }
  // T_world_camera 的逆是 camera_world：先换到参考帧的相机系，再用相机模型成像。
  const utils::Mat4 cameraWorld = input.referenceKeyFrame->pose().inverse();
  const Eigen::Vector3d pointCamera =
      cameraWorld.block<3, 3>(0, 0) * pointWorld + cameraWorld.block<3, 1>(0, 3);
  return input.camera->project(pointCamera);
}

/// 填逐特征状态：先按提取结果铺满，再按对应覆盖「配上了」的那部分。
void fillFeatures(const ObservationInput& input, FrameObservation& observation) {
  const std::size_t detected = input.features != nullptr ? input.features->size() : 0;
  observation.features.clear();
  observation.features.reserve(detected);
  for (std::size_t index = 0; index < detected; ++index) {
    const features::KeyPoint& keyPoint = input.features->keyPoints[index];
    FeatureObservation feature;
    feature.u = static_cast<float>(keyPoint.pixel.x());
    feature.v = static_cast<float>(keyPoint.pixel.y());
    observation.features.push_back(feature);
  }
  if (input.result == nullptr) {
    return;
  }

  const std::vector<tracking::TrackedCorrespondence>& correspondences =
      input.result->correspondences;
  const std::vector<std::uint8_t>& inlierMask = input.result->inlierMask;
  for (std::size_t index = 0; index < correspondences.size(); ++index) {
    const tracking::TrackedCorrespondence& correspondence = correspondences[index];
    // 防御：特征索引越界说明上游给出了不自洽的结果，跳过而不是写越界内存。
    if (correspondence.featureIndex >= observation.features.size()) {
      continue;
    }
    FeatureObservation& feature = observation.features[correspondence.featureIndex];
    feature.hasMatch = true;
    feature.mapPointId = correspondence.pointId;
    // mask 与 correspondences 同序同长；对不上时按「非内点」处理，绝不猜。
    feature.isInlier = index < inlierMask.size() && inlierMask[index] != 0;
    // 本帧像素以跟踪器实际使用的值为准（提取阶段的像素可能被匹配阶段微调过）。
    feature.u = static_cast<float>(correspondence.pixel.x());
    feature.v = static_cast<float>(correspondence.pixel.y());
    if (const std::optional<camera::Pixel> projected =
            projectIntoReference(input, correspondence.pointWorld)) {
      feature.referenceU = static_cast<float>(projected->x());
      feature.referenceV = static_cast<float>(projected->y());
    }
  }
}

/**
 * @brief 填本帧新增的关键帧与地图点，并同步规模与版本号。
 *
 * 代价说明：`Map::keyFrames()` / `mapPoints()` 每次都会把整张表的指针复制一份，
 * 三万点规模下约 1 ms/帧。这在 30 fps 的预算里可接受，但如果以后观测层要开在
 * 更高帧率的场景，就该换成 Map 侧的「增量游标」接口，而不是把这里改成缓存——
 * 缓存会掩盖地图被剔除后编号消失的事实。
 */
void fillMapDelta(const ObservationInput& input, FrameObservation& observation,
                  ObservationWatermark& watermark) {
  if (input.map == nullptr) {
    return;
  }
  observation.mapKeyFramesTotal = input.map->keyFrameCount();
  observation.mapPointsTotal = input.map->mapPointCount();
  observation.mapRevision = input.map->revision();

  const std::vector<const map::KeyFrame*> keyFrames = input.map->keyFrames();
  const std::size_t firstNewKeyFrame = firstNewIndex(keyFrames, watermark.keyFrameId);
  observation.newKeyFrames.reserve(keyFrames.size() - firstNewKeyFrame);
  for (std::size_t index = firstNewKeyFrame; index < keyFrames.size(); ++index) {
    const map::KeyFrame* keyFrame = keyFrames[index];
    if (keyFrame == nullptr) {
      continue;
    }
    KeyFrameObservation added;
    added.id = keyFrame->id();
    added.poseWorldToCamera = keyFrame->pose();
    observation.newKeyFrames.push_back(added);
  }

  const std::vector<const map::MapPoint*> mapPoints = input.map->mapPoints();
  const std::size_t firstNewMapPoint = firstNewIndex(mapPoints, watermark.mapPointId);
  observation.newMapPoints.reserve(mapPoints.size() - firstNewMapPoint);
  for (std::size_t index = firstNewMapPoint; index < mapPoints.size(); ++index) {
    const map::MapPoint* mapPoint = mapPoints[index];
    if (mapPoint == nullptr) {
      continue;
    }
    MapPointObservation added;
    added.id = mapPoint->id();
    added.positionWorld = mapPoint->position().cast<float>();
    observation.newMapPoints.push_back(added);
  }
}

}  // namespace

FrameObservation assembleObservation(const ObservationInput& input,
                                     ObservationWatermark& watermark) {
  FrameObservation observation;
  observation.frameIndex = input.frameIndex;
  observation.timestamp = input.timestamp;
  observation.status = input.status;
  observation.message = input.message != nullptr ? *input.message : std::string();
  observation.imageWidth = input.imageWidth;
  observation.imageHeight = input.imageHeight;
  observation.detectedFeatures = input.features != nullptr ? input.features->size() : 0;
  observation.inlierCount = input.result != nullptr ? input.result->inlierCount : 0;
  observation.frameMillis = input.frameMillis;
  observation.hasPose = input.pose.has_value();
  if (input.pose.has_value()) {
    observation.poseWorldToCamera = *input.pose;
  }
  observation.relocalizing = input.relocalizing;
  if (input.depthMeters != nullptr) {
    // cv::Mat 的拷贝只是引用计数加一，不搬 30 万像素的数据。
    observation.depthMeters = *input.depthMeters;
  }

  fillFeatures(input, observation);
  fillMapDelta(input, observation, watermark);
  return observation;
}

}  // namespace sfc_slam::system
