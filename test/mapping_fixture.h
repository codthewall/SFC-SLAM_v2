#pragma once

/**
 * @file mapping_fixture.h
 * @brief 局部建图测试用的合成场景：带深度的两帧、共视关系与「已建点/待建点」的划分。
 *
 * ## 为什么两帧要一起造，而不是各造各的
 * 三角化靠的正是「同一个 3D 点在第 i 个特征上」这个对应关系。如果两帧分开
 * 投影、各自按「像素没被占用」的规则丢弃，丢的个数和位置都不一样，
 * 第 i 个特征在两帧里就指向不同的 3D 点——测试测的就不再是三角化，而是
 * 图层错位。所以这里逐点同时投到两帧，只有两帧都收下才把这个点留下，
 * 从而保证 **两帧的特征索引 i 永远对应 `points[i]`**。
 *
 * ## 为什么深度图按特征像素逐个写
 * 合成场景只需要「候选像素上有正确深度」，其余像素留 0（即深度洞，与真实
 * RGB-D 的洞同义）。这样「有深度 / 无深度」两条路径都能用同一套场景覆盖。
 *
 * ## 描述子
 * 第 i 个点在两帧里的描述子都是 `descriptorRow(i)`（同一份确定性 LCG），
 * 正确的匹配在 Hamming 空间距离为 0，而任意两个不同点相距约 128 位。
 * 这让「匹配到错的特征」不可能发生，断言就只针对三角化本身。
 */

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <set>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include "camera/camera.h"
#include "features/feature_extractor.h"
#include "map/map.h"
#include "optimizer_scene.h"
#include "synthetic_geometry.h"
#include "tracker_fixture.h"
#include "utils/se3.h"

namespace sfc_slam::test {

/// 一帧的合成观测。特征索引 i 与场景点云的下标 i 一一对应。
struct FrameObservation {
  features::Features features;
  /// CV_32FC1，米制；未写过的像素为 0（深度洞）。
  cv::Mat depthMeters;
};

/// 世界点在给定位姿下能否投到图内并留出 margin 像素余量。
inline bool projectsWithMargin(const camera::Camera& camera, const utils::Mat4& pose,
                               const Eigen::Vector3d& pointWorld, double margin) {
  const std::optional<Eigen::Vector2d> pixel = projectPixel(camera, pose, pointWorld);
  if (!pixel.has_value()) {
    return false;
  }
  const camera::CameraIntrinsics& intrinsics = camera.intrinsics();
  return pixel->x() >= margin && pixel->x() <= intrinsics.width - margin &&
         pixel->y() >= margin && pixel->y() <= intrinsics.height - margin;
}

/// 一套两帧场景：参考帧与当前帧、共用的世界点云。
struct MappingScene {
  utils::Mat4 referencePose = utils::identityTransform();
  utils::Mat4 currentPose = utils::identityTransform();
  std::vector<Eigen::Vector3d> points;
  FrameObservation reference;
  FrameObservation current;
};

/**
 * @brief 造一套两帧场景，保证两帧特征索引与 `points` 下标严格对齐。
 *
 * 点撒在参考帧前方 1.5~4.0 米、横向 ±1.1 米内，只保留两帧都看得到、且距边界
 * 20 像素以上的点——否则平移一点就出图，内点数随基线跳变，阈值无法稳定。
 *
 * @param currentDescriptorSalt 当前帧描述子的偏移；非 0 时整帧描述子与参考帧
 *        错开，用来构造「一个都匹配不上」。
 */
inline MappingScene makeMappingScene(const camera::Camera& camera,
                                     const utils::Mat4& referencePose,
                                     const utils::Mat4& currentPose, int pointCount,
                                     std::size_t currentDescriptorSalt = 0) {
  MappingScene scene;
  scene.referencePose = referencePose;
  scene.currentPose = currentPose;

  const camera::CameraIntrinsics& intrinsics = camera.intrinsics();
  scene.reference.depthMeters = cv::Mat::zeros(intrinsics.height, intrinsics.width, CV_32FC1);
  scene.current.depthMeters = cv::Mat::zeros(intrinsics.height, intrinsics.width, CV_32FC1);

  std::set<std::pair<int, int>> usedPixels;
  std::vector<cv::Mat> referenceRows;
  std::vector<cv::Mat> currentRows;
  DeterministicRandom random(20261129u);

  for (int attempt = 0; attempt < pointCount * 4 && static_cast<int>(scene.points.size()) < pointCount;
       ++attempt) {
    const Eigen::Vector3d pointCamera(1.1 * random.symmetric(), 0.9 * random.symmetric(),
                                      2.75 + 1.25 * random.symmetric());
    const Eigen::Vector3d pointWorld = toWorld(referencePose, pointCamera);
    if (!projectsWithMargin(camera, referencePose, pointWorld, 20.0) ||
        !projectsWithMargin(camera, currentPose, pointWorld, 20.0)) {
      continue;
    }

    const std::optional<Eigen::Vector2d> referencePixel =
        projectPixel(camera, referencePose, pointWorld);
    const std::optional<Eigen::Vector2d> currentPixel = projectPixel(camera, currentPose, pointWorld);
    if (!referencePixel.has_value() || !currentPixel.has_value()) {
      continue;
    }

    // 两帧共用一张占用表：真实深度图一个像素只有一个深度，两帧都要写就都别撞。
    const auto referenceCell = std::make_pair(static_cast<int>(std::lround(referencePixel->y())),
                                              static_cast<int>(std::lround(referencePixel->x())));
    const auto currentCell = std::make_pair(static_cast<int>(std::lround(currentPixel->y())),
                                            static_cast<int>(std::lround(currentPixel->x())));
    if (usedPixels.count(referenceCell) != 0 || usedPixels.count(currentCell) != 0) {
      continue;
    }

    const std::optional<camera::Point3> referenceRay = camera.unproject(*referencePixel);
    const std::optional<camera::Point3> currentRay = camera.unproject(*currentPixel);
    if (!referenceRay.has_value() || !currentRay.has_value()) {
      continue;
    }

    const double referenceDepth = toCamera(referencePose, pointWorld).z();
    const double currentDepth = toCamera(currentPose, pointWorld).z();
    if (!(referenceDepth > 0.0) || !(currentDepth > 0.0)) {
      continue;
    }

    usedPixels.insert(referenceCell);
    usedPixels.insert(currentCell);

    features::KeyPoint referenceKeyPoint;
    referenceKeyPoint.pixel = *referencePixel;
    referenceKeyPoint.bearing = *referenceRay;
    scene.reference.features.keyPoints.push_back(referenceKeyPoint);
    scene.reference.depthMeters.at<float>(referenceCell.first, referenceCell.second) =
        static_cast<float>(referenceDepth);

    features::KeyPoint currentKeyPoint;
    currentKeyPoint.pixel = *currentPixel;
    currentKeyPoint.bearing = *currentRay;
    scene.current.features.keyPoints.push_back(currentKeyPoint);
    scene.current.depthMeters.at<float>(currentCell.first, currentCell.second) =
        static_cast<float>(currentDepth);

    const std::size_t index = scene.points.size();
    referenceRows.push_back(descriptorRow(index));
    currentRows.push_back(descriptorRow(index + currentDescriptorSalt));
    scene.points.push_back(pointWorld);
  }

  const auto buildDescriptors = [](const std::vector<cv::Mat>& rows) {
    cv::Mat descriptors(static_cast<int>(rows.size()), kDescriptorBytes, CV_8U);
    for (std::size_t index = 0; index < rows.size(); ++index) {
      rows[index].copyTo(descriptors.row(static_cast<int>(index)));
    }
    return descriptors;
  };
  scene.reference.features.descriptors = buildDescriptors(referenceRows);
  scene.current.features.descriptors = buildDescriptors(currentRows);
  return scene;
}

/// 该特征对应深度像素的行列；越界返回空。
inline std::optional<std::pair<int, int>> depthCellOf(const FrameObservation& frame,
                                                      std::size_t featureIndex) {
  if (featureIndex >= frame.features.keyPoints.size() || frame.depthMeters.empty()) {
    return std::nullopt;
  }
  const Eigen::Vector2d pixel = frame.features.keyPoints[featureIndex].pixel;
  const int column = static_cast<int>(std::lround(pixel.x()));
  const int row = static_cast<int>(std::lround(pixel.y()));
  if (row < 0 || column < 0 || row >= frame.depthMeters.rows || column >= frame.depthMeters.cols) {
    return std::nullopt;
  }
  return std::make_pair(row, column);
}

/// 把深度图上某特征对应像素清成 0，用来构造「深度洞」。
inline void clearDepthAt(FrameObservation& frame, std::size_t featureIndex) {
  const std::optional<std::pair<int, int>> cell = depthCellOf(frame, featureIndex);
  if (!cell.has_value()) {
    return;
  }
  frame.depthMeters.at<float>(cell->first, cell->second) = 0.0F;
}

/// 把深度图上某特征对应像素乘一个系数，用来构造「实测深度与几何解不符」。
inline void scaleDepthAt(FrameObservation& frame, std::size_t featureIndex, double factor) {
  const std::optional<std::pair<int, int>> cell = depthCellOf(frame, featureIndex);
  if (!cell.has_value()) {
    return;
  }
  float& value = frame.depthMeters.at<float>(cell->first, cell->second);
  value = static_cast<float>(value * factor);
}

/// 建好两帧之后拿到的句柄（地图本身由调用方持有，`map::Map` 不可复制）。
struct MappingMapRig {
  map::KeyFrame* reference = nullptr;
  map::KeyFrame* current = nullptr;
  std::vector<map::MapPoint*> sharedPoints;
};

/**
 * @brief 把场景装进地图：两个关键帧 + 前 `mappedPointCount` 个点的共享观测。
 *
 * 共享观测是共视权重的唯一来源（`Map::addObservation` 在第二个观测者加入时
 * 加 1）。没有它们，`bestCovisibilityKeyFrames` 返回空，三角化连候选伙伴帧
 * 都拿不到——那不是要测的场景。
 *
 * @param map 调用方持有的地图；`map::Map` 禁止复制与移动，所以这里只接引用。
 */
inline MappingMapRig buildMappingMap(map::Map& map, const MappingScene& scene,
                                     const camera::Camera& camera,
                                     std::size_t mappedPointCount) {
  MappingMapRig rig;
  rig.reference = map.addKeyFrame(0.0, scene.referencePose, scene.reference.features,
                                  scene.reference.depthMeters, &camera);
  rig.current = map.addKeyFrame(1.0, scene.currentPose, scene.current.features,
                                scene.current.depthMeters, &camera);
  if (rig.reference == nullptr || rig.current == nullptr) {
    return rig;
  }

  const std::size_t limit = std::min(mappedPointCount, scene.points.size());
  for (std::size_t index = 0; index < limit; ++index) {
    map::MapPoint* mapPoint = map.addMapPoint(scene.points[index]);
    if (mapPoint == nullptr) {
      continue;
    }
    map.addObservation(rig.reference, mapPoint, index);
    map.addObservation(rig.current, mapPoint, index);
    rig.sharedPoints.push_back(mapPoint);
  }
  return rig;
}

}  // namespace sfc_slam::test
