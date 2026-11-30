#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <set>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include "camera/camera.h"
#include "features/feature_extractor.h"
#include "map/key_frame.h"
#include "map/map.h"
#include "map/map_point.h"
#include "mapping/local_ba.h"
#include "optimization/g2o_optimizer.h"
#include "optimization/optimizer.h"
#include "optimizer_scene.h"
#include "synthetic_geometry.h"
#include "tracker_fixture.h"
#include "utils/se3.h"

namespace sfc_slam::test {

/// 一条时间线上的合成场景：若干帧沿 x 轴平移，共享同一批世界点。
struct TimelineRig {
  camera::PinholeRgbdCamera camera = makeCamera();
  std::vector<utils::Mat4> truthPoses;
  std::vector<Eigen::Vector3d> points;
  std::vector<features::Features> frameFeatures;
};

/// 点在某一帧里是否落在画面内、且离边界留有余量。
inline bool visibleWithMargin(const camera::Camera& camera, const utils::Mat4& pose,
                              const Eigen::Vector3d& pointWorld, double margin) {
  const std::optional<Eigen::Vector2d> pixel = projectPixel(camera, pose, pointWorld);
  if (!pixel.has_value()) {
    return false;
  }
  const camera::CameraIntrinsics& intrinsics = camera.intrinsics();
  const double maximumX = static_cast<double>(intrinsics.width - 1) - margin;
  const double maximumY = static_cast<double>(intrinsics.height - 1) - margin;
  return pixel->x() >= margin && pixel->y() >= margin && pixel->x() <= maximumX &&
         pixel->y() <= maximumY;
}

/**
 * @brief 造一条时间线场景。
 *
 * 只保留**所有帧**都看得见的点：局部 BA 要求各帧的特征索引对齐到同一个世界点，
 * 任何一帧漏掉都会让 `featureIndexOf` 在该帧查不到，观测凭空少一条。
 */
inline TimelineRig makeRig(const std::vector<utils::Mat4>& truthPoses, std::size_t pointCount) {
  TimelineRig rig;
  rig.truthPoses = truthPoses;
  const std::size_t frameCount = rig.truthPoses.size();

  const double margin = 20.0;
  DeterministicRandom random(31415926u);
  std::vector<std::vector<Eigen::Vector2d>> pixelsPerFrame(frameCount);
  std::vector<std::set<std::pair<int, int>>> usedPerFrame(frameCount);
  const std::size_t attemptLimit = pointCount * 20;

  for (std::size_t attempt = 0; attempt < attemptLimit && rig.points.size() < pointCount; ++attempt) {
    const Eigen::Vector3d candidate(1.0 * random.symmetric(), 0.7 * random.symmetric(),
                                    3.25 + 0.75 * random.symmetric());
    std::vector<Eigen::Vector2d> framePixels;
    bool usable = true;
    for (std::size_t frame = 0; frame < frameCount && usable; ++frame) {
      if (!visibleWithMargin(rig.camera, rig.truthPoses[frame], candidate, margin)) {
        usable = false;
        break;
      }
      const Eigen::Vector2d pixel = *projectPixel(rig.camera, rig.truthPoses[frame], candidate);
      const std::pair<int, int> cell(static_cast<int>(std::lround(pixel.x())),
                                     static_cast<int>(std::lround(pixel.y())));
      // 同一帧里两个特征挤到同一个像素上，观测就分不清是谁的了。
      if (usedPerFrame[frame].count(cell) != 0) {
        usable = false;
        break;
      }
      framePixels.push_back(pixel);
    }
    if (!usable) {
      continue;
    }
    rig.points.push_back(candidate);
    for (std::size_t frame = 0; frame < frameCount; ++frame) {
      usedPerFrame[frame].insert(std::pair<int, int>(static_cast<int>(std::lround(framePixels[frame].x())),
                                                    static_cast<int>(std::lround(framePixels[frame].y()))));
    }
  }

  for (std::size_t frame = 0; frame < frameCount; ++frame) {
    features::Features frameFeatures;
    cv::Mat descriptors(static_cast<int>(rig.points.size()), kDescriptorBytes, CV_8U);
    for (std::size_t index = 0; index < rig.points.size(); ++index) {
      const Eigen::Vector2d pixel = *projectPixel(rig.camera, rig.truthPoses[frame], rig.points[index]);
      features::KeyPoint keyPoint;
      keyPoint.pixel = pixel;
      keyPoint.level = 0;
      keyPoint.scale = 1.0;
      keyPoint.bearing = *rig.camera.unproject(pixel);
      frameFeatures.keyPoints.push_back(keyPoint);
      descriptorRow(index).copyTo(descriptors.row(static_cast<int>(index)));
    }
    frameFeatures.descriptors = descriptors;
    rig.frameFeatures.push_back(std::move(frameFeatures));
  }
  return rig;
}

/// 沿 x 轴平移的时间线场景（所有帧都看得见同一批点）。
inline TimelineRig makeTimelineRig(std::size_t frameCount, std::size_t pointCount,
                                   double frameStepMeters = 0.15) {
  std::vector<utils::Mat4> truthPoses;
  truthPoses.reserve(frameCount);
  for (std::size_t index = 0; index < frameCount; ++index) {
    const double offset = frameStepMeters * static_cast<double>(index);
    truthPoses.push_back(makePose(0.0, 0.0, 0.0, Eigen::Vector3d(offset, 0.0, 0.0)));
  }
  return makeRig(truthPoses, pointCount);
}

/// 边走边转的相机轨迹：旋转让 6 自由度都受到约束，避免「纯平移直列」的弱几何。
inline TimelineRig makeYawingRig(std::size_t frameCount, std::size_t pointCount,
                                 double frameStepMeters = 0.12, double yawStepRadians = 0.12) {
  std::vector<utils::Mat4> truthPoses;
  truthPoses.reserve(frameCount);
  for (std::size_t index = 0; index < frameCount; ++index) {
    const double offset = frameStepMeters * static_cast<double>(index);
    truthPoses.push_back(
        makePose(0.0, 0.0, yawStepRadians * static_cast<double>(index), Eigen::Vector3d(offset, 0.0, 0.0)));
  }
  return makeRig(truthPoses, pointCount);
}

/// 建进地图后返回的句柄，顺序与 `TimelineRig` 一致。
struct TimelineHandles {
  std::vector<map::KeyFrame*> frames;
  std::vector<map::MapPoint*> points;
};

/**
 * @brief 把时间线场景建成地图：每帧一个关键帧，每个点被所有帧观测。
 *
 * 观测是共视权重的唯一来源，也是局部窗口能收拢成一张图的前提。
 */
inline TimelineHandles buildTimelineMap(map::Map& map, const TimelineRig& rig,
                                       double timestampStep = 0.1) {
  TimelineHandles handles;
  for (std::size_t frame = 0; frame < rig.truthPoses.size(); ++frame) {
    map::KeyFrame* keyFrame =
        map.addKeyFrame(timestampStep * static_cast<double>(frame), rig.truthPoses[frame],
                        rig.frameFeatures[frame], cv::Mat(), &rig.camera);
    handles.frames.push_back(keyFrame);
  }
  for (std::size_t index = 0; index < rig.points.size(); ++index) {
    map::MapPoint* mapPoint = map.addMapPoint(rig.points[index]);
    for (map::KeyFrame* keyFrame : handles.frames) {
      map.addObservation(keyFrame, mapPoint, index);
    }
    handles.points.push_back(mapPoint);
  }
  return handles;
}

/**
 * @brief 同 `buildTimelineMap`，但给每帧挂一张「正对相机、距离恒定」的平面深度图。
 *
 * 局部 BA 的重力先验要靠深度图提平面才建得起来；时间线场景本来不带深度，
 * 这里补一张最简单的平面（所有像素同一个深度值），法向就是相机 +Z。
 */
inline TimelineHandles buildTimelineMapWithPlaneDepth(map::Map& map, const TimelineRig& rig,
                                                     double depthMeters,
                                                     double timestampStep = 0.1) {
  const camera::CameraIntrinsics& intrinsics = rig.camera.intrinsics();
  const cv::Mat planeDepth(intrinsics.height, intrinsics.width, CV_32FC1,
                           cv::Scalar(static_cast<float>(depthMeters)));
  TimelineHandles handles;
  for (std::size_t frame = 0; frame < rig.truthPoses.size(); ++frame) {
    map::KeyFrame* keyFrame =
        map.addKeyFrame(timestampStep * static_cast<double>(frame), rig.truthPoses[frame],
                        rig.frameFeatures[frame], planeDepth, &rig.camera);
    handles.frames.push_back(keyFrame);
  }
  for (std::size_t index = 0; index < rig.points.size(); ++index) {
    map::MapPoint* mapPoint = map.addMapPoint(rig.points[index]);
    for (map::KeyFrame* keyFrame : handles.frames) {
      map.addObservation(keyFrame, mapPoint, index);
    }
    handles.points.push_back(mapPoint);
  }
  return handles;
}

/**
 * @brief 把位姿与地图点都推歪，好让局部 BA 有活干。
 *
 * 最后一个关键帧是局部 BA 的锚点，保持真值不动：锚点也歪的话，
 * 「优化后误差下降」就分不清是求解器在工作还是整体在漂。
 */
inline void perturbPoints(const TimelineHandles& handles, double sigma, std::uint32_t seed) {
  DeterministicRandom random(seed);
  for (map::MapPoint* point : handles.points) {
    const Eigen::Vector3d drift(sigma * random.symmetric(), sigma * random.symmetric(),
                                sigma * random.symmetric());
    point->setPosition(point->position() + drift);
  }
}

inline void perturbTimeline(const TimelineHandles& handles, double translationSigma,
                            double rotationSigma, std::uint32_t seed, double pointSigma) {
  DeterministicRandom random(seed);
  for (std::size_t index = 0; index + 1 < handles.frames.size(); ++index) {
    handles.frames[index]->setPose(
        perturbPose(handles.frames[index]->pose(), translationSigma, rotationSigma, random));
  }
  perturbPoints(handles, pointSigma, seed + 1);
}

/// 某个关键帧相对真值的平移偏差（米）。
inline double poseDriftFrom(const map::KeyFrame& keyFrame, const utils::Mat4& truth) {
  return (utils::translationOf(keyFrame.pose()) - utils::translationOf(truth)).norm();
}

/// 一批地图点相对真值位置的均方根偏差（米）。
inline double pointDriftFrom(const std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>>& pairs) {
  if (pairs.empty()) {
    return 0.0;
  }
  double sum = 0.0;
  for (const auto& pair : pairs) {
    sum += (pair.first - pair.second).squaredNorm();
  }
  return std::sqrt(sum / static_cast<double>(pairs.size()));
}

/// 把「当前位置 / 真值位置」配成对，喂给 `pointDriftFrom`。
inline std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> pointPairs(
    const std::vector<map::MapPoint*>& points, const std::vector<Eigen::Vector3d>& truth) {
  std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> pairs;
  const std::size_t count = std::min(points.size(), truth.size());
  for (std::size_t index = 0; index < count; ++index) {
    pairs.emplace_back(points[index]->position(), truth[index]);
  }
  return pairs;
}

/**
 * @brief 记录调用参数的优化器：转发给真实的 g2o，同时留下它收到了什么。
 *
 * 「与 g2o 直调对拍」需要两份完全相同的输入，这份记录就是那份输入。
 */
class RecordingOptimizer final : public optimization::Optimizer {
 public:
  RecordingOptimizer() = default;

  [[nodiscard]] const optimization::OptimizerConfig& config() const override {
    return mInner.config();
  }

  [[nodiscard]] optimization::PoseOutcome refinePose(
      const camera::Camera& camera, const utils::Mat4& initialPose,
      const std::vector<optimization::PoseObservation>& observations,
      const std::optional<optimization::PosePrior>& prior) const override {
    return mInner.refinePose(camera, initialPose, observations, prior);
  }

  [[nodiscard]] optimization::BaOutcome localBundleAdjustment(
      const camera::Camera& camera, const std::vector<optimization::BaFrame>& frames,
      const std::vector<optimization::BaPoint>& points,
      const std::vector<optimization::BaObservation>& observations,
      const optimization::GravityPrior* /*gravity*/) const override {
    mFrames = frames;
    mPoints = points;
    mObservations = observations;
    ++mCallCount;
    return mInner.localBundleAdjustment(camera, frames, points, observations);
  }

  [[nodiscard]] std::size_t callCount() const { return mCallCount; }
  [[nodiscard]] const std::vector<optimization::BaFrame>& capturedFrames() const { return mFrames; }
  [[nodiscard]] const std::vector<optimization::BaPoint>& capturedPoints() const { return mPoints; }
  [[nodiscard]] const std::vector<optimization::BaObservation>& capturedObservations() const {
    return mObservations;
  }

 private:
  optimization::G2oOptimizer mInner;
  mutable std::vector<optimization::BaFrame> mFrames;
  mutable std::vector<optimization::BaPoint> mPoints;
  mutable std::vector<optimization::BaObservation> mObservations;
  mutable std::size_t mCallCount = 0;
};

/**
 * @brief 完全可控的假优化器：验证「求解失败时地图不动」这类边界。
 *
 * 默认成功并原样返回输入；`failWith` 置位后直接返回错误；
 * `breakRigidity` 置位后返回一个非刚体变换，检验回填前的校验。
 */
class ScriptedOptimizer final : public optimization::Optimizer {
 public:
  ScriptedOptimizer() = default;

  [[nodiscard]] const optimization::OptimizerConfig& config() const override { return mConfig; }

  [[nodiscard]] optimization::PoseOutcome refinePose(
      const camera::Camera& camera, const utils::Mat4& initialPose,
      const std::vector<optimization::PoseObservation>& observations,
      const std::optional<optimization::PosePrior>& prior) const override {
    (void)camera;
    (void)observations;
    (void)prior;
    return initialPose;
  }

  [[nodiscard]] optimization::BaOutcome localBundleAdjustment(
      const camera::Camera& camera, const std::vector<optimization::BaFrame>& frames,
      const std::vector<optimization::BaPoint>& points,
      const std::vector<optimization::BaObservation>& observations,
      const optimization::GravityPrior* /*gravity*/) const override {
    (void)camera;
    (void)observations;
    frameCount = frames.size();
    pointCount = points.size();
    if (failWith.has_value()) {
      return *failWith;
    }
    optimization::OptimizationResult result;
    result.poses.reserve(frames.size());
    for (const optimization::BaFrame& frame : frames) {
      utils::Mat4 pose = frame.pose;
      if (breakRigidity) {
        pose(0, 0) = 2.0;
      }
      result.poses.push_back(pose);
    }
    result.points.reserve(points.size());
    for (const optimization::BaPoint& point : points) {
      result.points.push_back(point.position);
    }
    result.initialChi2 = 10.0;
    result.finalChi2 = 1.0;
    result.iterations = 3;
    result.converged = true;
    return result;
  }

  std::optional<optimization::OptimizationError> failWith;
  bool breakRigidity = false;
  mutable std::size_t frameCount = 0;
  mutable std::size_t pointCount = 0;

 private:
  optimization::OptimizerConfig mConfig;
};

inline const mapping::LocalBaSummary* localBaSummaryOf(const mapping::LocalBaOutcome& outcome) {
  return std::get_if<mapping::LocalBaSummary>(&outcome);
}

inline const optimization::OptimizationError* localBaErrorOf(const mapping::LocalBaOutcome& outcome) {
  return std::get_if<optimization::OptimizationError>(&outcome);
}

}  // namespace sfc_slam::test
