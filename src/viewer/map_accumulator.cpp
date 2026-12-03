#include "viewer/map_accumulator.h"

#include <cmath>

namespace sfc_slam::viewer {

namespace {

/// 投不到图像里时用的中性色（浅灰蓝）：比纯白/纯黑更容易和真彩色区分开。
const Eigen::Vector3f kFallbackColor{0.55F, 0.62F, 0.72F};

}  // namespace

void MapAccumulator::reset() {
  mCurrent.reset();
  mMapRevision = 0;
  mLastFrameIndex = 0;
  mHasTrajectoryAnchor = false;
}

Eigen::Vector3f MapAccumulator::sampleColor(const Eigen::Vector3f& positionWorld,
                                            const utils::Mat4& poseWorldToCamera,
                                            const ColorSource& colorSource) const {
  if (!colorSource.usable()) {
    return kFallbackColor;
  }

  // poseWorldToCamera 是 T_world_camera（相机 → 世界），求逆只要转置加一次乘法：
  // X_camera = Rᵀ · (X_world − t)。
  const Eigen::Matrix3d rotation = poseWorldToCamera.block<3, 3>(0, 0);
  const Eigen::Vector3d translation = poseWorldToCamera.block<3, 1>(0, 3);
  const Eigen::Vector3d camera =
      rotation.transpose() * (positionWorld.cast<double>() - translation);
  if (camera.z() <= 1.0e-3) {
    return kFallbackColor;
  }

  const double u = colorSource.fx * camera.x() / camera.z() + colorSource.cx;
  const double v = colorSource.fy * camera.y() / camera.z() + colorSource.cy;
  const int column = static_cast<int>(std::lround(u));
  const int row = static_cast<int>(std::lround(v));
  if (column < 0 || row < 0 || column >= colorSource.image->width() ||
      row >= colorSource.image->height()) {
    return kFallbackColor;
  }

  const QColor color = colorSource.image->pixelColor(column, row);
  return Eigen::Vector3f(static_cast<float>(color.redF()), static_cast<float>(color.greenF()),
                         static_cast<float>(color.blueF()));
}

std::shared_ptr<const MapSnapshot> MapAccumulator::ingest(
    const system::FrameObservation& observation, const ColorSource& colorSource,
    const std::shared_ptr<const system::DenseMapSnapshot>& dense) {
  const bool isFirstFrame = mCurrent == nullptr;
  const bool mapChanged = isFirstFrame || observation.mapRevision != mMapRevision;
  const bool hasNewPose = observation.hasPose && (!mHasTrajectoryAnchor ||
                                                  observation.frameIndex != mLastFrameIndex);

  // 稠密快照的版本号独立于稀疏地图：它可能在一帧之间被后台重建（BA 写回、
  // 回环修正），而稀疏地图完全没动。所以它也参与「这一帧要不要重画」的判断。
  const bool denseChanged = dense != nullptr &&
                            (mCurrent == nullptr || mCurrent->dense == nullptr ||
                             mCurrent->dense->revision != dense->revision);

  if (!mapChanged && !hasNewPose && !denseChanged && mCurrent != nullptr) {
    return mCurrent;
  }

  auto next = std::make_shared<MapSnapshot>();
  next->mapRevision = mapChanged ? observation.mapRevision : mMapRevision;

  // ---- 点云、颜色与关键帧：只在版本号变化时重建 ----
  if (mapChanged) {
    std::vector<Eigen::Vector3f> points;
    std::vector<Eigen::Vector3f> colors;
    if (!isFirstFrame && mCurrent->mapPoints != nullptr) {
      points = *mCurrent->mapPoints;
      if (mCurrent->mapPointColors != nullptr) {
        colors = *mCurrent->mapPointColors;
      }
    }
    colors.resize(points.size(), kFallbackColor);

    points.reserve(points.size() + observation.newMapPoints.size());
    colors.reserve(colors.size() + observation.newMapPoints.size());
    for (const system::MapPointObservation& point : observation.newMapPoints) {
      points.push_back(point.positionWorld);
      // 新点用**当前帧**的位姿取色：它多半就是这一帧刚三角化出来的，像素能对上。
      colors.push_back(observation.hasPose
                           ? sampleColor(point.positionWorld, observation.poseWorldToCamera,
                                         colorSource)
                           : kFallbackColor);
    }

    std::vector<utils::Mat4> poses;
    if (!isFirstFrame && mCurrent->keyFramePoses != nullptr) {
      poses = *mCurrent->keyFramePoses;
    }
    poses.reserve(poses.size() + observation.newKeyFrames.size());
    for (const system::KeyFrameObservation& keyFrame : observation.newKeyFrames) {
      poses.push_back(keyFrame.poseWorldToCamera);
    }

    next->mapPoints = std::make_shared<const std::vector<Eigen::Vector3f>>(std::move(points));
    next->mapPointColors =
        std::make_shared<const std::vector<Eigen::Vector3f>>(std::move(colors));
    next->keyFramePoses = std::make_shared<const std::vector<utils::Mat4>>(std::move(poses));
    mMapRevision = next->mapRevision;
  } else {
    next->mapPoints = mCurrent->mapPoints;
    next->mapPointColors = mCurrent->mapPointColors;
    next->keyFramePoses = mCurrent->keyFramePoses;
  }

  // ---- 轨迹：每帧一格，只复制那几百个点 ----
  if (!isFirstFrame) {
    next->trajectory = mCurrent->trajectory;
  }
  // 同一帧可能因为「稠密快照刚重建完」而二次进入这里；轨迹一格只对应一帧，
  // 用帧号挡住重复追加，否则同一位姿会在轨迹上叠出一个尖刺。
  const bool isNewFrameForTrajectory =
      !mHasTrajectoryAnchor || observation.frameIndex != mLastFrameIndex;
  if (observation.hasPose) {
    next->currentPose = observation.poseWorldToCamera;
    if (isNewFrameForTrajectory) {
      // 位姿矩阵是 T_world_camera，取平移列就是相机在世界里的位置。
      next->trajectory.push_back(
          observation.poseWorldToCamera.block<3, 1>(0, 3).cast<float>());
      mHasTrajectoryAnchor = true;
    }
  } else {
    next->currentPose = isFirstFrame ? std::nullopt : mCurrent->currentPose;
  }
  mLastFrameIndex = observation.frameIndex;

  // 稠密点云：核心库已按关键帧重建，这里只转发冻结快照；没有就沿上一份。
  next->dense = dense;
  if (next->dense == nullptr && !isFirstFrame) {
    next->dense = mCurrent->dense;
  }

  mCurrent = next;
  return mCurrent;
}

}  // namespace sfc_slam::viewer
