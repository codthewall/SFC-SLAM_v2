/**
 * @file initializer.cpp
 * @brief RGB-D 初始化的实现。
 */

#include "tracking/initializer.h"

#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <utility>

#include "camera/camera.h"

namespace sfc_slam::tracking {

namespace {

/// 深度图必须是单通道 float（米制）。其他类型说明上游没走 convertDepthToMeters。
constexpr int kExpectedDepthType = CV_32FC1;

/// 一个「可用」的初始地图点候选：特征索引 + 已经落在世界系的三维坐标。
struct Candidate {
  std::size_t featureIndex = 0;
  Eigen::Vector3d positionWorld = Eigen::Vector3d::Zero();
};

/// 空跑阶段的跳过统计，判定通过后被结果结构体接手。
struct Tally {
  std::size_t outsideImage = 0;
  std::size_t zeroDepth = 0;
  std::size_t outOfRangeDepth = 0;
};

[[nodiscard]] InitializationError makeError(InitializationErrorCode code, std::string message) {
  InitializationError error;
  error.code = code;
  error.message = std::move(message);
  return error;
}

/**
 * @brief 把像素坐标取整成深度图索引。
 * @return 落在图像外时返回 false。
 */
[[nodiscard]] bool pixelToIndex(const Eigen::Vector2d& pixel, const cv::Mat& depth, int& column,
                                int& row) {
  if (!std::isfinite(pixel.x()) || !std::isfinite(pixel.y())) {
    return false;
  }
  column = static_cast<int>(std::lround(pixel.x()));
  row = static_cast<int>(std::lround(pixel.y()));
  return column >= 0 && row >= 0 && column < depth.cols && row < depth.rows;
}

}  // namespace

std::string InitializationError::describe() const { return message; }

Initializer::Initializer(InitializerConfig config) : mConfig(config) {
  if (!(mConfig.depthMax > mConfig.depthMin)) {
    throw std::invalid_argument("Initializer: depthMax 必须大于 depthMin");
  }
  if (mConfig.depthMin < 0.0) {
    throw std::invalid_argument("Initializer: depthMin 不能为负");
  }
  if (mConfig.minMapPoints == 0) {
    throw std::invalid_argument("Initializer: minMapPoints 必须大于 0");
  }
}

InitializationOutcome Initializer::initialize(map::Map& map, const InitializationInput& input,
                                              const camera::Camera& camera) const {
  // 输入校验：这里的每条都是「调用方搞错了」，与场景质量无关，因此直接报错而不是跳过。
  if (input.features.keyPoints.empty()) {
    return makeError(InitializationErrorCode::kInvalidInput, "初始化失败：首帧没有任何特征点");
  }
  if (input.features.descriptors.rows !=
      static_cast<int>(input.features.keyPoints.size())) {
    return makeError(InitializationErrorCode::kInvalidInput,
                     "初始化失败：描述子行数与关键点数量不一致");
  }
  if (!utils::isRigidTransform(input.pose)) {
    return makeError(InitializationErrorCode::kInvalidInput, "初始化失败：位姿不是刚体变换");
  }
  if (input.depthMeters.empty()) {
    return makeError(InitializationErrorCode::kInvalidInput, "初始化失败：深度图为空");
  }
  if (input.depthMeters.type() != kExpectedDepthType) {
    return makeError(InitializationErrorCode::kInvalidInput,
                     "初始化失败：深度图必须是 CV_32FC1 米制深度（先用 convertDepthToMeters）");
  }
  const camera::CameraIntrinsics& intrinsics = camera.intrinsics();
  if (input.depthMeters.cols != intrinsics.width ||
      input.depthMeters.rows != intrinsics.height) {
    return makeError(InitializationErrorCode::kDepthSizeMismatch,
                     "初始化失败：深度图尺寸与相机内参不一致");
  }

  // 第一遍空跑：只统计可用点，不碰地图。
  // 为什么必须先空跑：一旦先建了关键帧再发现点数不足，地图就处于「半成品」状态，
  // 上层既不能重试（会重复建帧）也不能继续（跟踪必然失败）。
  const Eigen::Matrix3d rotation = utils::rotationOf(input.pose);
  const Eigen::Vector3d translation = utils::translationOf(input.pose);

  std::vector<Candidate> candidates;
  Tally tally;
  candidates.reserve(input.features.keyPoints.size());

  for (std::size_t index = 0; index < input.features.keyPoints.size(); ++index) {
    const features::KeyPoint& keyPoint = input.features.keyPoints[index];
    int column = 0;
    int row = 0;
    if (!pixelToIndex(keyPoint.pixel, input.depthMeters, column, row) ||
        !camera.isInsideImage(keyPoint.pixel)) {
      ++tally.outsideImage;
      continue;
    }
    const double depth = static_cast<double>(input.depthMeters.at<float>(row, column));
    if (!(depth > 0.0)) {
      ++tally.zeroDepth;
      continue;
    }
    if (depth < mConfig.depthMin || depth > mConfig.depthMax) {
      ++tally.outOfRangeDepth;
      continue;
    }
    // TUM 的深度是光轴方向的 Z，不是到相机中心的欧氏距离，
    // 所以这里直接用 Z 缩放那条 z=1 的归一化射线。
    const Eigen::Vector3d pointCamera = keyPoint.bearing * depth;
    candidates.push_back(Candidate{index, rotation * pointCamera + translation});
  }

  if (candidates.size() < mConfig.minMapPoints) {
    return makeError(InitializationErrorCode::kTooFewMapPoints,
                     "初始化失败：可用深度点仅 " + std::to_string(candidates.size()) +
                         " 个，低于下限 " + std::to_string(mConfig.minMapPoints));
  }

  // 第二遍才真正写地图：到这里为止前置条件都已满足，不可能中途失败。
  map::KeyFrame* keyFrame =
      map.addKeyFrame(input.timestamp, input.pose, input.features, input.depthMeters, &camera);
  if (keyFrame == nullptr) {
    return makeError(InitializationErrorCode::kInvalidInput, "初始化失败：地图拒绝创建关键帧");
  }

  InitializationResult result;
  result.keyFrame = keyFrame;
  result.skippedOutsideImage = tally.outsideImage;
  result.skippedZeroDepth = tally.zeroDepth;
  result.skippedOutOfRangeDepth = tally.outOfRangeDepth;
  result.mapPoints.reserve(candidates.size());

  for (const Candidate& candidate : candidates) {
    map::MapPoint* mapPoint = map.addMapPoint(candidate.positionWorld);
    if (mapPoint == nullptr) {
      continue;
    }
    mapPoint->setSource(map::MapPointSource::kInitialization);
    map.addObservation(keyFrame, mapPoint, candidate.featureIndex);
    result.mapPoints.push_back(mapPoint);
  }

  if (result.mapPoints.size() < mConfig.minMapPoints) {
    return makeError(InitializationErrorCode::kTooFewMapPoints,
                     "初始化失败：地图只接受了 " + std::to_string(result.mapPoints.size()) +
                         " 个地图点，低于下限 " + std::to_string(mConfig.minMapPoints));
  }
  return result;
}

}  // namespace sfc_slam::tracking
