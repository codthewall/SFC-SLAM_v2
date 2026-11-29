#pragma once

/**
 * @file tracker_fixture.h
 * @brief 跟踪测试共用的合成帧构造：确定性描述子、相机轨迹与地图装配。
 *
 * 为什么单独抽头文件：正常路径（test_tracker.cpp）与失败路径
 * （test_tracker_errors.cpp）必须用同一套「点 → 像素 → 描述子」的构造，
 * 否则两边对「一次成功的匹配」定义不同，内点阈值就没法互相参照；
 * R-012 的单文件 400 行上限也要求按职责拆开。
 *
 * 描述子为什么用 32 字节确定性 LCG 而不是随机数：
 * - 同一个点在不同帧里必须拿到同一个描述子，否则匹配必然失败——这是测试
 *   要固定的前提，而不是要测的东西；
 * - 不同点之间的 Hamming 距离期望 128 位、标准差约 8 位，恒大于默认上限 64，
 *   因此「最近邻一定是正确的那个点」可以当成测试前提来用。
 */

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include "camera/camera.h"
#include "features/feature_extractor.h"
#include "map/map.h"
#include "optimizer_scene.h"
#include "tracking/tracker.h"
#include "utils/se3.h"

#include "synthetic_geometry.h"

namespace sfc_slam::test {

/// 一个描述子的字节数（ORB 为 32 字节 = 256 bit）。
constexpr int kDescriptorBytes = 32;

/**
 * @brief 第 index 个点的确定性描述子。
 *
 * 同一 index 永远得到同一串字节；不同 index 的字节由不同种子展开，
 * 期望 Hamming 距离 128 位、标准差约 8 位 —— 远高于默认上限 64，
 * 因此最近邻搜索不会再「碰巧」选中错误的点。
 */
inline std::array<unsigned char, kDescriptorBytes> descriptorBytes(std::size_t index) {
  // 种子偏移一个奇数，避免 index = 0 退化成 LCG 的固定首值。
  std::uint32_t state = static_cast<std::uint32_t>(index * 2654435761u + 0x9E3779B9u);
  std::array<unsigned char, kDescriptorBytes> bytes{};
  for (int position = 0; position < kDescriptorBytes; ++position) {
    state = state * 1664525u + 1013904223u;
    bytes[static_cast<std::size_t>(position)] = static_cast<unsigned char>(state >> 24);
  }
  return bytes;
}

/// 造一行 CV_8U 描述子（1 x 32），内容取自 descriptorBytes。
inline cv::Mat descriptorRow(std::size_t index) {
  const std::array<unsigned char, kDescriptorBytes> bytes = descriptorBytes(index);
  cv::Mat row(1, kDescriptorBytes, CV_8U);
  for (int position = 0; position < kDescriptorBytes; ++position) {
    row.at<unsigned char>(0, position) = bytes[static_cast<std::size_t>(position)];
  }
  return row;
}

/**
 * @brief 一帧的观测：给定相机位姿，把世界点投影成像素。
 *
 * 无法投影（在相机后方 / 出图 / 贴近边界）的点被**跳过**，因此返回的
 * 特征索引与 points 的下标不再一一对应，但描述子仍严格取自点的下标
 * ——这正是生产代码依赖的关系（描述子属于地图点，不属于帧内序号）。
 *
 * @param descriptorSalt 加到点下标上的偏移；取非 0 值即可让整帧描述子与
 *        参考帧全部错开，用来构造「一个都匹配不上」的输入。
 */
inline features::Features observeFrame(const camera::Camera& camera, const utils::Mat4& pose,
                                       const std::vector<Eigen::Vector3d>& points,
                                       std::size_t descriptorSalt) {
  features::Features features;
  const camera::CameraIntrinsics& intrinsics = camera.intrinsics();
  constexpr double kMargin = 2.0;

  std::vector<cv::Mat> rows;
  for (std::size_t index = 0; index < points.size(); ++index) {
    const std::optional<Eigen::Vector2d> pixel = projectPixel(camera, pose, points[index]);
    if (!pixel.has_value()) {
      continue;
    }
    if (pixel->x() < kMargin || pixel->x() > intrinsics.width - kMargin || pixel->y() < kMargin ||
        pixel->y() > intrinsics.height - kMargin) {
      continue;
    }

    features::KeyPoint keyPoint;
    keyPoint.pixel = *pixel;
    const std::optional<camera::Point3> ray = camera.unproject(*pixel);
    if (ray.has_value()) {
      keyPoint.bearing = *ray;
    }
    features.keyPoints.push_back(keyPoint);
    rows.push_back(descriptorRow(index + descriptorSalt));
  }

  features.descriptors = cv::Mat(static_cast<int>(rows.size()), kDescriptorBytes, CV_8U);
  for (std::size_t index = 0; index < rows.size(); ++index) {
    rows[index].copyTo(features.descriptors.row(static_cast<int>(index)));
  }
  return features;
}

/**
 * @brief 一套测试场景：参考帧位姿、世界点云、参考帧观测。
 *
 * 点云在世界系里，参考帧观测的特征下标与 `points` 下标严格一一对应
 * （构造时已把投影失败的点剔除），因此可以直接当作地图点的观测装配。
 */
struct TrackingFixture {
  utils::Mat4 referencePose = utils::identityTransform();
  std::vector<Eigen::Vector3d> points;
  features::Features referenceFeatures;
};

/**
 * @brief 构造一套可观测量充足的点云与参考帧。
 *
 * 点在参考帧相机前方 1.5~4.0 米、横向 ±1.1 米内均匀撒开并剔除出图的，
 * 保证横纵分布不至于退化（点共线时 PnP 无唯一解）。
 */
inline TrackingFixture makeTrackingFixture(const camera::Camera& camera,
                                           const utils::Mat4& referencePose, int pointCount) {
  TrackingFixture fixture;
  fixture.referencePose = referencePose;

  // 复用优化器那套 LCG：同一份意图不该在两个测试文件里有两种随机源。
  DeterministicRandom random(20261130u);
  const camera::CameraIntrinsics& intrinsics = camera.intrinsics();
  for (int index = 0; index < pointCount; ++index) {
    const Eigen::Vector3d pointCamera(1.1 * random.symmetric(), 0.9 * random.symmetric(),
                                      2.75 + 1.25 * random.symmetric());
    const Eigen::Vector3d pointWorld = toWorld(referencePose, pointCamera);
    const std::optional<Eigen::Vector2d> pixel = projectPixel(camera, referencePose, pointWorld);
    if (!pixel.has_value()) {
      continue;
    }
    // 距边界 20 像素以上：给位姿扰动留出位移余量，否则「稍一动就出图」
    // 会让内点数随扰动大小跳变，阈值就无法稳定。
    if (pixel->x() < 20.0 || pixel->x() > intrinsics.width - 20.0 || pixel->y() < 20.0 ||
        pixel->y() > intrinsics.height - 20.0) {
      continue;
    }
    fixture.points.push_back(pointWorld);
  }

  fixture.referenceFeatures = observeFrame(camera, referencePose, fixture.points, 0);
  return fixture;
}

/**
 * @brief 把场景装进地图：一个参考关键帧 + 每个点一条观测。
 *
 * 不用 Initializer：这里要精确控制「哪个特征观测哪个点」，而初始化器是从
 * 深度图反推的。直接走 Map 的接口能让失败路径测试只改一处就成立。
 */
inline map::KeyFrame* addReferenceKeyFrame(map::Map& map, const TrackingFixture& fixture,
                                           const camera::Camera& camera, double timestamp) {
  map::KeyFrame* reference =
      map.addKeyFrame(timestamp, fixture.referencePose, fixture.referenceFeatures, cv::Mat(),
                      &camera);
  if (reference == nullptr) {
    return nullptr;
  }
  for (std::size_t index = 0; index < fixture.points.size(); ++index) {
    map::MapPoint* mapPoint = map.addMapPoint(fixture.points[index]);
    if (mapPoint == nullptr) {
      continue;
    }
    map.addObservation(reference, mapPoint, index);
  }
  return reference;
}

/// 拼一次跟踪输入（打包以满足 R-014 的参数数量上限）。
inline tracking::TrackInput makeTrackInput(const features::Features& features, double timestamp,
                                           const utils::Mat4& initialPose,
                                           const map::KeyFrame* reference,
                                           const camera::Camera& camera) {
  tracking::TrackInput input;
  input.timestamp = timestamp;
  input.features = features;
  input.initialPose = initialPose;
  input.reference = reference;
  input.camera = &camera;
  return input;
}

/// 把 variant 结果转成 optional，方便 ASSERT 后直接取值。
inline std::optional<tracking::TrackResult> trackResultOf(const tracking::TrackOutcome& outcome) {
  if (std::holds_alternative<tracking::TrackResult>(outcome)) {
    return std::get<tracking::TrackResult>(outcome);
  }
  return std::nullopt;
}

inline std::optional<tracking::TrackingError> trackErrorOf(const tracking::TrackOutcome& outcome) {
  if (std::holds_alternative<tracking::TrackingError>(outcome)) {
    return std::get<tracking::TrackingError>(outcome);
  }
  return std::nullopt;
}

/// 把跟踪错误拼成可读文本，让 ASSERT 的输出直接说明问题。
inline std::string trackErrorText(const tracking::TrackOutcome& outcome) {
  if (const std::optional<tracking::TrackingError> error = trackErrorOf(outcome)) {
    return error->describe();
  }
  return "成功";
}

/**
 * @brief 一套宽松的跟踪参数：把「内点下限」从 30 降到 1。
 *
 * 正常路径要验证的是位姿精度，不是「点数够不够 30」；把下限留在默认值会让
 * 点数较少的小场景直接失败，掩盖真正的断言对象。
 */
inline tracking::TrackerConfig lenientTrackerConfig() {
  tracking::TrackerConfig config;
  config.minInliers = 1;
  return config;
}

}  // namespace sfc_slam::test
