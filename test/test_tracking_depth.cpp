/**
 * @file test_tracking_depth.cpp
 * @brief 深度一致性门（tracking/depth_gate.h）与跟踪器的深度拒配行为。
 *
 * 覆盖三件事：
 * 1. `robustDepthAt` 在深度洞、边界与类型不符时的取值语义；
 * 2. `depthAgrees` 的绝对 + 相对容差；
 * 3. 端到端：深度与地图点预测深度一致时对应全部保留，不一致时被逐条挡下
 *    且计入 `rejectedByDepth`。
 */

#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

#include <Eigen/Core>
#include <gtest/gtest.h>
#include <opencv2/core.hpp>

#include "camera/camera.h"
#include "features/feature_extractor.h"
#include "map/map.h"
#include "tracker_fixture.h"
#include "tracking/depth_gate.h"
#include "tracking/tracker.h"
#include "utils/se3.h"

namespace sfc_slam::test {
namespace {

using tracking::detail::DepthGateConfig;
using tracking::detail::depthAgrees;
using tracking::detail::robustDepthAt;

/// 造一张全零（无效）的米制深度图。
cv::Mat blankDepth(int rows, int columns) {
  return cv::Mat::zeros(rows, columns, CV_32F);
}

TEST(DepthGate, 邻域中位数跳过深度洞) {
  cv::Mat depth = blankDepth(8, 8);
  depth.at<float>(4, 4) = 1.0f;
  depth.at<float>(4, 5) = 3.0f;
  depth.at<float>(5, 4) = 2.0f;
  // 3x3 邻域内只有 1.0 / 2.0 / 3.0 三个有效值，中位数是 2.0。
  const std::optional<double> depth4x4 = robustDepthAt(depth, Eigen::Vector2d(4.0, 4.0), 1);
  ASSERT_TRUE(depth4x4.has_value());
  EXPECT_NEAR(*depth4x4, 2.0, 1e-9);
}

TEST(DepthGate, 邻域全无效时返回空) {
  const cv::Mat depth = blankDepth(8, 8);
  EXPECT_FALSE(robustDepthAt(depth, Eigen::Vector2d(3.0, 3.0), 1).has_value());
}

TEST(DepthGate, 半径零只取单像素) {
  cv::Mat depth = blankDepth(8, 8);
  depth.at<float>(2, 2) = 1.5f;
  depth.at<float>(2, 3) = 9.0f;
  const std::optional<double> single = robustDepthAt(depth, Eigen::Vector2d(2.0, 2.0), 0);
  ASSERT_TRUE(single.has_value());
  EXPECT_NEAR(*single, 1.5, 1e-9);
  // 单像素是 0（无效）时，即使邻居有值也不该被采纳。
  EXPECT_FALSE(robustDepthAt(depth, Eigen::Vector2d(5.0, 5.0), 0).has_value());
}

TEST(DepthGate, 边界像素裁剪邻域而不是报错) {
  cv::Mat depth = blankDepth(8, 8);
  depth.at<float>(0, 0) = 2.0f;
  depth.at<float>(1, 1) = 2.4f;
  // 角点邻域被裁到 2x2，只有 2.0 与 2.4 两个有效值；偶数个取上中位（nth_element 取 size/2）。
  const std::optional<double> corner = robustDepthAt(depth, Eigen::Vector2d(0.0, 0.0), 1);
  ASSERT_TRUE(corner.has_value());
  EXPECT_NEAR(*corner, 2.4, 1e-6);  // float 存储，留出单精度余量
}

TEST(DepthGate, 深度图类型不符时返回空) {
  const cv::Mat wrongType(4, 4, CV_16U, cv::Scalar(1000));
  EXPECT_FALSE(robustDepthAt(wrongType, Eigen::Vector2d(1.0, 1.0), 1).has_value());
}

TEST(DepthGate, 容差是绝对值加相对值) {
  const DepthGateConfig config{0.03, 0.03, 1};
  // 预测 1 m：容差 0.03 + 0.03*1 = 0.06。
  EXPECT_TRUE(depthAgrees(1.05, 1.0, config));
  EXPECT_FALSE(depthAgrees(1.07, 1.0, config));
  // 预测 4 m：容差 0.03 + 0.12 = 0.15，同样的绝对差在远处更宽松。
  EXPECT_TRUE(depthAgrees(4.12, 4.0, config));
  EXPECT_FALSE(depthAgrees(4.20, 4.0, config));
}

TEST(DepthGate, 非正或非有限深度一律不一致) {
  const DepthGateConfig config{0.03, 0.03, 1};
  EXPECT_FALSE(depthAgrees(0.0, 1.0, config));
  EXPECT_FALSE(depthAgrees(1.0, 0.0, config));
  EXPECT_FALSE(depthAgrees(-1.0, 1.0, config));
  EXPECT_FALSE(depthAgrees(std::nan(""), 1.0, config));
}

/**
 * @brief 端到端场景：参考帧 + 点云 + 一帧观测（位姿与参考帧相同）。
 *
 * 位姿取参考帧位姿，所以每个点的预测深度就是它在参考帧里的 z；这样能精确地
 * 按「哪个点该被深度门拦下」来铺深度图。
 */
struct DepthScene {
  DepthScene() : camera(makeCamera()) {}

  camera::PinholeRgbdCamera camera;
  map::Map map;
  TrackingFixture fixture;
  map::KeyFrame* reference = nullptr;
  features::Features current;
  std::vector<double> depths;  ///< 与 current.keyPoints 一一对应的真实深度
};

void buildDepthScene(DepthScene& scene, int pointCount) {
  const utils::Mat4 pose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  scene.fixture = makeTrackingFixture(scene.camera, pose, pointCount);
  scene.reference = addReferenceKeyFrame(scene.map, scene.fixture, scene.camera, 0.0);
  EXPECT_NE(scene.reference, nullptr);
  scene.current = observeFrame(scene.camera, pose, scene.fixture.points, 0);
  const utils::Mat4 worldToCamera = utils::se3Inverse(pose);
  scene.depths.reserve(scene.current.keyPoints.size());
  for (const features::KeyPoint& keyPoint : scene.current.keyPoints) {
    const Eigen::Vector2d pixel = keyPoint.pixel;
    double depth = 0.0;
    // 找到投影到这个像素的那个世界点，取它的相机系 z。
    for (const Eigen::Vector3d& point : scene.fixture.points) {
      const std::optional<Eigen::Vector2d> projected = projectPixel(scene.camera, pose, point);
      if (!projected.has_value()) {
        continue;
      }
      if ((*projected - pixel).norm() < 1e-6) {
        const Eigen::Vector3d inCamera =
            utils::rotationOf(worldToCamera) * point + utils::translationOf(worldToCamera);
        depth = inCamera.z();
        break;
      }
    }
    scene.depths.push_back(depth);
  }
}

/// 按「特征下标 → 深度」铺一张米制深度图；每个特征周围 3x3（含自己）都填同一值。
cv::Mat depthImageMatching(const DepthScene& scene, const std::vector<double>& depths) {
  const camera::CameraIntrinsics& intrinsics = scene.camera.intrinsics();
  cv::Mat depth = cv::Mat::zeros(intrinsics.height, intrinsics.width, CV_32F);
  for (std::size_t index = 0; index < scene.current.keyPoints.size(); ++index) {
    const Eigen::Vector2d& pixel = scene.current.keyPoints[index].pixel;
    const auto column = static_cast<int>(std::lround(pixel.x()));
    const auto row = static_cast<int>(std::lround(pixel.y()));
    for (int r = row - 1; r <= row + 1; ++r) {
      for (int c = column - 1; c <= column + 1; ++c) {
        if (r < 0 || c < 0 || r >= intrinsics.height || c >= intrinsics.width) {
          continue;
        }
        depth.at<float>(r, c) = static_cast<float>(depths[index]);
      }
    }
  }
  return depth;
}

TEST(TrackingDepthGate, 深度一致时对应全部保留) {
  DepthScene scene;
  buildDepthScene(scene, 40);
  ASSERT_GT(scene.current.keyPoints.size(), 10U);
  const cv::Mat depth = depthImageMatching(scene, scene.depths);

  tracking::TrackInput input = makeTrackInput(scene.current, 1.0, scene.fixture.referencePose,
                                              scene.reference, scene.camera);
  input.depthMeters = &depth;

  const tracking::TrackOutcome outcome = tracking::Tracker{lenientTrackerConfig()}.track(input);
  const std::optional<tracking::TrackResult> result = trackResultOf(outcome);
  ASSERT_TRUE(result.has_value()) << trackErrorText(outcome);
  EXPECT_EQ(result->rejectedByDepth, 0U);
  EXPECT_EQ(result->correspondenceCount, scene.current.keyPoints.size());
}

TEST(TrackingDepthGate, 深度不符的对应被逐条挡下) {
  DepthScene scene;
  buildDepthScene(scene, 40);
  ASSERT_GT(scene.current.keyPoints.size(), 10U);
  // 把一半特征的深度改成「远 0.5 m」：超过 3 cm + 3% 的容差。
  std::vector<double> corrupted = scene.depths;
  for (std::size_t index = 0; index < corrupted.size(); index += 2) {
    corrupted[index] += 0.5;
  }
  const cv::Mat depth = depthImageMatching(scene, corrupted);
  const std::size_t expectedRejected = (corrupted.size() + 1) / 2;

  tracking::TrackInput input = makeTrackInput(scene.current, 1.0, scene.fixture.referencePose,
                                              scene.reference, scene.camera);
  input.depthMeters = &depth;

  const tracking::TrackOutcome outcome = tracking::Tracker{lenientTrackerConfig()}.track(input);
  const std::optional<tracking::TrackResult> result = trackResultOf(outcome);
  ASSERT_TRUE(result.has_value()) << trackErrorText(outcome);
  EXPECT_EQ(result->rejectedByDepth, expectedRejected);
  EXPECT_EQ(result->correspondenceCount, corrupted.size() - expectedRejected);
}

TEST(TrackingDepthGate, 关闭深度门后同样的输入不再拒配) {
  DepthScene scene;
  buildDepthScene(scene, 40);
  ASSERT_GT(scene.current.keyPoints.size(), 10U);
  std::vector<double> corrupted = scene.depths;
  for (double& depth : corrupted) {
    depth += 0.5;
  }
  const cv::Mat depth = depthImageMatching(scene, corrupted);

  tracking::TrackerConfig config = lenientTrackerConfig();
  config.depthGateEnabled = false;
  tracking::TrackInput input = makeTrackInput(scene.current, 1.0, scene.fixture.referencePose,
                                              scene.reference, scene.camera);
  input.depthMeters = &depth;

  const tracking::TrackOutcome outcome = tracking::Tracker{config}.track(input);
  const std::optional<tracking::TrackResult> result = trackResultOf(outcome);
  ASSERT_TRUE(result.has_value()) << trackErrorText(outcome);
  EXPECT_EQ(result->rejectedByDepth, 0U);
  EXPECT_EQ(result->correspondenceCount, scene.current.keyPoints.size());
}

TEST(TrackingDepthGate, 没有深度图的输入行为不变) {
  DepthScene scene;
  buildDepthScene(scene, 40);
  ASSERT_GT(scene.current.keyPoints.size(), 10U);
  const tracking::TrackInput input =
      makeTrackInput(scene.current, 1.0, scene.fixture.referencePose, scene.reference, scene.camera);

  const tracking::TrackOutcome outcome = tracking::Tracker{lenientTrackerConfig()}.track(input);
  const std::optional<tracking::TrackResult> result = trackResultOf(outcome);
  ASSERT_TRUE(result.has_value()) << trackErrorText(outcome);
  EXPECT_EQ(result->rejectedByDepth, 0U);
  EXPECT_EQ(result->correspondenceCount, scene.current.keyPoints.size());
}

}  // namespace
}  // namespace sfc_slam::test
