/**
 * @file test_initializer_errors.cpp
 * @brief P6.1 RGB-D 初始化：失败路径与配置校验。
 *
 * 这里的核心不变量是「失败时地图必须保持不变」。初始化一旦先建了关键帧
 * 再发现点数不足，地图就处于半成品状态：上层既不能重试（会重复建帧）
 * 也不能继续（跟踪必然凑不够内点），只能整图丢弃重来。
 * 因此实现先空跑统计、够数才写地图，本文件把这条钉成断言。
 */

#include <gtest/gtest.h>

#include <Eigen/Core>

#include <cstddef>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "camera/pinhole_rgbd_camera.h"
#include "initializer_fixture.h"
#include "map/map.h"
#include "synthetic_geometry.h"
#include "tracking/initializer.h"

namespace sfc_slam::test {
namespace {

using tracking::InitializationError;
using tracking::InitializationErrorCode;
using tracking::InitializationInput;
using tracking::InitializationOutcome;
using tracking::Initializer;

InitializationInput makeInput(const InitializerRig& rig, double timestamp = 0.0) {
  return InitializationInput{timestamp, rig.depth, rig.features, rig.pose};
}

/// 断言「失败且地图未被动过」，并返回错误以便继续检查分类与文案。
InitializationError expectCleanFailure(const InitializationOutcome& outcome,
                                       const map::Map& map,
                                       InitializationErrorCode expectedCode) {
  const std::optional<InitializationError> error = initializationErrorOf(outcome);
  EXPECT_TRUE(error.has_value()) << "本应失败却成功了";
  if (!error.has_value()) {
    return InitializationError{InitializationErrorCode::kInvalidInput, "未失败"};
  }
  EXPECT_EQ(error->code, expectedCode) << "错误分类不符：" << error->describe();
  EXPECT_TRUE(map.empty()) << "失败后地图不应有任何关键帧或地图点";
  EXPECT_EQ(map.keyFrameCount(), std::size_t{0});
  EXPECT_EQ(map.mapPointCount(), std::size_t{0});
  return *error;
}

// ---------------------------------------------------------------------------
// 点数不足
// ---------------------------------------------------------------------------

TEST(InitializerErrors, FailsWithoutTouchingMapWhenTooFewValidPoints) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const std::vector<Eigen::Vector2d> pixels{Eigen::Vector2d(300.0, 240.0),
                                            Eigen::Vector2d(320.0, 260.0)};
  const std::vector<double> depths{2.0, 0.0};
  const InitializerRig rig = makeInitializerRig(camera, pixels, depths);

  tracking::InitializerConfig config;
  config.minMapPoints = 5;
  map::Map map;
  const Initializer initializer(config);
  const InitializationOutcome outcome = initializer.initialize(map, makeInput(rig), camera);

  const InitializationError error =
      expectCleanFailure(outcome, map, InitializationErrorCode::kTooFewMapPoints);
  EXPECT_NE(error.describe().find("低于下限"), std::string::npos) << error.describe();
  EXPECT_NE(error.describe().find("5"), std::string::npos) << "错误里要带上下限值";
}

TEST(InitializerErrors, AllZeroDepthFails) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const std::vector<Eigen::Vector2d> pixels = centeredPixels(10);
  const std::vector<double> depths(pixels.size(), 0.0);
  const InitializerRig rig = makeInitializerRig(camera, pixels, depths);

  map::Map map;
  const Initializer initializer(lenientInitializerConfig());
  const InitializationOutcome outcome = initializer.initialize(map, makeInput(rig), camera);

  expectCleanFailure(outcome, map, InitializationErrorCode::kTooFewMapPoints);
}

// ---------------------------------------------------------------------------
// 输入非法
// ---------------------------------------------------------------------------

TEST(InitializerErrors, RejectsEmptyFeatures) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const InitializerRig rig = makeInitializerRig(camera, {}, {});

  map::Map map;
  const Initializer initializer(lenientInitializerConfig());
  const InitializationOutcome outcome = initializer.initialize(map, makeInput(rig), camera);

  const InitializationError error =
      expectCleanFailure(outcome, map, InitializationErrorCode::kInvalidInput);
  EXPECT_NE(error.describe().find("特征"), std::string::npos) << error.describe();
}

TEST(InitializerErrors, RejectsDescriptorRowMismatch) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const std::vector<Eigen::Vector2d> pixels = centeredPixels(3);
  InitializerRig rig =
      makeInitializerRig(camera, pixels, std::vector<double>(pixels.size(), 2.0));
  // 描述子行数与关键点数不一致：这种不一致会让后续匹配按下标错位。
  rig.features.descriptors = cv::Mat(2, 32, CV_8U, cv::Scalar(0));

  map::Map map;
  const Initializer initializer(lenientInitializerConfig());
  const InitializationOutcome outcome = initializer.initialize(map, makeInput(rig), camera);

  expectCleanFailure(outcome, map, InitializationErrorCode::kInvalidInput);
}

TEST(InitializerErrors, RejectsEmptyDepth) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const std::vector<Eigen::Vector2d> pixels = centeredPixels(3);
  InitializerRig rig =
      makeInitializerRig(camera, pixels, std::vector<double>(pixels.size(), 2.0));
  rig.depth = cv::Mat();

  map::Map map;
  const Initializer initializer(lenientInitializerConfig());
  const InitializationOutcome outcome = initializer.initialize(map, makeInput(rig), camera);

  const InitializationError error =
      expectCleanFailure(outcome, map, InitializationErrorCode::kInvalidInput);
  EXPECT_NE(error.describe().find("深度图"), std::string::npos) << error.describe();
}

TEST(InitializerErrors, RejectsNonFloatDepth) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const std::vector<Eigen::Vector2d> pixels = centeredPixels(3);
  InitializerRig rig =
      makeInitializerRig(camera, pixels, std::vector<double>(pixels.size(), 2.0));
  // 上游忘了 convertDepthToMeters，把 16 位原始深度直接塞进来。
  rig.depth.convertTo(rig.depth, CV_16U, 5000.0);

  map::Map map;
  const Initializer initializer(lenientInitializerConfig());
  const InitializationOutcome outcome = initializer.initialize(map, makeInput(rig), camera);

  const InitializationError error =
      expectCleanFailure(outcome, map, InitializationErrorCode::kInvalidInput);
  // 错误文本要直接指出该先调哪个函数，否则使用者只会看到「类型不对」而不知怎么修。
  EXPECT_NE(error.describe().find("CV_32FC1"), std::string::npos) << error.describe();
  EXPECT_NE(error.describe().find("convertDepthToMeters"), std::string::npos)
      << error.describe();
}

TEST(InitializerErrors, RejectsDepthSizeMismatch) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const std::vector<Eigen::Vector2d> pixels{Eigen::Vector2d(10.0, 10.0)};
  InitializerRig rig = makeInitializerRig(camera, pixels, std::vector<double>{2.0});
  rig.depth = cv::Mat::zeros(100, 100, CV_32FC1);

  map::Map map;
  const Initializer initializer(lenientInitializerConfig());
  const InitializationOutcome outcome = initializer.initialize(map, makeInput(rig), camera);

  expectCleanFailure(outcome, map, InitializationErrorCode::kDepthSizeMismatch);
}

TEST(InitializerErrors, RejectsNonRigidPose) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const std::vector<Eigen::Vector2d> pixels = centeredPixels(3);
  InitializerRig rig =
      makeInitializerRig(camera, pixels, std::vector<double>(pixels.size(), 2.0));
  utils::Mat4 scaled = utils::identityTransform();
  scaled.topLeftCorner<3, 3>() *= 2.0;
  rig.pose = scaled;

  map::Map map;
  const Initializer initializer(lenientInitializerConfig());
  const InitializationOutcome outcome = initializer.initialize(map, makeInput(rig), camera);

  const InitializationError error =
      expectCleanFailure(outcome, map, InitializationErrorCode::kInvalidInput);
  EXPECT_EQ(error.describe(), "初始化失败：位姿不是刚体变换");
}

// ---------------------------------------------------------------------------
// 配置校验：这些是编程错误，构造时立刻抛，不等到跑数据
// ---------------------------------------------------------------------------

TEST(InitializerErrors, RejectsInvertedDepthRange) {
  tracking::InitializerConfig config;
  config.depthMin = 5.0;
  config.depthMax = 1.0;
  EXPECT_THROW(Initializer{config}, std::invalid_argument);
}

TEST(InitializerErrors, RejectsZeroMinMapPoints) {
  tracking::InitializerConfig config;
  config.minMapPoints = 0;
  EXPECT_THROW(Initializer{config}, std::invalid_argument);
}

TEST(InitializerErrors, RejectsNegativeDepthMin) {
  tracking::InitializerConfig config;
  config.depthMin = -0.5;
  EXPECT_THROW(Initializer{config}, std::invalid_argument);
}

TEST(InitializerErrors, AcceptsDefaultConfig) {
  const Initializer initializer;
  EXPECT_DOUBLE_EQ(initializer.config().depthMin, 0.1);
  EXPECT_DOUBLE_EQ(initializer.config().depthMax, 10.0);
  EXPECT_EQ(initializer.config().minMapPoints, std::size_t{100});
}

}  // namespace
}  // namespace sfc_slam::test
