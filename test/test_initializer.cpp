/**
 * @file test_initializer.cpp
 * @brief P6.1 RGB-D 初始化：反投影正确性与跳过策略。
 *
 * 验收对应关系：
 * - 「反投影出的地图点 3D 坐标与真值一致」→ ProjectsKnownDepthToExpectedWorldPositions
 *   用解析式 (u-cx)/fx*Z, (v-cy)/fy*Z, Z 独立算期望值，不复用生产代码那条路径。
 * - 「深度缺失区域的地图点被正确跳过」→ SkipsZeroDepthPixels / SkipsOutOfRangeDepth /
 *   SkipsPixelsOutsideImage，三类跳过分别计数。
 *
 * 相机用零畸变内参（synthetic_geometry.h），把「坐标算错」与「去畸变有偏差」分开；
 * 畸变路径由 test_camera.cpp 覆盖。失败路径见 test_initializer_errors.cpp。
 */

#include <gtest/gtest.h>

#include <Eigen/Core>

#include <cstddef>
#include <limits>
#include <optional>
#include <vector>

#include <opencv2/core.hpp>

#include "camera/camera.h"
#include "camera/pinhole_rgbd_camera.h"
#include "initializer_fixture.h"
#include "map/map.h"
#include "synthetic_geometry.h"
#include "tracking/initializer.h"

namespace sfc_slam::test {
namespace {

using tracking::InitializationInput;
using tracking::InitializationOutcome;
using tracking::InitializationResult;
using tracking::Initializer;

/// 造一个「一帧 + 指定位姿」的输入，省掉每个用例重复拼结构体。
InitializationInput makeInput(const InitializerRig& rig, double timestamp = 0.0) {
  return InitializationInput{timestamp, rig.depth, rig.features, rig.pose};
}

// ---------------------------------------------------------------------------
// 反投影正确性
// ---------------------------------------------------------------------------

TEST(Initializer, ProjectsKnownDepthToExpectedWorldPositions) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const auto& intrinsics = camera.intrinsics();
  const std::vector<Eigen::Vector2d> pixels{Eigen::Vector2d(320.0, 240.0),
                                            Eigen::Vector2d(200.0, 180.0),
                                            Eigen::Vector2d(420.0, 300.0)};
  const std::vector<double> depths{2.0, 1.5, 3.25};
  InitializerRig rig = makeInitializerRig(camera, pixels, depths);
  rig.pose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.4, -0.2, 1.7));

  map::Map map;
  const Initializer initializer(lenientInitializerConfig());
  const InitializationOutcome outcome = initializer.initialize(map, makeInput(rig, 10.0), camera);

  const std::optional<InitializationResult> result = initializationResultOf(outcome);
  ASSERT_TRUE(result.has_value()) << "初始化失败";
  ASSERT_EQ(result->mapPoints.size(), pixels.size());

  for (std::size_t index = 0; index < pixels.size(); ++index) {
    const Eigen::Vector3d expectedWorld =
        toWorld(rig.pose, expectedCameraPoint(intrinsics, pixels[index], depths[index]));
    EXPECT_LT((result->mapPoints[index]->position() - expectedWorld).norm(), 1e-9)
        << "第 " << index << " 个地图点坐标不符";
  }
}

TEST(Initializer, FirstFramePoseBecomesWorldOrigin) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const auto& intrinsics = camera.intrinsics();
  const std::vector<Eigen::Vector2d> pixels{Eigen::Vector2d(330.0, 250.0),
                                            Eigen::Vector2d(280.0, 220.0)};
  const std::vector<double> depths{2.5, 4.0};
  const InitializerRig rig = makeInitializerRig(camera, pixels, depths);

  map::Map map;
  const Initializer initializer(lenientInitializerConfig());
  const InitializationOutcome outcome = initializer.initialize(map, makeInput(rig), camera);

  const std::optional<InitializationResult> result = initializationResultOf(outcome);
  ASSERT_TRUE(result.has_value());
  ASSERT_EQ(result->mapPoints.size(), pixels.size());
  for (std::size_t index = 0; index < pixels.size(); ++index) {
    const Eigen::Vector3d expectedCamera =
        expectedCameraPoint(intrinsics, pixels[index], depths[index]);
    EXPECT_LT((result->mapPoints[index]->position() - expectedCamera).norm(), 1e-9);
    // TUM 深度是光轴 Z 而不是欧氏距离：z 分量必须正好等于深度值。
    EXPECT_NEAR(result->mapPoints[index]->position().z(), depths[index], 1e-9);
  }
}

TEST(Initializer, RotatedPoseKeepsDepthAlongOpticalAxis) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const std::vector<Eigen::Vector2d> pixels{Eigen::Vector2d(318.6, 255.3)};
  const std::vector<double> depths{3.0};
  InitializerRig rig = makeInitializerRig(camera, pixels, depths);
  rig.pose = makePose(0.3, -0.2, 0.9, Eigen::Vector3d(-1.2, 0.6, 2.4));

  map::Map map;
  const Initializer initializer(lenientInitializerConfig());
  const InitializationOutcome outcome = initializer.initialize(map, makeInput(rig), camera);

  const std::optional<InitializationResult> result = initializationResultOf(outcome);
  ASSERT_TRUE(result.has_value());
  ASSERT_EQ(result->mapPoints.size(), std::size_t{1});

  // 主点上的特征射线就是光轴：世界坐标必须落在光轴上 3 米处。
  const Eigen::Vector3d expected =
      toWorld(rig.pose, Eigen::Vector3d(0.0, 0.0, 3.0));
  EXPECT_LT((result->mapPoints[0]->position() - expected).norm(), 1e-9);
  // 到相机中心的距离就是 3 米（主点上 Z 与欧氏距离重合）。
  EXPECT_NEAR((result->mapPoints[0]->position() - utils::translationOf(rig.pose)).norm(), 3.0,
              1e-9);
}

TEST(Initializer, KeyFrameObservesEveryCreatedMapPoint) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const std::vector<Eigen::Vector2d> pixels = centeredPixels(6);
  const std::vector<double> depths(pixels.size(), 2.0);
  const InitializerRig rig = makeInitializerRig(camera, pixels, depths);

  map::Map map;
  const Initializer initializer(lenientInitializerConfig());
  const InitializationOutcome outcome = initializer.initialize(map, makeInput(rig, 3.5), camera);

  const std::optional<InitializationResult> result = initializationResultOf(outcome);
  ASSERT_TRUE(result.has_value());
  ASSERT_NE(result->keyFrame, nullptr);
  EXPECT_DOUBLE_EQ(result->keyFrame->timestamp(), 3.5);
  EXPECT_EQ(result->keyFrame->observationCount(), result->mapPoints.size());
  EXPECT_EQ(map.keyFrameCount(), std::size_t{1});
  EXPECT_EQ(map.mapPointCount(), result->mapPoints.size());

  // 观测里的特征索引必须指回原始特征，否则后续 PnP 会拿错点。
  for (std::size_t index = 0; index < result->mapPoints.size(); ++index) {
    const std::optional<std::size_t> featureIndex =
        result->keyFrame->featureIndexOf(result->mapPoints[index]);
    ASSERT_TRUE(featureIndex.has_value());
    EXPECT_EQ(*featureIndex, index);
  }
}

TEST(Initializer, CreationOrderFollowsFeatureIndex) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const std::vector<Eigen::Vector2d> pixels = centeredPixels(5);
  // 深度各不相同，若创建顺序被打乱，坐标顺序也会跟着乱 —— 用坐标反查顺序。
  std::vector<double> depths;
  for (std::size_t index = 0; index < pixels.size(); ++index) {
    depths.push_back(1.0 + 0.5 * static_cast<double>(index));
  }
  const InitializerRig rig = makeInitializerRig(camera, pixels, depths);

  map::Map map;
  const Initializer initializer(lenientInitializerConfig());
  const InitializationOutcome outcome = initializer.initialize(map, makeInput(rig), camera);

  const std::optional<InitializationResult> result = initializationResultOf(outcome);
  ASSERT_TRUE(result.has_value());
  ASSERT_EQ(result->mapPoints.size(), pixels.size());
  for (std::size_t index = 0; index < pixels.size(); ++index) {
    EXPECT_NEAR(result->mapPoints[index]->position().z(), depths[index], 1e-9)
        << "第 " << index << " 个地图点的深度顺序不对";
  }
}

// ---------------------------------------------------------------------------
// 跳过策略：三类跳过必须分类计数，不能静默丢弃
// ---------------------------------------------------------------------------

TEST(Initializer, SkipsZeroDepthPixels) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const std::vector<Eigen::Vector2d> pixels{Eigen::Vector2d(300.0, 240.0),
                                            Eigen::Vector2d(310.0, 245.0)};
  const std::vector<double> depths{0.0, 2.0};
  const InitializerRig rig = makeInitializerRig(camera, pixels, depths);

  map::Map map;
  const Initializer initializer(lenientInitializerConfig());
  const InitializationOutcome outcome = initializer.initialize(map, makeInput(rig), camera);

  const std::optional<InitializationResult> result = initializationResultOf(outcome);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->mapPoints.size(), std::size_t{1});
  EXPECT_EQ(result->skippedZeroDepth, std::size_t{1});
  EXPECT_EQ(result->skippedOutOfRangeDepth, std::size_t{0});
  EXPECT_EQ(result->skippedOutsideImage, std::size_t{0});
  EXPECT_EQ(map.mapPointCount(), std::size_t{1});
}

TEST(Initializer, SkipsOutOfRangeDepth) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const std::vector<Eigen::Vector2d> pixels{Eigen::Vector2d(300.0, 240.0),
                                            Eigen::Vector2d(320.0, 260.0),
                                            Eigen::Vector2d(340.0, 280.0)};
  // 0.05 太近、50 太远，2.0 合法（默认 depthMin=0.1 / depthMax=10）。
  const std::vector<double> depths{0.05, 2.0, 50.0};
  const InitializerRig rig = makeInitializerRig(camera, pixels, depths);

  map::Map map;
  const Initializer initializer(lenientInitializerConfig());
  const InitializationOutcome outcome = initializer.initialize(map, makeInput(rig), camera);

  const std::optional<InitializationResult> result = initializationResultOf(outcome);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->mapPoints.size(), std::size_t{1});
  EXPECT_EQ(result->skippedOutOfRangeDepth, std::size_t{2});
  EXPECT_EQ(result->skippedZeroDepth, std::size_t{0});
}

TEST(Initializer, KeepsDepthRangeBoundaries) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const std::vector<Eigen::Vector2d> pixels{Eigen::Vector2d(300.0, 240.0),
                                            Eigen::Vector2d(330.0, 260.0),
                                            Eigen::Vector2d(360.0, 280.0)};
  // 闭区间：正好等于 depthMin / depthMax 都要保留。
  const std::vector<double> depths{0.1, 2.0, 10.0};
  const InitializerRig rig = makeInitializerRig(camera, pixels, depths);

  map::Map map;
  const Initializer initializer(lenientInitializerConfig());
  const InitializationOutcome outcome = initializer.initialize(map, makeInput(rig), camera);

  const std::optional<InitializationResult> result = initializationResultOf(outcome);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->mapPoints.size(), std::size_t{3});
  EXPECT_EQ(result->skippedOutOfRangeDepth, std::size_t{0});
}

TEST(Initializer, SkipsPixelsOutsideImage) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const std::vector<Eigen::Vector2d> pixels{Eigen::Vector2d(-5.0, 240.0),
                                            Eigen::Vector2d(300.0, 240.0),
                                            Eigen::Vector2d(700.0, 240.0)};
  const std::vector<double> depths{2.0, 2.0, 2.0};
  const InitializerRig rig = makeInitializerRig(camera, pixels, depths);

  map::Map map;
  const Initializer initializer(lenientInitializerConfig());
  const InitializationOutcome outcome = initializer.initialize(map, makeInput(rig), camera);

  const std::optional<InitializationResult> result = initializationResultOf(outcome);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->mapPoints.size(), std::size_t{1});
  EXPECT_EQ(result->skippedOutsideImage, std::size_t{2});
}

TEST(Initializer, SkipsPixelsWithNonFiniteCoordinates) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const std::vector<Eigen::Vector2d> pixels{Eigen::Vector2d(300.0, 240.0),
                                            Eigen::Vector2d(320.0, 260.0)};
  const std::vector<double> depths{2.0, 2.0};
  InitializerRig rig = makeInitializerRig(camera, pixels, depths);
  rig.features.keyPoints[1].pixel =
      Eigen::Vector2d(std::numeric_limits<double>::quiet_NaN(), 260.0);

  map::Map map;
  const Initializer initializer(lenientInitializerConfig());
  const InitializationOutcome outcome = initializer.initialize(map, makeInput(rig), camera);

  const std::optional<InitializationResult> result = initializationResultOf(outcome);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->mapPoints.size(), std::size_t{1});
  EXPECT_EQ(result->skippedOutsideImage, std::size_t{1});
}

}  // namespace
}  // namespace sfc_slam::test
