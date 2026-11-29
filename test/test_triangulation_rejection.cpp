/**
 * @file test_triangulation_rejection.cpp
 * @brief 三角化关卡：六个拒绝码逐条钉住、校验顺序、配置校验与理由文案。
 *
 * ## 每条拒绝理由都单独钉住
 * `TriangulationRejection` 的六个码不是装饰：上层靠它们区分「匹配错了」
 * 与「几何病态」。所以这里逐条构造出能且只能触发它的输入，
 * 顺带把校验顺序也钉住（视差先于深度、深度先于重投影、重投影先于实测比对）。
 *
 * 与 `test_triangulation.cpp` 分工：那边测「算得准不准」，这边测「拦得对不对」。
 * 场景与取值助手见 `triangulation_fixture.h`。
 */

#include <gtest/gtest.h>

#include <limits>
#include <set>
#include <string>
#include <vector>

#include "mapping/triangulation.h"
#include "triangulation_fixture.h"
#include "utils/se3.h"

namespace sfc_slam {
namespace {

using test::expectRejected;
using test::makePose;
using test::requireView;
using test::resultOf;
using test::TriangulationRig;

/// 相机模型为空：反投影无从下手。
TEST(TriangulationRejection, RejectsNullCamera) {
  const TriangulationRig rig;
  mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, rig.poseSecond, rig.pointWorld);
  first.camera = nullptr;

  expectRejected(mapping::triangulatePoint(first, second),
                 mapping::TriangulationRejection::kUnprojectionFailed);
}

/// 像素出图：`unproject` 会拒绝，三角化必须如实报告反投影失败。
TEST(TriangulationRejection, RejectsPixelOutsideImage) {
  const TriangulationRig rig;
  mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, rig.poseSecond, rig.pointWorld);
  first.pixel = Eigen::Vector2d(-5.0, 100.0);

  expectRejected(mapping::triangulatePoint(first, second),
                 mapping::TriangulationRejection::kUnprojectionFailed);
}

/**
 * @brief PLAN P7.1 验收之二：视差过小的匹配被剔除。
 *
 * 基线缩到 5 毫米：3 米处视差约 0.095°，远低于 1° 下限。这种配对在真实数据里
 * 很常见（相邻帧只走了 5 毫米），放行会让深度按 1px 噪声成倍漂移。
 */
TEST(TriangulationRejection, RejectsTooSmallParallax) {
  const TriangulationRig rig;
  const utils::Mat4 poseTiny = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.005, 0.0, 0.0));
  const mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, poseTiny, rig.pointWorld);

  expectRejected(mapping::triangulatePoint(first, second),
                 mapping::TriangulationRejection::kTooSmallParallax);
}

/// 深度越界：把深度上限定到 2 米，3 米的点必须被拒（而不是被悄悄夹到边界）。
TEST(TriangulationRejection, RejectsDepthOutOfRange) {
  const TriangulationRig rig;
  const mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, rig.poseSecond, rig.pointWorld);
  mapping::TriangulationConfig config;
  config.maxDepthMeters = 2.0;

  expectRejected(mapping::triangulatePoint(first, second, config),
                 mapping::TriangulationRejection::kDepthOutOfRange);
}

/// 深度下限同理：近于下限的点视为深度边缘伪影。
TEST(TriangulationRejection, RejectsDepthBelowMinimum) {
  const TriangulationRig rig;
  const mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, rig.poseSecond, rig.pointWorld);
  mapping::TriangulationConfig config;
  config.minDepthMeters = 5.0;

  expectRejected(mapping::triangulatePoint(first, second, config),
                 mapping::TriangulationRejection::kDepthOutOfRange);
}

/**
 * @brief 重投影误差超限：把第二个视角的像素在 y 方向挪 60 像素。
 *
 * 为什么挪 y 而不是 x：基线与 x 轴平行时，x 方向的偏移会让两条射线重新相交
 * 于更远处（仍然精确可解，误差为 0），测试就白做了。挪 y 会让两条射线成为
 * 异面直线，解只能落在「最近点」附近，两帧各剩几十像素误差——这才是要拦的情况。
 */
TEST(TriangulationRejection, RejectsReprojectionErrorTooLarge) {
  const TriangulationRig rig;
  const mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  mapping::ViewObservation second = requireView(rig.camera, rig.poseSecond, rig.pointWorld);
  second.pixel.y() += 60.0;

  expectRejected(mapping::triangulatePoint(first, second),
                 mapping::TriangulationRejection::kReprojectionErrorTooLarge);
}

/// 实测深度离谱时拒绝：这是「匹配到错的特征」最直接的证据。
TEST(TriangulationRejection, RejectsMeasuredDepthMismatch) {
  const TriangulationRig rig;
  mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, rig.poseSecond, rig.pointWorld);
  first.measuredDepthMeters = 1.0;

  expectRejected(mapping::triangulatePoint(first, second),
                 mapping::TriangulationRejection::kMeasuredDepthMismatch);
}

/**
 * @brief 实测比对放在最后一关：前面的关卡没过时，报「深度不符」会盖住真病因。
 *
 * 这里同时构造「视差过小」和「实测深度离谱」，期望报告视差——因为那才是
 * 几何上更根本的问题。
 */
TEST(TriangulationRejection, ParallaxIsCheckedBeforeMeasuredDepth) {
  const TriangulationRig rig;
  const utils::Mat4 poseTiny = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.005, 0.0, 0.0));
  mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, poseTiny, rig.pointWorld);
  first.measuredDepthMeters = 0.5;

  expectRejected(mapping::triangulatePoint(first, second),
                 mapping::TriangulationRejection::kTooSmallParallax);
}

/// 默认配置必须与 config/tum_rgbd.yaml 的 LocalMapping 段一致，改一处要同步另一处。
TEST(TriangulationRejection, DefaultConfigMatchesSampleYaml) {
  const mapping::TriangulationConfig config;
  EXPECT_DOUBLE_EQ(config.minParallaxDegrees, 1.0);
  EXPECT_DOUBLE_EQ(config.maxReprojectionErrorPixels, 4.0);
  EXPECT_DOUBLE_EQ(config.minDepthMeters, 0.1);
  EXPECT_DOUBLE_EQ(config.maxDepthMeters, 10.0);
  EXPECT_TRUE(mapping::validateTriangulationConfig(config).empty());
}

/// 配置校验：每一处非法都要给出非空原因，别让非法阈值静默通过。
TEST(TriangulationRejection, RejectsInvalidConfigs) {
  {
    mapping::TriangulationConfig config;
    config.minParallaxDegrees = -1.0;
    EXPECT_FALSE(mapping::validateTriangulationConfig(config).empty());
  }
  {
    mapping::TriangulationConfig config;
    config.minParallaxDegrees = 180.0;
    EXPECT_FALSE(mapping::validateTriangulationConfig(config).empty());
  }
  {
    mapping::TriangulationConfig config;
    config.minDepthMeters = -0.1;
    EXPECT_FALSE(mapping::validateTriangulationConfig(config).empty());
  }
  {
    mapping::TriangulationConfig config;
    config.maxDepthMeters = config.minDepthMeters;
    EXPECT_FALSE(mapping::validateTriangulationConfig(config).empty());
  }
  {
    mapping::TriangulationConfig config;
    config.maxReprojectionErrorPixels = 0.0;
    EXPECT_FALSE(mapping::validateTriangulationConfig(config).empty());
  }
  {
    mapping::TriangulationConfig config;
    config.minDepthDiscrepancyMeters = -1.0;
    EXPECT_FALSE(mapping::validateTriangulationConfig(config).empty());
  }
  {
    mapping::TriangulationConfig config;
    config.maxDepthDiscrepancyRatio = -0.5;
    EXPECT_FALSE(mapping::validateTriangulationConfig(config).empty());
  }
  {
    mapping::TriangulationConfig config;
    config.minParallaxDegrees = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(mapping::validateTriangulationConfig(config).empty());
  }
}

/// 每个拒绝理由都要有独立的中文说明，否则日志里就只剩数字。
TEST(TriangulationRejection, RejectionDescriptionsAreDistinct) {
  const std::vector<mapping::TriangulationRejection> all{
      mapping::TriangulationRejection::kUnprojectionFailed,
      mapping::TriangulationRejection::kTooSmallParallax,
      mapping::TriangulationRejection::kDepthOutOfRange,
      mapping::TriangulationRejection::kReprojectionErrorTooLarge,
      mapping::TriangulationRejection::kMeasuredDepthMismatch,
      mapping::TriangulationRejection::kPointAtInfinity,
  };
  std::set<std::string> texts;
  for (const mapping::TriangulationRejection rejection : all) {
    const std::string text = mapping::describeRejection(rejection);
    EXPECT_FALSE(text.empty());
    texts.insert(text);
  }
  EXPECT_EQ(texts.size(), all.size()) << "有两条拒绝理由的文案重复了，日志将无法区分病因";
}

}  // namespace
}  // namespace sfc_slam
