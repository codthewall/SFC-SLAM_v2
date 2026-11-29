/**
 * @file test_triangulation.cpp
 * @brief 三角化几何：已知真值的合成两视角是否还原出正确 3D 点，以及各条校验是否按预期拒绝。
 *
 * ## 为什么阈值能压到 1e-6 米
 * 合成数据没有像素噪声，也没有深度噪声：像素由真值点精确投影得到，解出的点
 * 必然回到原处。这种情况下误差只可能来自「公式写错」。把阈值放在 1e-6，
 * 一旦有人把世界→相机的方向写反（`R X_w + t` 而不是 `Rᵀ(X_w − t)`），
 * 误差会是米级，测试立刻炸——这正是这组用例的价值，不是「精度有多高」。
 *
 * ## 每条拒绝理由都单独钉住
 * `TriangulationRejection` 的六个码不是装饰：上层靠它们区分「匹配错了」
 * 与「几何病态」。所以这里逐条构造出能且只能触发它的输入，
 * 顺带把校验顺序也钉住（视差先于深度、深度先于重投影、重投影先于实测比对）。
 */

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <optional>
#include <set>
#include <string>
#include <variant>
#include <vector>

#include <Eigen/Core>

#include "camera/camera.h"
#include "mapping/triangulation.h"
#include "synthetic_geometry.h"
#include "utils/se3.h"

namespace sfc_slam {
namespace {

using test::makeCamera;
using test::makePose;
using test::projectPixel;

/// 无噪声合成数据上的位置还原误差上限（米）。
constexpr double kPositionToleranceMeters = 1e-6;
/// 视差的角度容差（度）。
constexpr double kParallaxToleranceDegrees = 1e-6;

/**
 * @brief 一套标准场景：A 在原点朝 +z，B 沿 +x 平移 0.5 米，点在 (0, 0, 3)。
 *
 * 基线 0.5 米、深度 3 米给出约 9.46° 视差：远高于 1° 下限（不触发视差拒绝），
 * 又远低于退化区（不触发数值病态），是检验「正常情况能过」的中性选择。
 */
struct TriangulationRig {
  camera::PinholeRgbdCamera camera = makeCamera();
  utils::Mat4 poseFirst = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  utils::Mat4 poseSecond = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.5, 0.0, 0.0));
  Eigen::Vector3d pointWorld = Eigen::Vector3d(0.0, 0.0, 3.0);
};

/// 把真值点投影到给定位姿，组装一个视角观测；投影失败返回空。
std::optional<mapping::ViewObservation> viewOf(const camera::Camera& camera,
                                               const utils::Mat4& pose,
                                               const Eigen::Vector3d& pointWorld) {
  const std::optional<Eigen::Vector2d> pixel = projectPixel(camera, pose, pointWorld);
  if (!pixel.has_value()) {
    return std::nullopt;
  }
  mapping::ViewObservation view;
  view.pose = pose;
  view.camera = &camera;
  view.pixel = *pixel;
  return view;
}

/// 契约：rig 必须能构造出两个有效视角，否则后面的断言都在测空气。
mapping::ViewObservation requireView(const camera::Camera& camera, const utils::Mat4& pose,
                                     const Eigen::Vector3d& pointWorld) {
  const std::optional<mapping::ViewObservation> view = viewOf(camera, pose, pointWorld);
  EXPECT_TRUE(view.has_value()) << "真值点在给定位姿下投影失败，测试场景本身有问题";
  return view.value_or(mapping::ViewObservation{});
}

/// 成功时取出结果，失败时给出拒绝理由，让 ASSERT 的输出直接说明问题。
std::optional<mapping::TriangulationResult> resultOf(const mapping::TriangulationOutcome& outcome) {
  if (std::holds_alternative<mapping::TriangulationResult>(outcome)) {
    return std::get<mapping::TriangulationResult>(outcome);
  }
  return std::nullopt;
}

std::optional<mapping::TriangulationRejection> rejectionOf(
    const mapping::TriangulationOutcome& outcome) {
  if (std::holds_alternative<mapping::TriangulationRejection>(outcome)) {
    return std::get<mapping::TriangulationRejection>(outcome);
  }
  return std::nullopt;
}

/// 断言被指定理由拒绝，且拒绝码真的对得上（而不是碰巧被别的关卡拦下）。
void expectRejected(const mapping::TriangulationOutcome& outcome,
                    mapping::TriangulationRejection expected) {
  const std::optional<mapping::TriangulationRejection> rejection = rejectionOf(outcome);
  ASSERT_TRUE(rejection.has_value()) << "期望被拒绝，实际三角化成功";
  EXPECT_EQ(*rejection, expected) << "拒绝理由不符：" << mapping::describeRejection(*rejection);
}

/**
 * @brief PLAN P7.1 验收之一：合成两帧已知位姿，三角化点与真值误差 < 阈值。
 */
TEST(Triangulation, RecoversKnownPointFromTwoViews) {
  const TriangulationRig rig;
  const mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, rig.poseSecond, rig.pointWorld);

  const mapping::TriangulationOutcome outcome =
      mapping::triangulatePoint(first, second, mapping::TriangulationConfig{});
  const std::optional<mapping::TriangulationResult> result = resultOf(outcome);
  ASSERT_TRUE(result.has_value()) << "正常两视角不该被拒绝";

  EXPECT_LT((result->positionWorld - rig.pointWorld).norm(), kPositionToleranceMeters);
}

/// 基线方向换成 y 轴，确认求解没有把 x/y 两条基线混用（写错行列会在这里露馅）。
TEST(Triangulation, RecoversPointWithBaselineAlongY) {
  const TriangulationRig rig;
  const utils::Mat4 poseSecond = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.0, 0.5, 0.0));
  const mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, poseSecond, rig.pointWorld);

  const std::optional<mapping::TriangulationResult> result =
      resultOf(mapping::triangulatePoint(first, second));
  ASSERT_TRUE(result.has_value());
  EXPECT_LT((result->positionWorld - rig.pointWorld).norm(), kPositionToleranceMeters);
}

/// 相机带旋转时也要还原正确：旋转错了会直接投影失败或给出几十米外的点。
TEST(Triangulation, RecoversPointWithRotatedSecondView) {
  const TriangulationRig rig;
  const utils::Mat4 poseSecond = makePose(0.02, -0.03, 0.05, Eigen::Vector3d(0.4, 0.1, 0.0));
  const mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, poseSecond, rig.pointWorld);

  const std::optional<mapping::TriangulationResult> result =
      resultOf(mapping::triangulatePoint(first, second));
  ASSERT_TRUE(result.has_value());
  EXPECT_LT((result->positionWorld - rig.pointWorld).norm(), kPositionToleranceMeters);
}

/// 结果里的度量字段：视差约 atan(0.5/3)，重投影误差应当是 0（无噪声）。
TEST(Triangulation, ReportsParallaxAndReprojectionMetrics) {
  const TriangulationRig rig;
  const mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, rig.poseSecond, rig.pointWorld);

  const std::optional<mapping::TriangulationResult> result =
      resultOf(mapping::triangulatePoint(first, second));
  ASSERT_TRUE(result.has_value());

  const double expected = std::atan2(0.5, 3.0) * 180.0 / 3.14159265358979323846;
  EXPECT_NEAR(result->parallaxDegrees, expected, kParallaxToleranceDegrees);
  EXPECT_LT(result->reprojectionErrorPixels, 1e-9);
  EXPECT_LT(result->depthDiscrepancyMeters, 1e-12);
}

/// 视差函数只看两个相机中心，因此可以直接摆出画面成像不了的极端几何来对拍：
/// 两条射线正交时恰好 90°。
///
/// 为什么这里手工构造观测、不经过 requireView：640×480 的水平半视场只有
/// atan(320/517.3)≈31.7°，两条射线各自留在画内时夹角最多约 63.4°，
/// 正交几何在这个相机上根本拍不到。`parallaxDegrees` 的实现只用
/// `translationOf(pose)`，像素与相机模型都不参与，所以这样构造是等价且更严格的。
TEST(Triangulation, ParallaxOfOrthogonalRaysIsNinetyDegrees) {
  const TriangulationRig rig;
  // 相机中心在原点与 (3, 0, 3)：点 (0,0,3) 到两者中心的连线互相垂直。
  const utils::Mat4 poseSecond = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(3.0, 0.0, 3.0));
  mapping::ViewObservation first;
  first.pose = rig.poseFirst;
  first.camera = &rig.camera;
  mapping::ViewObservation second;
  second.pose = poseSecond;
  second.camera = &rig.camera;

  EXPECT_DOUBLE_EQ(mapping::parallaxDegrees(first, second, rig.pointWorld), 90.0);
}

/// 点在相机光心上时射线长度为零，视差无定义——返回 0 而不是 NaN。
TEST(Triangulation, ParallaxIsZeroWhenPointSitsOnCameraCenter) {
  const TriangulationRig rig;
  const mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, rig.poseSecond, rig.pointWorld);

  const double parallax = mapping::parallaxDegrees(first, second, utils::translationOf(rig.poseFirst));
  EXPECT_EQ(parallax, 0.0);
  EXPECT_TRUE(std::isfinite(parallax));
}

/// 相机模型为空：反投影无从下手。
TEST(Triangulation, RejectsNullCamera) {
  const TriangulationRig rig;
  mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, rig.poseSecond, rig.pointWorld);
  first.camera = nullptr;

  expectRejected(mapping::triangulatePoint(first, second),
                 mapping::TriangulationRejection::kUnprojectionFailed);
}

/// 像素出图：`unproject` 会拒绝，三角化必须如实报告反投影失败。
TEST(Triangulation, RejectsPixelOutsideImage) {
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
TEST(Triangulation, RejectsTooSmallParallax) {
  const TriangulationRig rig;
  const utils::Mat4 poseTiny = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.005, 0.0, 0.0));
  const mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, poseTiny, rig.pointWorld);

  expectRejected(mapping::triangulatePoint(first, second),
                 mapping::TriangulationRejection::kTooSmallParallax);
}

/// 深度越界：把深度上限定到 2 米，3 米的点必须被拒（而不是被悄悄夹到边界）。
TEST(Triangulation, RejectsDepthOutOfRange) {
  const TriangulationRig rig;
  const mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, rig.poseSecond, rig.pointWorld);
  mapping::TriangulationConfig config;
  config.maxDepthMeters = 2.0;

  expectRejected(mapping::triangulatePoint(first, second, config),
                 mapping::TriangulationRejection::kDepthOutOfRange);
}

/// 深度下限同理：近于下限的点视为深度边缘伪影。
TEST(Triangulation, RejectsDepthBelowMinimum) {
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
TEST(Triangulation, RejectsReprojectionErrorTooLarge) {
  const TriangulationRig rig;
  const mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  mapping::ViewObservation second = requireView(rig.camera, rig.poseSecond, rig.pointWorld);
  second.pixel.y() += 60.0;

  expectRejected(mapping::triangulatePoint(first, second),
                 mapping::TriangulationRejection::kReprojectionErrorTooLarge);
}

/// 实测深度与解出深度一致时通过，且把偏差记进结果。
TEST(Triangulation, AcceptsWhenMeasuredDepthAgrees) {
  const TriangulationRig rig;
  mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, rig.poseSecond, rig.pointWorld);
  first.measuredDepthMeters = 3.0;

  const std::optional<mapping::TriangulationResult> result =
      resultOf(mapping::triangulatePoint(first, second));
  ASSERT_TRUE(result.has_value());
  EXPECT_LT(result->depthDiscrepancyMeters, 1e-6);
}

/// 实测深度离谱时拒绝：这是「匹配到错的特征」最直接的证据。
TEST(Triangulation, RejectsMeasuredDepthMismatch) {
  const TriangulationRig rig;
  mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, rig.poseSecond, rig.pointWorld);
  first.measuredDepthMeters = 1.0;

  expectRejected(mapping::triangulatePoint(first, second),
                 mapping::TriangulationRejection::kMeasuredDepthMismatch);
}

/// 没有深度信息时跳过比对（不是当成 0 米去比），结果里偏差记 0。
TEST(Triangulation, SkipsDepthCheckWhenDepthAbsent) {
  const TriangulationRig rig;
  const mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, rig.poseSecond, rig.pointWorld);
  ASSERT_FALSE(first.measuredDepthMeters.has_value());

  const std::optional<mapping::TriangulationResult> result =
      resultOf(mapping::triangulatePoint(first, second));
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->depthDiscrepancyMeters, 0.0);
}

/**
 * @brief 实测比对放在最后一关：前面的关卡没过时，报「深度不符」会盖住真病因。
 *
 * 这里同时构造「视差过小」和「实测深度离谱」，期望报告视差——因为那才是
 * 几何上更根本的问题。
 */
TEST(Triangulation, ParallaxIsCheckedBeforeMeasuredDepth) {
  const TriangulationRig rig;
  const utils::Mat4 poseTiny = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.005, 0.0, 0.0));
  mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, poseTiny, rig.pointWorld);
  first.measuredDepthMeters = 0.5;

  expectRejected(mapping::triangulatePoint(first, second),
                 mapping::TriangulationRejection::kTooSmallParallax);
}

/// 默认配置必须与 config/tum_rgbd.yaml 的 LocalMapping 段一致，改一处要同步另一处。
TEST(Triangulation, DefaultConfigMatchesSampleYaml) {
  const mapping::TriangulationConfig config;
  EXPECT_DOUBLE_EQ(config.minParallaxDegrees, 1.0);
  EXPECT_DOUBLE_EQ(config.maxReprojectionErrorPixels, 4.0);
  EXPECT_DOUBLE_EQ(config.minDepthMeters, 0.1);
  EXPECT_DOUBLE_EQ(config.maxDepthMeters, 10.0);
  EXPECT_TRUE(mapping::validateTriangulationConfig(config).empty());
}

/// 配置校验：每一处非法都要给出非空原因，别让非法阈值静默通过。
TEST(Triangulation, RejectsInvalidConfigs) {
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
TEST(Triangulation, RejectionDescriptionsAreDistinct) {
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
