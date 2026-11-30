/**
 * @file test_relocalizer.cpp
 * @brief 全局重定位单测：认回、歧义否决、空地图、无候选、参数校验。
 *
 * 这里测的是「认不认」与「认得对不对」，不是耗时。所有场景都用
 * `tracker_fixture.h` 的确定性描述子构造：描述子属于地图点、像素属于位姿，
 * 于是「认回」可以写成「解出来的位姿与观测该帧时的真值一致」。
 */

#include "tracking/relocalizer.h"

#include <gtest/gtest.h>

#include <cstddef>
#include <optional>
#include <stdexcept>
#include <string>

#include "map/map.h"
#include "tracker_fixture.h"

namespace sfc_slam {
namespace {

using test::addReferenceKeyFrame;
using test::makeCamera;
using test::makePose;
using test::makeTrackingFixture;
using test::observeFrame;
using test::TrackingFixture;

using tracking::Relocalizer;
using tracking::RelocalizeError;
using tracking::RelocalizeErrorCode;
using tracking::RelocalizerConfig;
using tracking::RelocalizeOutcome;
using tracking::RelocalizeResult;

/// 取出成功结果；失败时返回空并让调用方用 `relocalizeErrorOf` 取原因。
[[nodiscard]] std::optional<RelocalizeResult> resultOf(const RelocalizeOutcome& outcome) {
  if (!std::holds_alternative<RelocalizeResult>(outcome)) {
    return std::nullopt;
  }
  return std::get<RelocalizeResult>(outcome);
}

[[nodiscard]] const RelocalizeError* relocalizeErrorOf(const RelocalizeOutcome& outcome) {
  return std::get_if<RelocalizeError>(&outcome);
}

/// 一套「地图里有一个关键帧」的场景。
struct RelocalizeRig {
  camera::PinholeRgbdCamera camera = makeCamera();
  utils::Mat4 referencePose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  TrackingFixture fixture = makeTrackingFixture(camera, referencePose, 120);
  map::Map map;
  const map::KeyFrame* reference = addReferenceKeyFrame(map, fixture, camera, 0.0);

  /// 在给定位姿上观测同一批点（描述子与地图一致），模拟「又回到这片场景」。
  [[nodiscard]] features::Features frameAt(const utils::Mat4& pose) const {
    return observeFrame(camera, pose, fixture.points, 0);
  }
};

/// 认回：位姿应与观测该帧时的真值一致，且指回正确的关键帧。
TEST(Relocalizer, RecognizesFrameFromKnownPlace) {
  RelocalizeRig rig;
  ASSERT_NE(rig.reference, nullptr);

  const utils::Mat4 truth = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.35, -0.12, 0.08));
  const RelocalizeOutcome outcome = Relocalizer{}.relocalize(rig.frameAt(truth), rig.map, rig.camera);

  const std::optional<RelocalizeResult> result = resultOf(outcome);
  ASSERT_TRUE(result.has_value()) << "重定位应认回已知场景";
  EXPECT_EQ(result->keyFrameId, rig.reference->id());
  EXPECT_GE(result->inlierCount, 30u);
  EXPECT_DOUBLE_EQ(result->inlierRatio, static_cast<double>(result->inlierCount) /
                                            static_cast<double>(result->correspondenceCount));

  // 无初值的 PnP 在精确对应下应几乎无误差；留 2 cm 容忍 RANSAC 的采样抖动。
  const Eigen::Vector3d translationError =
      result->pose.block<3, 1>(0, 3) - truth.block<3, 1>(0, 3);
  EXPECT_LT(translationError.norm(), 0.02) << "重定位位姿偏差过大：" << translationError.norm();
}

/// 空地图：必须明确说「地图里还没有关键帧」，而不是笼统的「匹配失败」。
TEST(Relocalizer, EmptyMapReportsEmptyMap) {
  RelocalizeRig rig;
  map::Map empty;
  const RelocalizeOutcome outcome = Relocalizer{}.relocalize(rig.frameAt(rig.referencePose), empty,
                                                            rig.camera);
  const RelocalizeError* error = relocalizeErrorOf(outcome);
  ASSERT_NE(error, nullptr);
  EXPECT_EQ(error->code, RelocalizeErrorCode::kEmptyMap);
  EXPECT_NE(error->describe().find("地图"), std::string::npos);
}

/// 描述子整帧错开：没有任何关键帧拿到足够匹配，报「无候选」。
TEST(Relocalizer, UnknownPlaceReportsNoCandidate) {
  RelocalizeRig rig;
  const features::Features foreign =
      observeFrame(rig.camera, rig.referencePose, rig.fixture.points, 9999);
  const RelocalizeOutcome outcome = Relocalizer{}.relocalize(foreign, rig.map, rig.camera);
  const RelocalizeError* error = relocalizeErrorOf(outcome);
  ASSERT_NE(error, nullptr);
  EXPECT_EQ(error->code, RelocalizeErrorCode::kNoCandidate);
}

/// 歧义否决：两个关键帧观测同一片纹理、只是位姿不同，内点数打平就该拒绝。
///
/// 这正是桌面场景的现实（成排按键、显示器边框）：两个候选都「自洽且内点很多」，
/// 挑内点最多的那个有一半概率挑错。错位姿进了轨迹，后面的跟踪会沿着错的世界
/// 位置继续跑，比继续丢帧糟得多。
TEST(Relocalizer, AmbiguousKeyFramesAreRejected) {
  RelocalizeRig rig;
  // 第二个关键帧：同一批点、同一批描述子，位姿故意换个位置。
  TrackingFixture twin;
  twin.referencePose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(-0.4, 0.25, 0.1));
  twin.points = rig.fixture.points;
  twin.referenceFeatures = rig.fixture.referenceFeatures;
  ASSERT_NE(addReferenceKeyFrame(rig.map, twin, rig.camera, 1.0), nullptr);

  const RelocalizeOutcome outcome = Relocalizer{}.relocalize(rig.frameAt(rig.referencePose), rig.map,
                                                            rig.camera);
  const RelocalizeError* error = relocalizeErrorOf(outcome);
  ASSERT_NE(error, nullptr) << "两个关键帧内点数打平时不该认回";
  EXPECT_EQ(error->code, RelocalizeErrorCode::kAmbiguous);
  EXPECT_NE(error->describe().find("歧义"), std::string::npos) << error->describe();
}

/// 空特征：输入无效，直接拒绝（描述子为 0 行时任何匹配都无意义）。
TEST(Relocalizer, EmptyFeaturesAreRejected) {
  RelocalizeRig rig;
  const features::Features empty;
  const RelocalizeOutcome outcome = Relocalizer{}.relocalize(empty, rig.map, rig.camera);
  const RelocalizeError* error = relocalizeErrorOf(outcome);
  ASSERT_NE(error, nullptr);
  EXPECT_EQ(error->code, RelocalizeErrorCode::kInvalidInput);
}

/// 描述子行数与关键点数不一致：属于调用方错误，不能当成「匹配失败」糊过去。
TEST(Relocalizer, MismatchedDescriptorRowsAreRejected) {
  RelocalizeRig rig;
  features::Features broken = rig.frameAt(rig.referencePose);
  broken.descriptors = broken.descriptors.rowRange(0, broken.descriptors.rows - 1).clone();
  const RelocalizeOutcome outcome = Relocalizer{}.relocalize(broken, rig.map, rig.camera);
  const RelocalizeError* error = relocalizeErrorOf(outcome);
  ASSERT_NE(error, nullptr);
  EXPECT_EQ(error->code, RelocalizeErrorCode::kInvalidInput);
}

/// 内点下限闸门：候选帧能解出位姿，但内点数不够可信时一律拒绝。
///
/// 用「内点下限高于本场景可见点数」来构造：夹具里 120 个点最多只能给出 120 个
/// 内点，要求 200 个必然达不到。这比捏造噪声更稳——噪声量随 RANSAC 采样抖动，
/// 断言会漂。
TEST(Relocalizer, InlierCountGateRejectsWhenTooFewInliers) {
  RelocalizeRig rig;
  RelocalizerConfig config;
  config.minInliers = 200;
  const RelocalizeOutcome outcome =
      Relocalizer{config}.relocalize(rig.frameAt(rig.referencePose), rig.map, rig.camera);
  const RelocalizeError* error = relocalizeErrorOf(outcome);
  ASSERT_NE(error, nullptr);
  EXPECT_EQ(error->code, RelocalizeErrorCode::kRejected);
  EXPECT_NE(error->describe().find("内点"), std::string::npos) << error->describe();
}

/// 参数校验：内点下限为 0、比例越界、候选数为 0 都必须拒绝构造。
TEST(Relocalizer, RejectsInvalidConfig) {
  EXPECT_THROW(Relocalizer{RelocalizerConfig{.minInliers = 0}}, std::invalid_argument);
  EXPECT_THROW(Relocalizer{RelocalizerConfig{.minInlierRatio = 1.5}}, std::invalid_argument);
  EXPECT_THROW(Relocalizer{RelocalizerConfig{.ambiguityMargin = 0.9}}, std::invalid_argument);
  EXPECT_THROW(Relocalizer{RelocalizerConfig{.maxCandidateKeyFrames = 0}}, std::invalid_argument);
  EXPECT_THROW(Relocalizer{RelocalizerConfig{.matchRatioTest = 1.5}}, std::invalid_argument);
}

/// 默认参数应与设计的实测口径一致（改了默认值必须同步改这条）。
TEST(Relocalizer, DefaultConfigMatchesPlan) {
  const RelocalizerConfig config = Relocalizer{}.config();
  EXPECT_DOUBLE_EQ(config.matchRatioTest, 0.80);
  EXPECT_EQ(config.minInliers, 30u);
  EXPECT_DOUBLE_EQ(config.minInlierRatio, 0.5);
  EXPECT_DOUBLE_EQ(config.ambiguityMargin, 1.3);
  EXPECT_DOUBLE_EQ(config.pnpReprojectionError, 4.0);
}

}  // namespace
}  // namespace sfc_slam
