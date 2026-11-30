/**
 * @file test_mapping_gravity.cpp
 * @brief 平面提取与重力先验的验收：法向、一致性门槛与退化输入。
 *
 * 这两块是「倾斜漂移」的唯一绝对参考。测试守住四件事：
 *   1. 正对相机的平面，法向必须是 `-z`（指向相机），偏移等于平面距离；
 *   2. 斜着摆的平面，法向必须跟着位姿旋转，而不是固定成 `-z`；
 *   3. 点太少、深度无效时必须返回 `std::nullopt`，不能硬凑一个平面；
 *   4. 各帧平面一致时给先验、不一致时放弃（`minAgreement` 是安全阀）。
 */

#include <gtest/gtest.h>

#include <opencv2/core.hpp>

#include <cmath>
#include <cstddef>
#include <vector>

#include "camera/camera.h"
#include "map/map.h"
#include "mapping/gravity_prior.h"
#include "mapping/plane_extractor.h"
#include "synthetic_geometry.h"
#include "utils/se3.h"

namespace sfc_slam::test {
namespace {

constexpr double kPi = 3.14159265358979323846;

/// 生成一张「平面深度图」：平面过相机系原点、法向 `normal`、沿光轴距离 `offset`。
cv::Mat planeDepth(const camera::Camera& camera, const Eigen::Vector3d& normal, double offset,
                   int rows = 480, int cols = 640) {
  const auto& intrinsics = camera.intrinsics();
  cv::Mat depth(rows, cols, CV_32F, cv::Scalar(0.0F));
  // 平面 normal·X = offset，把像素射线 X = z·(xn, yn, 1) 代进去解得 z。
  for (int v = 0; v < rows; ++v) {
    auto* row = depth.ptr<float>(v);
    for (int u = 0; u < cols; ++u) {
      const double xn = (static_cast<double>(u) - intrinsics.cx) / intrinsics.fx;
      const double yn = (static_cast<double>(v) - intrinsics.cy) / intrinsics.fy;
      const double denominator = normal.x() * xn + normal.y() * yn + normal.z();
      const double z = std::abs(denominator) > 1e-6 ? offset / denominator : 0.0;
      row[u] = z > 0.0 ? static_cast<float>(z) : 0.0F;
    }
  }
  return depth;
}

}  // namespace

/// 正对相机的平面：法向指向相机（-z），偏移等于距离。
TEST(PlaneExtractor, FindsFrontalPlaneFacingTheCamera) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const cv::Mat depth = planeDepth(camera, Eigen::Vector3d(0.0, 0.0, -1.0), -1.5);

  const std::optional<mapping::PlaneObservation> plane =
      mapping::extractDominantPlane(depth, camera);
  ASSERT_TRUE(plane.has_value()) << "正对相机的平面没被提取出来";
  EXPECT_NEAR(plane->normalCamera.x(), 0.0, 1e-3);
  EXPECT_NEAR(plane->normalCamera.y(), 0.0, 1e-3);
  EXPECT_NEAR(plane->normalCamera.z(), -1.0, 1e-3);
  EXPECT_NEAR(std::abs(plane->offsetMeters), 1.5, 0.02);
  EXPECT_GT(plane->inlierRatio, 0.9) << "整张图都是平面，内点比例应该接近 1";
}

/// 斜平面：法向跟着平面转过 30°，不能退化成 -z。
TEST(PlaneExtractor, NormalFollowsTheTiltedPlane) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const double tilt = 30.0 * kPi / 180.0;
  const Eigen::Vector3d normal(-std::sin(tilt), 0.0, -std::cos(tilt));
  const cv::Mat depth = planeDepth(camera, normal, -2.0);

  const std::optional<mapping::PlaneObservation> plane =
      mapping::extractDominantPlane(depth, camera);
  ASSERT_TRUE(plane.has_value());
  EXPECT_NEAR(plane->normalCamera.dot(normal), 1.0, 5e-3)
      << "法向偏离真值：(" << plane->normalCamera.transpose() << ")";
}

/// 深度全无效：没有点可拟合，必须返回空。
TEST(PlaneExtractor, RejectsFrameWithoutValidDepth) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const cv::Mat depth(480, 640, CV_32F, cv::Scalar(0.0F));
  EXPECT_FALSE(mapping::extractDominantPlane(depth, camera).has_value());
}

/// 内点下限设得比有效点还多时同样返回空，而不是给出一个勉强凑出来的平面。
TEST(PlaneExtractor, HonoursTheInlierFloor) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const cv::Mat depth = planeDepth(camera, Eigen::Vector3d(0.0, 0.0, -1.0), -1.5);
  mapping::PlaneExtractorConfig config;
  config.minInliers = 1000000U;
  EXPECT_FALSE(mapping::extractDominantPlane(depth, camera, config).has_value());
}

/// 参数非法必须立刻抛，而不是跑完 300 次迭代再返回空。
TEST(PlaneExtractor, RejectsInvalidConfig) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const cv::Mat depth = planeDepth(camera, Eigen::Vector3d(0.0, 0.0, -1.0), -1.5);
  mapping::PlaneExtractorConfig config;
  config.distanceToleranceMeters = 0.0;
  EXPECT_THROW(mapping::extractDominantPlane(depth, camera, config), std::invalid_argument);
}

namespace {

/// 造一个「相机绕 X 轴转 90°」的关键帧：相机 -z 变成世界 +y。
std::vector<map::KeyFrame*> makeUniformKeyFrames(map::Map& storage, const camera::Camera& camera,
                                                 std::size_t count, double rollRadians) {
  std::vector<map::KeyFrame*> frames;
  const cv::Mat depth = planeDepth(camera, Eigen::Vector3d(0.0, 0.0, -1.0), -1.5);
  const features::Features features;
  for (std::size_t index = 0; index < count; ++index) {
    const utils::Mat4 pose =
        makePose(rollRadians, 0.0, 0.0, Eigen::Vector3d(0.1 * static_cast<double>(index), 0.0, 0.0));
    frames.push_back(storage.addKeyFrame(0.1 * static_cast<double>(index), pose, features, depth,
                                         &camera));
  }
  return frames;
}

}  // namespace

/// 所有帧看到同一块「地面」时，重力方向应等于世界 +y（相机绕 X 转 90°）。
TEST(GravityPrior, EstimatesTheWorldDirectionFromConsistentPlanes) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  map::Map storage;
  const std::vector<map::KeyFrame*> frames = makeUniformKeyFrames(storage, camera, 6, kPi / 2.0);

  mapping::GravityPriorBuildConfig config;
  config.frameStride = 1;
  config.minFrames = 3;
  const std::optional<mapping::GravityEstimate> estimate =
      mapping::buildGravityPrior(frames, config);
  ASSERT_TRUE(estimate.has_value()) << "一致的平面没给出重力先验";
  EXPECT_NEAR(estimate->prior.worldDirection.x(), 0.0, 2e-2);
  EXPECT_NEAR(estimate->prior.worldDirection.y(), 1.0, 2e-2);
  EXPECT_NEAR(estimate->prior.worldDirection.z(), 0.0, 2e-2);
  EXPECT_GT(estimate->agreement, 0.95);
  EXPECT_EQ(estimate->usedFrames, frames.size());
  EXPECT_EQ(estimate->prior.observations.size(), frames.size());
  for (const optimization::GravityPriorObservation& observation : estimate->prior.observations) {
    EXPECT_NEAR(observation.normalCamera.z(), -1.0, 1e-2) << "相机系法向必须指向相机";
  }
}

/// 帧数不足 `minFrames` 时不给先验：两帧的「平均法向」没有统计意义。
TEST(GravityPrior, NeedsEnoughFrames) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  map::Map storage;
  const std::vector<map::KeyFrame*> frames = makeUniformKeyFrames(storage, camera, 2, kPi / 2.0);

  mapping::GravityPriorBuildConfig config;
  config.frameStride = 1;
  config.minFrames = 5;
  EXPECT_FALSE(mapping::buildGravityPrior(frames, config).has_value());
}

/// 平面互相垂直（一半地板、一半墙）：一致性不足，必须整条放弃。
TEST(GravityPrior, GivesUpWhenPlanesDisagree) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  map::Map storage;
  const cv::Mat depth = planeDepth(camera, Eigen::Vector3d(0.0, 0.0, -1.0), -1.5);
  const features::Features features;
  for (std::size_t index = 0; index < 6; ++index) {
    // 相邻帧绕 X 轴交替 0° / 90°：世界系法向一半 +z、一半 +y。
    const double roll = (index % 2U == 0U) ? 0.0 : kPi / 2.0;
    storage.addKeyFrame(0.1 * static_cast<double>(index), makePose(roll, 0.0, 0.0, Eigen::Vector3d::Zero()),
                        features, depth, &camera);
  }
  std::vector<map::KeyFrame*> frames;
  for (const map::KeyFrame* frame : storage.keyFrames()) {
    frames.push_back(storage.keyFrame(frame->id()));
  }

  mapping::GravityPriorBuildConfig config;
  config.frameStride = 1;
  config.minFrames = 3;
  config.minAgreement = 0.8;
  EXPECT_FALSE(mapping::buildGravityPrior(frames, config).has_value())
      << "法向互相垂直时不该给出重力先验";
}

/// 一致性门限非法（<=0 或 >1）必须抛出，不能静默当成「永远通过」。
TEST(GravityPrior, RejectsInvalidAgreementGate) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  map::Map storage;
  const std::vector<map::KeyFrame*> frames = makeUniformKeyFrames(storage, camera, 6, kPi / 2.0);
  mapping::GravityPriorBuildConfig config;
  config.minAgreement = 0.0;
  EXPECT_THROW(mapping::buildGravityPrior(frames, config), std::invalid_argument);
}

namespace {

/**
 * @brief 造「6 帧正对地面 + 3 帧斜 8° 的显示器背面」这种真实混合。
 *
 * 8° 落在 20° 的聚类门内（dot 0.99 > 0.94），所以三帧偏斜法向会进同一个簇，
 * 这正是收紧 σ 时把残差顶上去的那批帧。
 */
std::vector<map::KeyFrame*> makeMixedNormals(map::Map& storage, const camera::Camera& camera) {
  std::vector<map::KeyFrame*> frames;
  const cv::Mat clean = planeDepth(camera, Eigen::Vector3d(0.0, 0.0, -1.0), -1.5);
  const double tilt = 8.0 * kPi / 180.0;
  const cv::Mat slanted =
      planeDepth(camera, Eigen::Vector3d(0.0, std::sin(tilt), -std::cos(tilt)), -1.5);
  const features::Features features;
  for (std::size_t index = 0; index < 6; ++index) {
    const utils::Mat4 pose = makePose(kPi / 2.0, 0.0, 0.0,
                                      Eigen::Vector3d(0.1 * static_cast<double>(index), 0.0, 0.0));
    frames.push_back(
        storage.addKeyFrame(0.1 * static_cast<double>(index), pose, features, clean, &camera));
  }
  for (std::size_t index = 0; index < 3; ++index) {
    const utils::Mat4 pose = makePose(kPi / 2.0, 0.0, 0.0,
                                      Eigen::Vector3d(0.6 + 0.1 * static_cast<double>(index), 0.3, 0.0));
    frames.push_back(storage.addKeyFrame(
        0.7 + 0.1 * static_cast<double>(index), pose, features, slanted, &camera));
  }
  return frames;
}

}  // namespace

/// 簇里混进偏斜法向时，精修必须把它们剔出观测集，平均方向不能被拉歪。
TEST(GravityPrior, RefinesSlantedNormalsOutOfTheObservationSet) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  map::Map storage;
  const std::vector<map::KeyFrame*> frames = makeMixedNormals(storage, camera);

  mapping::GravityPriorBuildConfig config;
  config.frameStride = 1;
  config.minFrames = 3;
  config.refineDegrees = 2.0;
  const std::optional<mapping::GravityEstimate> estimate =
      mapping::buildGravityPrior(frames, config);
  ASSERT_TRUE(estimate.has_value()) << "精修之后剩下的干净帧仍然够建先验";
  EXPECT_EQ(estimate->usedFrames, 6U);
  EXPECT_EQ(estimate->droppedFrames, 3U);
  EXPECT_EQ(estimate->prior.observations.size(), 6U);
  EXPECT_GT(estimate->agreement, 0.999) << "剔掉偏斜帧后簇内应该几乎完全一致";
  EXPECT_NEAR(estimate->prior.worldDirection.x(), 0.0, 1e-2);
  EXPECT_NEAR(estimate->prior.worldDirection.y(), 1.0, 1e-2);
  EXPECT_NEAR(estimate->prior.worldDirection.z(), 0.0, 1e-2);
}

/// 精修门为 0 时保持旧行为：全部簇成员进观测集，一帧都不剔。
TEST(GravityPrior, KeepsEveryClusterMemberWhenRefinementIsOff) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  map::Map storage;
  const std::vector<map::KeyFrame*> frames = makeMixedNormals(storage, camera);

  mapping::GravityPriorBuildConfig config;
  config.frameStride = 1;
  config.minFrames = 3;
  config.refineDegrees = 0.0;
  const std::optional<mapping::GravityEstimate> estimate =
      mapping::buildGravityPrior(frames, config);
  ASSERT_TRUE(estimate.has_value());
  EXPECT_EQ(estimate->usedFrames, 9U);
  EXPECT_EQ(estimate->droppedFrames, 0U);
  EXPECT_LT(estimate->agreement, 0.999) << "偏斜帧留在簇里，一致性必然被拉低";
}

/// 精修门为负必须抛出：静默当成「不精修」会让配置错误无声通过。
TEST(GravityPrior, RejectsNegativeRefinementGate) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  map::Map storage;
  const std::vector<map::KeyFrame*> frames = makeUniformKeyFrames(storage, camera, 6, kPi / 2.0);
  mapping::GravityPriorBuildConfig config;
  config.refineDegrees = -1.0;
  EXPECT_THROW(mapping::buildGravityPrior(frames, config), std::invalid_argument);
}

}  // namespace sfc_slam::test
