/**
 * @file test_mapping_loop_detector.cpp
 * @brief 闭环检测验收：候选排序、PnP 校验与相对位姿的换算方向。
 *
 * 检测器要证明的不是「能算出个位姿」，而是**换算方向对**。PnP 解出来的是
 * T_camera_world（世界点 → 当前帧相机系），项目里所有位姿都是 T_world_camera，
 * 所以约束里存的 `candidateToCurrent` 必须是 T_candidate_current，直接喂给位姿图，
 * 不能再在别处补一次逆。方向错一次，闭环会把地图往反方向掰一个来回。
 *
 * 场景：两个关键帧看同一批三维点，描述子互不相同（正确匹配 Hamming 距离 0），
 * 于是匹配没有歧义，PnP 的唯一误差来源就是换算与数值精度。
 */

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "camera/pinhole_rgbd_camera.h"
#include "features/feature_extractor.h"
#include "map/map.h"
#include "mapping/loop_detector.h"
#include "optimizer_scene.h"
#include "synthetic_geometry.h"
#include "utils/se3.h"

namespace sfc_slam::test {
namespace {

constexpr std::size_t kPointCount = 48;
constexpr std::size_t kDescriptorBytes = 32;

/// 薄板状的确定性点云：三层不同深度，避免 PnP 撞上共面退化。
std::vector<Eigen::Vector3d> makeWorldPoints() {
  std::vector<Eigen::Vector3d> points;
  points.reserve(kPointCount);
  for (std::size_t index = 0; index < kPointCount; ++index) {
    const double layer = static_cast<double>(index / 16);
    const double column = static_cast<double>(index % 8);
    const double row = static_cast<double>((index / 8) % 2);
    points.emplace_back(-0.6 + 0.17 * column, -0.35 + 0.32 * row, 1.8 + 0.45 * layer);
  }
  return points;
}

/// 第 index 个点的描述子：任意两行在 Hamming 空间相距约 128 位。
cv::Mat makeDescriptors() {
  cv::Mat descriptors(static_cast<int>(kPointCount), static_cast<int>(kDescriptorBytes), CV_8U);
  for (std::size_t row = 0; row < kPointCount; ++row) {
    for (std::size_t byte = 0; byte < kDescriptorBytes; ++byte) {
      descriptors.at<unsigned char>(static_cast<int>(row), static_cast<int>(byte)) =
          static_cast<unsigned char>((row * 37u + byte * 11u + (row >> 1) * 97u) & 0xFFu);
    }
  }
  return descriptors;
}

/// 一帧对这批点的观测：特征索引 i 恒对应 `points[i]`。
struct FrameFeatureSet {
  features::Features features;
  /// CV_32FC1，米制深度图，只在特征像素上写值。
  cv::Mat depthMeters;
  /// 下标 i 的世界点是否成功投到该帧里。
  std::vector<bool> projected;
};

FrameFeatureSet observe(const camera::Camera& camera, const utils::Mat4& pose,
                        const std::vector<Eigen::Vector3d>& points) {
  FrameFeatureSet frame;
  frame.features.descriptors = makeDescriptors();
  frame.depthMeters = cv::Mat::zeros(camera.intrinsics().height, camera.intrinsics().width,
                                     CV_32FC1);
  frame.projected.assign(points.size(), false);
  for (std::size_t index = 0; index < points.size(); ++index) {
    const std::optional<Eigen::Vector2d> pixel = projectPixel(camera, pose, points[index]);
    if (!pixel.has_value()) {
      continue;
    }
    const std::optional<Eigen::Vector3d> ray = camera.unproject(*pixel);
    if (!ray.has_value()) {
      continue;
    }
    features::KeyPoint keyPoint;
    keyPoint.pixel = *pixel;
    keyPoint.level = 0;
    keyPoint.scale = 1.0;
    keyPoint.bearing = ray->normalized();
    frame.features.keyPoints.push_back(keyPoint);
    frame.depthMeters.at<float>(static_cast<int>(pixel->y()), static_cast<int>(pixel->x())) =
        static_cast<float>((points[index] - utils::translationOf(pose)).norm());
    frame.projected[index] = true;
  }
  return frame;
}

/// 闭合回路的两帧场景：历史帧在前，当前帧在后（编号更大）。
struct DetectorHarness {
  camera::PinholeRgbdCamera camera;
  map::Map map;
  std::vector<Eigen::Vector3d> points = makeWorldPoints();
  map::KeyFrame* candidate = nullptr;
  map::KeyFrame* current = nullptr;
  utils::Mat4 candidatePose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.0, 0.0, 0.0));
  // 当前帧相对候选帧有明显的旋转与平移（0.12 rad / 0.16 m），但仍然「看得见」
  // 同一批点——闭环校验要求的正是这种「位置差了不少、场景还是同一处」。
  utils::Mat4 currentPose = makePose(0.0, 0.04, 0.12, Eigen::Vector3d(0.15, 0.06, 0.0));

  DetectorHarness() : camera(tumIntrinsics()) { build(); }

  void build() {
    FrameFeatureSet candidateSet = observe(camera, candidatePose, points);
    FrameFeatureSet currentSet = observe(camera, currentPose, points);
    candidate = map.addKeyFrame(1.0, candidatePose, std::move(candidateSet.features),
                                candidateSet.depthMeters, &camera);
    current = map.addKeyFrame(2.0, currentPose, std::move(currentSet.features),
                              currentSet.depthMeters, &camera);
    // 几何上必须每点都投得到：特征索引与 points 下标一一对应是整张图的前提。
    for (std::size_t index = 0; index < points.size(); ++index) {
      ASSERT_TRUE(candidateSet.projected[index]) << "候选帧漏投了第 " << index << " 个点";
      ASSERT_TRUE(currentSet.projected[index]) << "当前帧漏投了第 " << index << " 个点";
    }
    for (std::size_t index = 0; index < points.size(); ++index) {
      if (!candidateSet.projected[index]) {
        continue;
      }
      map::MapPoint* point = map.addMapPoint(points[index]);
      ASSERT_TRUE(map.addObservation(candidate, point, index));
    }
  }
};

/// 测试用配置：把两条与「真实扫描」绑死的闸门放松到能容纳两帧小地图。
mapping::LoopDetectorConfig testConfig() {
  mapping::LoopDetectorConfig config;
  config.minKeyFrameGap = 1;
  // 合成场景里 PnP 位姿与「里程计」位姿完全一致（漂移 0），
  // 生产配置的 3 cm 最小漂移门槛会把这种情形全部挡掉，测试里显式关掉。
  config.minDriftMeters = 0.0;
  return config;
}

}  // namespace

/// 同一条回路上的两帧必须被认回，且相对位姿方向与真值一致。
TEST(LoopDetector, RecoversRelativePoseOnRevisitedPlace) {
  DetectorHarness harness;
  mapping::LoopDetector detector(testConfig());

  const std::optional<mapping::LoopConstraint> constraint =
      detector.detect(harness.map, *harness.current);
  ASSERT_TRUE(constraint.has_value()) << "同一回路的两帧没有被认回";
  EXPECT_EQ(constraint->candidateId, harness.candidate->id());
  EXPECT_EQ(constraint->currentId, harness.current->id());

  // 候选帧挂的 48 个点全部可见 → PnP 内点应当接近满员。
  EXPECT_GE(constraint->inliers, kPointCount - 4u);

  const utils::Mat4 truth = utils::se3Relative(harness.candidatePose, harness.currentPose);
  EXPECT_LT(translationError(truth, constraint->candidateToCurrent), 5e-3)
      << "闭环相对位姿换算方向错了，或 PnP 精度不够";
  EXPECT_LT(rotationError(truth, constraint->candidateToCurrent), 5e-3);
}

/// 当前帧与候选帧之间没有共视点时必须认不出（不能靠签名分数硬凑）。
TEST(LoopDetector, RejectsCandidateWithoutCorrespondences) {
  DetectorHarness harness;
  // 另造一个与候选帧描述子完全不同、且没有任何观测的关键帧。
  FrameFeatureSet unrelated = observe(harness.camera, harness.currentPose, harness.points);
  for (std::size_t row = 0; row < kPointCount; ++row) {
    for (std::size_t byte = 0; byte < kDescriptorBytes; ++byte) {
      unrelated.features.descriptors.at<unsigned char>(static_cast<int>(row),
                                                       static_cast<int>(byte)) =
          static_cast<unsigned char>(0xFFu);
    }
  }
  map::KeyFrame* stranger =
      harness.map.addKeyFrame(3.0, harness.currentPose, std::move(unrelated.features),
                              unrelated.depthMeters, &harness.camera);

  mapping::LoopDetector detector(testConfig());
  EXPECT_FALSE(detector.detect(harness.map, *stranger).has_value());
}

/// 与地图里所有历史帧都相隔几米时，不该拉起任何闭环候选。
TEST(LoopDetector, RejectsKeyFrameFarFromEveryCandidate) {
  DetectorHarness harness;
  FrameFeatureSet far = observe(harness.camera, harness.currentPose, harness.points);
  const utils::Mat4 farPose = utils::makeTransform(
      utils::rotationOf(harness.currentPose),
      utils::translationOf(harness.currentPose) + Eigen::Vector3d(3.0, 0.0, 0.0));
  map::KeyFrame* distant =
      harness.map.addKeyFrame(3.0, farPose, std::move(far.features), far.depthMeters,
                              &harness.camera);

  mapping::LoopDetector detector(testConfig());
  EXPECT_FALSE(detector.detect(harness.map, *distant).has_value());
}

/// 帧间隔不足 minKeyFrameGap 的候选必须被跳过（相邻帧不是闭环）。
TEST(LoopDetector, SkipsCandidatesInsideKeyFrameGap) {
  DetectorHarness harness;
  mapping::LoopDetector detector(testConfig());

  mapping::LoopDetectorConfig strict = testConfig();
  strict.minKeyFrameGap = 15;
  mapping::LoopDetector gapDetector(strict);
  EXPECT_FALSE(gapDetector.detect(harness.map, *harness.current).has_value());

  EXPECT_TRUE(detector.detect(harness.map, *harness.current).has_value());
}

/// 外观检索能在「位置不重合」时也把回访帧拉进候选：把距离闸门收到 5 cm（纯距离模式下必然
/// 错过），只要描述子重叠度够就仍然认回。fr2_desk 的实测动机：绕着桌子走时位置差 1–2 m、
/// 视角却大段重复，纯距离候选在 2940 帧里只触发过 6 次闭环。
TEST(LoopDetector, RetrievesByAppearanceWhenDistanceGateIsTight) {
  DetectorHarness harness;
  mapping::LoopDetectorConfig config = testConfig();
  config.appearanceRetrievalEnabled = true;
  config.maxCandidateDistanceMeters = 0.05;
  config.retrievalMaxDistanceMeters = 5.0;
  mapping::LoopDetector detector(config);

  const std::optional<mapping::LoopConstraint> constraint =
      detector.detect(harness.map, *harness.current);
  ASSERT_TRUE(constraint.has_value()) << "外观候选没有把同一处的关键帧拉进来";
  EXPECT_EQ(constraint->candidateId, harness.candidate->id());
}

/// 同一份地图、同一套闸门，只把外观检索关掉就认不回：证明差别来自候选生成，而不是校验。
TEST(LoopDetector, DistanceModeMissesWhenTheRadiusIsTight) {
  DetectorHarness harness;
  mapping::LoopDetectorConfig config = testConfig();
  config.appearanceRetrievalEnabled = false;
  config.maxCandidateDistanceMeters = 0.05;
  mapping::LoopDetector detector(config);

  const std::optional<mapping::LoopConstraint> constraint =
      detector.detect(harness.map, *harness.current);
  EXPECT_FALSE(constraint.has_value()) << "距离候选在 5 cm 半径下不该看到远处的关键帧";
}

/// 描述子完全不重叠时，外观签名不能凭空造出候选（否则会白烧 PnP）。
TEST(LoopDetector, AppearanceRejectsUnrelatedDescriptors) {
  DetectorHarness harness;
  FrameFeatureSet unrelated = observe(harness.camera, harness.currentPose, harness.points);
  for (std::size_t row = 0; row < kPointCount; ++row) {
    for (std::size_t byte = 0; byte < kDescriptorBytes; ++byte) {
      unrelated.features.descriptors.at<unsigned char>(static_cast<int>(row),
                                                       static_cast<int>(byte)) =
          static_cast<unsigned char>(0xFFu);
    }
  }
  const utils::Mat4 farPose = utils::makeTransform(Eigen::Matrix3d::Identity(),
                                                   Eigen::Vector3d(3.0, 0.0, 0.0));
  harness.map.addKeyFrame(3.0, farPose, std::move(unrelated.features), unrelated.depthMeters,
                          &harness.camera);
  mapping::LoopDetectorConfig config = testConfig();
  config.appearanceRetrievalEnabled = true;
  config.retrievalMaxDistanceMeters = 5.0;
  mapping::LoopDetector detector(config);

  const std::optional<mapping::LoopConstraint> constraint =
      detector.detect(harness.map, *harness.current);
  ASSERT_TRUE(constraint.has_value());
  EXPECT_EQ(constraint->candidateId, harness.candidate->id())
      << "外观候选把无关关键帧排到了候选队列前面";
}

/// 时间确认：第一次只记账不返回，第二次才放行。
TEST(LoopDetector, ConfirmationNeedsRepeatedDetections) {
  DetectorHarness harness;
  mapping::LoopDetectorConfig config = testConfig();
  config.confirmationAttempts = 2;
  mapping::LoopDetector detector(config);

  EXPECT_FALSE(detector.detect(harness.map, *harness.current).has_value())
      << "只有一次认回就放行，等于没做确认";
  const std::optional<mapping::LoopConstraint> second =
      detector.detect(harness.map, *harness.current);
  ASSERT_TRUE(second.has_value()) << "连续两次认回同一处，应当放行";
  EXPECT_EQ(second->candidateId, harness.candidate->id());

  // 放行之后计数归零：下一次又需要重新确认。
  EXPECT_FALSE(detector.detect(harness.map, *harness.current).has_value())
      << "放行后没有重置计数，等于确认一次就永久放行";
}

/// 选最强者：开关打开时也要认回同一条回路（单候选场景下与默认行为一致）。
TEST(LoopDetector, BestCandidateSelectionKeepsTheConstraint) {
  DetectorHarness harness;
  mapping::LoopDetectorConfig config = testConfig();
  config.selectBestCandidate = true;
  mapping::LoopDetector detector(config);

  const std::optional<mapping::LoopConstraint> constraint =
      detector.detect(harness.map, *harness.current);
  ASSERT_TRUE(constraint.has_value());
  EXPECT_EQ(constraint->candidateId, harness.candidate->id());
  EXPECT_GE(constraint->inliers, kPointCount - 4u);
}

}  // namespace sfc_slam::test
