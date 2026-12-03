#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include "system/dense_map_geometry.h"
#include "system/system_dense_map.h"
#include "synthetic_geometry.h"

/**
 * @file test_system_dense_map.cpp
 * @brief D5：稠密重建的融合语义与位姿修正后的可重放性。
 *
 * 钉住 §5.6 验收里的两条机制：
 *  1. **同一体素多次观测取平均** —— 这是「去盐粒」的全部机制。单帧深度噪声在
 *     体素里被平均掉；只被看到一次的体素按 `minObservations` 丢弃。
 *  2. **invalidate 后重算一致** —— 位姿修正走的是「丢掉缓存重放」，而不是在体素
 *     里减旧贡献（减不掉）。重放的结果必须与首次融合逐点一致，否则每次 BA 都会
 *     让点云漂一点。
 */

namespace sfc_slam::test {
namespace {

using system::dense::buildSnapshot;
using system::dense::FrameContribution;using system::DenseMapConfig;
using system::DenseMapService;
using system::DenseMapSnapshot;

/// 造一帧「只有一个相机系采样点」的几何贡献，便于精确控制体素归属。
std::shared_ptr<const DenseMapService::PreparedFrame> makePreparedFrame(
    std::uint64_t id, const Eigen::Vector3f& cameraPoint, const Eigen::Vector3f& color) {
  auto frame = std::make_shared<DenseMapService::PreparedFrame>();
  frame->id = id;
  frame->timestamp = 0.1 * static_cast<double>(id);
  frame->cameraPoints.push_back(cameraPoint);
  frame->colors.push_back(color);
  return frame;
}

/// 纯平移位姿（`T_world_camera`）。
utils::Mat4 translated(double x, double y, double z) {
  utils::Mat4 pose = utils::identityTransform();
  pose.block<3, 1>(0, 3) = Eigen::Vector3d(x, y, z);
  return pose;
}

/// 建一张只在指定像素上有深度的图；其余为 0（无效）。
cv::Mat makeDepthImage(const std::vector<std::pair<cv::Point, float>>& samples) {
  cv::Mat depth = cv::Mat::zeros(480, 640, CV_32FC1);
  for (const auto& sample : samples) {
    depth.at<float>(sample.first.y, sample.first.x) = sample.second;
  }
  return depth;
}

/// 点集比较用：按字典序排好再逐个比，避免依赖 unordered_map 的遍历顺序。
std::vector<Eigen::Vector3f> sortedPoints(const DenseMapSnapshot& snapshot) {
  std::vector<Eigen::Vector3f> points = snapshot.points;
  std::sort(points.begin(), points.end(), [](const Eigen::Vector3f& left,
                                             const Eigen::Vector3f& right) {
    if (left.x() != right.x()) {
      return left.x() < right.x();
    }
    if (left.y() != right.y()) {
      return left.y() < right.y();
    }
    return left.z() < right.z();
  });
  return points;
}

TEST(SystemDenseMap, AveragedWithinVoxelAndFilteredByObservations) {
  DenseMapConfig config;
  config.voxelSizeMeters = 0.02;
  config.minObservations = 2;
  config.buildMesh = false;  // 只验融合平均，不掺法向/三角化

  // 两个位姿把同一个相机系点搬到相邻位置：两点相距 5 mm，落在同一个 2 cm 体素里。
  const std::vector<FrameContribution> contributions{
      FrameContribution{translated(0.0, 0.0, 0.0), makePreparedFrame(1, {0.0F, 0.0F, 2.0F},
                                                                   {1.0F, 0.0F, 0.0F})},
      FrameContribution{translated(0.005, 0.0, 0.0), makePreparedFrame(2, {0.0F, 0.0F, 2.0F},
                                                                      {0.0F, 0.0F, 1.0F})},
      // 第三个点独自占一个体素：只被看到一次，必须被 minObservations 丢掉。
      FrameContribution{translated(0.0, 0.0, 0.0), makePreparedFrame(3, {1.0F, 1.0F, 3.0F},
                                                                    {0.0F, 1.0F, 0.0F})},
  };

  const DenseMapSnapshot snapshot = buildSnapshot(contributions, config);

  ASSERT_EQ(snapshot.points.size(), 1U);
  // 位置是两次观测的算术平均。
  EXPECT_NEAR(snapshot.points[0].x(), 0.0025F, 1.0e-6F);
  EXPECT_NEAR(snapshot.points[0].y(), 0.0F, 1.0e-6F);
  EXPECT_NEAR(snapshot.points[0].z(), 2.0F, 1.0e-6F);
  // 颜色同样取平均：红 + 蓝 = 各 0.5。
  ASSERT_EQ(snapshot.colors.size(), 1U);
  EXPECT_NEAR(snapshot.colors[0].x(), 0.5F, 1.0e-6F);
  EXPECT_NEAR(snapshot.colors[0].z(), 0.5F, 1.0e-6F);
  // 关掉网格时不产出法向与三角形（§5.3「空 = 没有」）。
  EXPECT_FALSE(snapshot.hasMesh);
  EXPECT_TRUE(snapshot.normals.empty());
  EXPECT_TRUE(snapshot.triangleIndices.empty());
}

TEST(SystemDenseMap, ObservationThresholdOneKeepsSingleObservations) {
  DenseMapConfig config;
  config.voxelSizeMeters = 0.02;
  config.minObservations = 1;  // 门槛放到底：唯一的那个点必须留下
  config.buildMesh = false;

  const std::vector<FrameContribution> contributions{
      FrameContribution{translated(0.0, 0.0, 0.0),
                        makePreparedFrame(1, {1.0F, 1.0F, 3.0F}, {0.5F, 0.5F, 0.5F})},
  };

  const DenseMapSnapshot snapshot = buildSnapshot(contributions, config);
  ASSERT_EQ(snapshot.points.size(), 1U);
  EXPECT_NEAR(snapshot.points[0].z(), 3.0F, 1.0e-6F);
}

TEST(SystemDenseMap, InvalidateThenReplayReproducesSamePoints) {
  const std::shared_ptr<const camera::Camera> camera =
      std::make_shared<camera::PinholeRgbdCamera>(makeCamera());
  const cv::Mat depth = makeDepthImage({{cv::Point(100, 120), 2.0F},
                                        {cv::Point(101, 120), 2.1F},
                                        {cv::Point(100, 121), 1.9F}});
  const cv::Mat color = cv::Mat::zeros(480, 640, CV_8UC3);

  DenseMapConfig config;
  config.voxelSizeMeters = 0.02;
  config.pixelStride = 1;  // 三根深度柱都要被采到
  config.minObservations = 1;
  config.buildMesh = false;

  DenseMapService service(config);
  ASSERT_TRUE(service.start());

  // 同一个关键帧（id=7）提交两次不同的位姿：第二次会覆盖缓存里的位姿并触发重放。
  ASSERT_TRUE(service.submitFrame(7, 0.1, translated(0.0, 0.0, 0.0), depth, color, camera));
  ASSERT_TRUE(service.flush(5000));
  const std::shared_ptr<const DenseMapSnapshot> first = service.snapshot();
  ASSERT_NE(first, nullptr);
  ASSERT_FALSE(first->points.empty());
  const std::vector<Eigen::Vector3f> firstPoints = sortedPoints(*first);

  // 一次位姿修正：先作废该帧的缓存（重放路径），再按新位姿重新提交同一帧。
  service.invalidateFrom(7);
  EXPECT_EQ(service.cachedKeyFrames(), 0U);
  ASSERT_TRUE(service.submitFrame(7, 0.1, translated(0.0, 0.0, 0.0), depth, color, camera));
  ASSERT_TRUE(service.flush(5000));
  const std::shared_ptr<const DenseMapSnapshot> second = service.snapshot();
  ASSERT_NE(second, nullptr);

  const std::vector<Eigen::Vector3f> secondPoints = sortedPoints(*second);
  ASSERT_EQ(firstPoints.size(), secondPoints.size());
  for (std::size_t index = 0; index < firstPoints.size(); ++index) {
    EXPECT_NEAR((firstPoints[index] - secondPoints[index]).norm(), 0.0F, 1.0e-6F);
  }

  service.stop();
}

TEST(SystemDenseMap, PoseRefreshMovesPointsByTheSameRigidTransform) {
  const std::shared_ptr<const camera::Camera> camera =
      std::make_shared<camera::PinholeRgbdCamera>(makeCamera());
  const cv::Mat depth = makeDepthImage({{cv::Point(100, 120), 2.0F}});
  const cv::Mat color = cv::Mat::zeros(480, 640, CV_8UC3);

  DenseMapConfig config;
  config.pixelStride = 1;
  config.minObservations = 1;
  config.buildMesh = false;

  DenseMapService service(config);
  ASSERT_TRUE(service.start());
  ASSERT_TRUE(service.submitFrame(3, 0.3, translated(0.0, 0.0, 0.0), depth, color, camera));
  ASSERT_TRUE(service.flush(5000));
  const std::shared_ptr<const DenseMapSnapshot> before = service.snapshot();
  ASSERT_NE(before, nullptr);
  ASSERT_EQ(before->points.size(), 1U);

  // BA 把这一帧整体挪了 10 cm：点云必须跟着整体平移，不是原地不动。
  service.refreshPoses({{3, translated(0.1, 0.0, 0.0)}});
  ASSERT_TRUE(service.flush(5000));
  const std::shared_ptr<const DenseMapSnapshot> after = service.snapshot();
  ASSERT_NE(after, nullptr);
  ASSERT_EQ(after->points.size(), 1U);
  EXPECT_NEAR(after->points[0].x() - before->points[0].x(), 0.1F, 1.0e-5F);
  EXPECT_NEAR(after->points[0].y() - before->points[0].y(), 0.0F, 1.0e-5F);

  service.stop();
}

TEST(SystemDenseMap, MeshIsProducedOnAdjacentVoxelsWhenEnabled) {
  DenseMapConfig config;
  config.voxelSizeMeters = 0.02;
  config.minObservations = 1;
  config.buildMesh = true;

  // 造一个 2x2x1 的体素块：四个点都在 z=2 平面，间距 3 cm（跨过 2 cm 体素边界，
  // 用 2 cm 整会让 0.02f 转 double 后略小于 1.0、四个点全落进同一个体素）。
  std::vector<FrameContribution> contributions;
  std::vector<Eigen::Vector3f> corners{{0.0F, 0.0F, 2.0F},
                                       {0.03F, 0.0F, 2.0F},
                                       {0.0F, 0.03F, 2.0F},
                                       {0.03F, 0.03F, 2.0F}};
  for (std::size_t index = 0; index < corners.size(); ++index) {
    contributions.push_back(FrameContribution{
        translated(0.0, 0.0, 0.0),
        makePreparedFrame(index + 1, corners[index], {0.5F, 0.5F, 0.5F})});
  }

  const DenseMapSnapshot snapshot = buildSnapshot(contributions, config);
  ASSERT_EQ(snapshot.points.size(), 4U);
  EXPECT_EQ(snapshot.normals.size(), snapshot.points.size());
  EXPECT_TRUE(snapshot.hasMesh);
  ASSERT_FALSE(snapshot.triangleIndices.empty());
  // 索引必须都在顶点范围内，否则渲染端会越界。
  for (const std::uint32_t index : snapshot.triangleIndices) {
    EXPECT_LT(index, snapshot.points.size());
  }
}

}  // namespace
}  // namespace sfc_slam::test
