#include "system/system_observation.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>

#include "camera/pinhole_rgbd_camera.h"
#include "features/feature_extractor.h"
#include "map/map.h"
#include "tracking/tracker.h"

namespace sfc_slam {
namespace {

using system::assembleObservation;
using system::FeatureObservation;
using system::firstNewIndex;
using system::FrameObservation;
using system::FrameStatus;
using system::ObservationInput;
using system::ObservationWatermark;

/// 无畸变针孔：让「投影到参考帧」的结果可以手算，验证时不必反推畸变模型。
camera::CameraIntrinsics makeIdealIntrinsics() {
  camera::CameraIntrinsics k;
  k.fx = 500.0;
  k.fy = 500.0;
  k.cx = 320.0;
  k.cy = 240.0;
  k.width = 640;
  k.height = 480;
  return k;
}

/// 造一帧特征：只需要像素坐标，其余字段装配层不看。
features::Features makeFeatures(const std::vector<Eigen::Vector2d>& pixels) {
  features::Features features;
  features.keyPoints.reserve(pixels.size());
  for (const Eigen::Vector2d& pixel : pixels) {
    features::KeyPoint keyPoint;
    keyPoint.pixel = pixel;
    features.keyPoints.push_back(keyPoint);
  }
  return features;
}

/// 造一条 3D-2D 对应。
tracking::TrackedCorrespondence makeCorrespondence(std::uint64_t pointId,
                                                   const Eigen::Vector3d& pointWorld,
                                                   std::size_t featureIndex,
                                                   const Eigen::Vector2d& pixel) {
  tracking::TrackedCorrespondence correspondence;
  correspondence.pointId = pointId;
  correspondence.pointWorld = pointWorld;
  correspondence.featureIndex = featureIndex;
  correspondence.pixel = pixel;
  correspondence.measuredDepthMeters = pointWorld.z();
  return correspondence;
}

/// `firstNewIndex` 只依赖 `id()`，因此用最小桩验证切分逻辑，不必造整张地图。
struct StubObject {
  std::uint64_t identifier = 0;
  [[nodiscard]] std::uint64_t id() const { return identifier; }
};

std::vector<const StubObject*> makeAscending(std::uint64_t first, std::uint64_t last) {
  std::vector<const StubObject*> objects;
  for (std::uint64_t identifier = first; identifier <= last; ++identifier) {
    objects.push_back(new StubObject{identifier});
  }
  return objects;
}

void release(std::vector<const StubObject*>& objects) {
  for (const StubObject* object : objects) {
    delete object;
  }
  objects.clear();
}

// ---------- 编号水位线 ----------

TEST(ObservationWatermark, EmptyArrayLeavesWatermarkUntouched) {
  ObservationWatermark watermark;
  watermark.keyFrameId = 7;
  const std::vector<const StubObject*> empty;

  // 空数组不是「全部已知」也不是「全部新增」：返回 0 且不推进水位线，
  // 否则第一帧（地图还是空的）就会把水位线推到未定义的值上。
  EXPECT_EQ(firstNewIndex(empty, watermark.keyFrameId), 0U);
  EXPECT_EQ(watermark.keyFrameId, 7U);
}

TEST(ObservationWatermark, AllKnownReportsNothingNew) {
  std::vector<const StubObject*> objects = makeAscending(1, 3);
  ObservationWatermark watermark;
  watermark.keyFrameId = 3;

  EXPECT_EQ(firstNewIndex(objects, watermark.keyFrameId), objects.size());
  EXPECT_EQ(watermark.keyFrameId, 3U);
  release(objects);
}

TEST(ObservationWatermark, ReturnsFirstUnseenAndAdvancesToTail) {
  std::vector<const StubObject*> objects = makeAscending(1, 4);
  ObservationWatermark watermark;
  watermark.keyFrameId = 2;

  // 首次新增是编号 3，下标 2；水位线一次性推到末尾，避免调用方两处各推一次。
  EXPECT_EQ(firstNewIndex(objects, watermark.keyFrameId), 2U);
  EXPECT_EQ(watermark.keyFrameId, 4U);
  release(objects);
}

TEST(ObservationWatermark, WatermarkNeverGoesBackwards) {
  std::vector<const StubObject*> objects = makeAscending(1, 2);
  ObservationWatermark watermark;
  watermark.keyFrameId = 9;

  // 水位线高于全部现存编号时不回退：否则「水位线被复用到另一张地图」这种情形下
  // 后续新增会被当成已知，永远报不出来。
  EXPECT_EQ(firstNewIndex(objects, watermark.keyFrameId), objects.size());
  EXPECT_EQ(watermark.keyFrameId, 9U);
  release(objects);
}

// ---------- 装配 ----------

TEST(ObservationAssembly, EmptyInputsYieldEmptySnapshot) {
  ObservationInput input;
  ObservationWatermark watermark;

  const FrameObservation observation = assembleObservation(input, watermark);

  EXPECT_EQ(observation.detectedFeatures, 0U);
  EXPECT_TRUE(observation.features.empty());
  EXPECT_TRUE(observation.newKeyFrames.empty());
  EXPECT_TRUE(observation.newMapPoints.empty());
  EXPECT_EQ(observation.mapKeyFramesTotal, 0U);
  EXPECT_EQ(observation.mapPointsTotal, 0U);
  EXPECT_FALSE(observation.hasPose);
  EXPECT_EQ(observation.message, "");
}

TEST(ObservationAssembly, CopiesPoseAndFrameMetadata) {
  ObservationInput input;
  ObservationWatermark watermark;
  input.frameIndex = 12;
  input.timestamp = 1305031102.175304;
  input.imageWidth = 640;
  input.imageHeight = 480;
  input.frameMillis = 21.5;
  input.pose = utils::identityTransform();
  input.status = FrameStatus::kTracked;

  const FrameObservation observation = assembleObservation(input, watermark);

  EXPECT_EQ(observation.frameIndex, 12U);
  EXPECT_DOUBLE_EQ(observation.timestamp, 1305031102.175304);
  EXPECT_EQ(observation.imageWidth, 640);
  EXPECT_EQ(observation.imageHeight, 480);
  EXPECT_DOUBLE_EQ(observation.frameMillis, 21.5);
  EXPECT_TRUE(observation.hasPose);
  EXPECT_EQ(observation.status, FrameStatus::kTracked);
}

TEST(ObservationAssembly, MasksInlierAndProjectsIntoReferenceFrame) {
  const camera::PinholeRgbdCamera camera(makeIdealIntrinsics());
  map::Map map;
  // 参考关键帧位姿取单位阵：世界点 (0,0,2) 落在参考相机正前方 2 m 处，
  // 理想针孔下投影像素恰是主点 (320, 240)，可以按算出来的值断言。
  map::KeyFrame* reference =
      map.addKeyFrame(0.0, utils::identityTransform(), features::Features{}, cv::Mat(), &camera);

  const features::Features features = makeFeatures({{100.0, 100.0}, {200.0, 150.0}});
  tracking::TrackResult result;
  result.inlierCount = 1;
  result.correspondences.push_back(makeCorrespondence(42, Eigen::Vector3d(0.0, 0.0, 2.0), 1,
                                                      Eigen::Vector2d(201.0, 149.0)));
  result.inlierMask = {1};

  ObservationInput input;
  input.features = &features;
  input.result = &result;
  input.referenceKeyFrame = reference;
  input.camera = &camera;
  ObservationWatermark watermark;

  const FrameObservation observation = assembleObservation(input, watermark);

  ASSERT_EQ(observation.features.size(), 2U);
  EXPECT_EQ(observation.detectedFeatures, 2U);
  EXPECT_FALSE(observation.features[0].hasMatch);
  const FeatureObservation& matched = observation.features[1];
  EXPECT_TRUE(matched.hasMatch);
  EXPECT_TRUE(matched.isInlier);
  EXPECT_EQ(matched.mapPointId, 42U);
  // 本帧像素以对应里记录的那一个为准（匹配阶段可能微调过提取像素）。
  EXPECT_FLOAT_EQ(matched.u, 201.0F);
  EXPECT_FLOAT_EQ(matched.v, 149.0F);
  EXPECT_NEAR(matched.referenceU, 320.0F, 1.0e-3F);
  EXPECT_NEAR(matched.referenceV, 240.0F, 1.0e-3F);
}

TEST(ObservationAssembly, ShortMaskReadsAsOutlier) {
  map::Map map;
  map::KeyFrame* reference =
      map.addKeyFrame(0.0, utils::identityTransform(), features::Features{}, cv::Mat(), nullptr);
  const features::Features features = makeFeatures({{10.0, 10.0}, {20.0, 20.0}});
  tracking::TrackResult result;
  result.correspondences.push_back(makeCorrespondence(1, Eigen::Vector3d(0, 0, 2), 0,
                                                      Eigen::Vector2d(10.0, 10.0)));
  result.correspondences.push_back(makeCorrespondence(2, Eigen::Vector3d(0, 0, 2), 1,
                                                      Eigen::Vector2d(20.0, 20.0)));
  result.inlierMask = {1};

  ObservationInput input;
  input.features = &features;
  input.result = &result;
  input.referenceKeyFrame = reference;
  ObservationWatermark watermark;

  const FrameObservation observation = assembleObservation(input, watermark);

  // mask 短于对应数说明上游不自洽：缺位一律按「非内点」，绝不猜成内点。
  ASSERT_EQ(observation.features.size(), 2U);
  EXPECT_TRUE(observation.features[0].isInlier);
  EXPECT_FALSE(observation.features[1].isInlier);
}

TEST(ObservationAssembly, OutOfRangeFeatureIndexIsSkipped) {
  const features::Features features = makeFeatures({{10.0, 10.0}});
  tracking::TrackResult result;
  result.correspondences.push_back(makeCorrespondence(7, Eigen::Vector3d(0, 0, 1), 5,
                                                      Eigen::Vector2d(30.0, 30.0)));

  ObservationInput input;
  input.features = &features;
  input.result = &result;
  ObservationWatermark watermark;

  const FrameObservation observation = assembleObservation(input, watermark);

  // 越界索引跳过而不是写越界内存；这条特征保持「没配上」。
  ASSERT_EQ(observation.features.size(), 1U);
  EXPECT_FALSE(observation.features[0].hasMatch);
}

TEST(ObservationAssembly, MissingCameraLeavesReferencePixelNaN) {
  map::Map map;
  map::KeyFrame* reference =
      map.addKeyFrame(0.0, utils::identityTransform(), features::Features{}, cv::Mat(), nullptr);
  const features::Features features = makeFeatures({{10.0, 10.0}});
  tracking::TrackResult result;
  result.correspondences.push_back(makeCorrespondence(3, Eigen::Vector3d(0, 0, 1), 0,
                                                      Eigen::Vector2d(10.0, 10.0)));

  ObservationInput input;
  input.features = &features;
  input.result = &result;
  input.referenceKeyFrame = reference;
  ObservationWatermark watermark;

  const FrameObservation observation = assembleObservation(input, watermark);

  // 没有相机模型就没有参考端像素：用 NaN 明说「没有」，而不是给 0 让 UI 画到左上角。
  ASSERT_EQ(observation.features.size(), 1U);
  EXPECT_TRUE(observation.features[0].hasMatch);
  EXPECT_TRUE(std::isnan(observation.features[0].referenceU));
  EXPECT_TRUE(std::isnan(observation.features[0].referenceV));
}

TEST(ObservationAssembly, MapDeltaReportsOnlyNewObjects) {
  map::Map map;
  map.addKeyFrame(0.0, utils::identityTransform(), features::Features{}, cv::Mat(), nullptr);
  map.addMapPoint(Eigen::Vector3d(0.1, 0.2, 3.0));
  map.addMapPoint(Eigen::Vector3d(0.4, 0.5, 3.5));

  ObservationInput input;
  input.map = &map;
  ObservationWatermark watermark;

  const FrameObservation first = assembleObservation(input, watermark);
  ASSERT_EQ(first.newKeyFrames.size(), 1U);
  ASSERT_EQ(first.newMapPoints.size(), 2U);
  EXPECT_EQ(first.mapKeyFramesTotal, 1U);
  EXPECT_EQ(first.mapPointsTotal, 2U);
  EXPECT_EQ(first.mapRevision, map.revision());
  const std::uint64_t reportedPointId = first.newMapPoints[1].id;

  // 第二帧地图没变：增量必须为空，规模与版本照常给出（UI 靠版本号决定要不要重建缓存）。
  const FrameObservation second = assembleObservation(input, watermark);
  EXPECT_TRUE(second.newKeyFrames.empty());
  EXPECT_TRUE(second.newMapPoints.empty());
  EXPECT_EQ(second.mapPointsTotal, 2U);

  map::MapPoint* added = map.addMapPoint(Eigen::Vector3d(0.9, 0.1, 2.5));
  const FrameObservation third = assembleObservation(input, watermark);
  ASSERT_EQ(third.newMapPoints.size(), 1U);
  EXPECT_EQ(third.newMapPoints[0].id, added->id());
  EXPECT_GT(third.newMapPoints[0].id, reportedPointId);
  EXPECT_EQ(third.mapPointsTotal, 3U);
  EXPECT_FLOAT_EQ(third.newMapPoints[0].positionWorld.z(), 2.5F);
}

}  // namespace
}  // namespace sfc_slam
