#include "system/map_connectivity.h"

#include <gtest/gtest.h>

#include <cstddef>
#include <vector>

#include <Eigen/Core>

#include "camera/pinhole_rgbd_camera.h"
#include "map/key_frame.h"
#include "map/map.h"
#include "map/map_point.h"
#include "mapping_fixture.h"
#include "synthetic_geometry.h"
#include "utils/se3.h"

namespace sfc_slam {
namespace {

using system::ConnectivityBucket;
using system::MapConnectivityConfig;
using system::MapConnectivityReport;
using system::collectMapConnectivity;

/// 测试用的地图骨架：一串沿 x 等距平移的关键帧，共享同一套特征与深度图。
///
/// 连通性只关心「哪个点被哪些帧看到」，不关心像素是否真的投影得上，
/// 所以所有帧共用一份 features 就够了——这样测试里唯一变动的量就是观测拓扑。
class ConnectivityScene {
 public:
  static constexpr int kPointCount = 40;

  explicit ConnectivityScene(std::size_t keyFrameCount)
      : mCamera(test::tumIntrinsics()), mScene() {
    mScene = test::makeMappingScene(mCamera, utils::identityTransform(),
                                    utils::makeTransform(Eigen::Matrix3d::Identity(),
                                                         Eigen::Vector3d(0.05, 0.0, 0.0)),
                                    kPointCount, 0);
    for (std::size_t index = 0; index < keyFrameCount; ++index) {
      const utils::Mat4 pose = utils::makeTransform(
          Eigen::Matrix3d::Identity(),
          Eigen::Vector3d(0.02 * static_cast<double>(index), 0.0, 0.0));
      map::KeyFrame* frame = mMap.addKeyFrame(static_cast<double>(index), pose,
                                             mScene.reference.features,
                                             mScene.reference.depthMeters, &mCamera);
      mFrames.push_back(frame);
    }
  }

  [[nodiscard]] map::Map& map() { return mMap; }
  [[nodiscard]] const std::vector<map::KeyFrame*>& frames() const { return mFrames; }

  /// 建一个被指定两帧共同观测的点（序号差就是跨度）。
  map::MapPoint* addSharedPoint(std::size_t firstIndex, std::size_t secondIndex,
                               std::size_t featureIndex) {
    map::MapPoint* point = mMap.addMapPoint(Eigen::Vector3d(0.0, 0.0, 2.0));
    if (point == nullptr) {
      return nullptr;
    }
    mMap.addObservation(mFrames[firstIndex], point, featureIndex);
    mMap.addObservation(mFrames[secondIndex], point, featureIndex);
    return point;
  }

  /// 建一个只被一帧观测的点。
  map::MapPoint* addSinglePoint(std::size_t frameIndex, std::size_t featureIndex) {
    map::MapPoint* point = mMap.addMapPoint(Eigen::Vector3d(0.0, 0.0, 2.0));
    if (point == nullptr) {
      return nullptr;
    }
    mMap.addObservation(mFrames[frameIndex], point, featureIndex);
    return point;
  }

 private:
  camera::PinholeRgbdCamera mCamera;
  test::MappingScene mScene;
  map::Map mMap;
  std::vector<map::KeyFrame*> mFrames;
};

TEST(MapConnectivity, EmptyMapReportsZeroCounts) {
  map::Map empty;
  const MapConnectivityReport report = collectMapConnectivity(empty);
  EXPECT_EQ(report.keyFrames, 0U) << "空地图不该报出关键帧";
  EXPECT_EQ(report.mapPoints, 0U) << "空地图不该报出地图点";
  EXPECT_EQ(report.framePairsTotal, 0U) << "空地图不该报出帧对";
  EXPECT_DOUBLE_EQ(report.longRangePairRatio(), 0.0) << "没有帧对时长程占比应为 0 而不是 NaN";
}

TEST(MapConnectivity, SingleObserverPointsAreCounted) {
  ConnectivityScene scene(6);
  scene.addSinglePoint(0, 0);
  scene.addSinglePoint(3, 1);
  scene.addSharedPoint(0, 1, 2);

  const MapConnectivityReport report = collectMapConnectivity(scene.map());
  EXPECT_EQ(report.mapPoints, 3U) << "三个点都应在统计里";
  EXPECT_EQ(report.singleObserverPoints, 2U) << "只有一条观测的点应被单独计数";
  EXPECT_EQ(report.observations, 4U) << "1+1+2 条观测";
}

TEST(MapConnectivity, ShortSpanPointsAreNotLongRange) {
  ConnectivityScene scene(8);
  // 跨度 1、2、3，都小于阈值 20。
  scene.addSharedPoint(0, 1, 0);
  scene.addSharedPoint(0, 2, 1);
  scene.addSharedPoint(0, 3, 2);

  MapConnectivityConfig config;
  config.longRangeKeyFrameGap = 20;
  const MapConnectivityReport report = collectMapConnectivity(scene.map(), config);
  EXPECT_EQ(report.longRangePoints, 0U) << "跨度 3 的点不该被判成长程";
  EXPECT_EQ(report.keyFramesWithLongRangeLink, 0U) << "没有长程链路就不该有关键帧被打标";
}

TEST(MapConnectivity, LongSpanPointMarksBothEnds) {
  ConnectivityScene scene(30);
  scene.addSharedPoint(2, 25, 0);

  MapConnectivityConfig config;
  config.longRangeKeyFrameGap = 20;
  const MapConnectivityReport report = collectMapConnectivity(scene.map(), config);
  EXPECT_EQ(report.longRangePoints, 1U) << "跨度 23 的点应判成长程";
  EXPECT_EQ(report.keyFramesWithLongRangeLink, 2U) << "长程点两头的关键帧都该被打标";
  EXPECT_EQ(report.longRangeFramePairs, 1U) << "这一对帧的间距是 23，应记一次长程帧对";
  EXPECT_EQ(report.framePairsTotal, 1U);
  EXPECT_DOUBLE_EQ(report.longRangePairRatio(), 1.0) << "唯一的帧对就是长程帧对";
}

TEST(MapConnectivity, SpanUsesTopologicalPositionNotRawId) {
  ConnectivityScene scene(6);
  // 剔除第 2、3、4 帧，让 id 与拓扑位置脱节：剩下序号 0、1、5 共三帧，
  // 它们的拓扑位置是 0、1、2，而原始 id 差是 5。
  scene.map().eraseKeyFrame(scene.frames()[2]);
  scene.map().eraseKeyFrame(scene.frames()[3]);
  scene.map().eraseKeyFrame(scene.frames()[4]);
  scene.addSharedPoint(0, 5, 0);

  MapConnectivityConfig config;
  config.longRangeKeyFrameGap = 3;
  const MapConnectivityReport report = collectMapConnectivity(scene.map(), config);
  EXPECT_EQ(report.keyFrames, 3U) << "剔除三帧后应只剩三帧";
  // 拓扑跨度是 2-0=2，低于阈值 3；若错用原始 id 差（5-0=5）就会误判成长程。
  EXPECT_EQ(report.longRangePoints, 0U) << "拓扑跨度 2 低于阈值 3，不该判长程";
  EXPECT_EQ(report.framePairsTotal, 1U) << "那一对帧仍然存在，只是不算长程";
  EXPECT_EQ(report.bySpan.size(), 7U) << "跨度桶数量应与分桶边界数一致";
}

TEST(MapConnectivity, BadPointsAndBadFramesAreIgnored) {
  ConnectivityScene scene(6);
  map::MapPoint* doomed = scene.addSharedPoint(0, 5, 0);
  ASSERT_NE(doomed, nullptr) << "夹具必须先建出点，否则这条断言没有意义";
  doomed->setBad();
  scene.addSharedPoint(0, 1, 1);

  const MapConnectivityReport report = collectMapConnectivity(scene.map());
  EXPECT_EQ(report.mapPoints, 1U) << "坏点不该进统计";
  EXPECT_EQ(report.framePairsTotal, 1U) << "只剩好点产生的那一对";
}

TEST(MapConnectivity, ReportKeepsConfiguredThreshold) {
  ConnectivityScene scene(10);
  MapConnectivityConfig config;
  config.longRangeKeyFrameGap = 7;
  const MapConnectivityReport report = collectMapConnectivity(scene.map(), config);
  EXPECT_EQ(report.longRangeKeyFrameGap, 7U) << "报告要回带实际用的阈值，否则日志无法自证";
}

}  // namespace
}  // namespace sfc_slam
