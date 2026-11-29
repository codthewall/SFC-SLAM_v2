#include "map/map.h"

#include <gtest/gtest.h>

#include <type_traits>
#include <vector>

#include "utils/se3.h"

namespace sfc_slam::map {
namespace {

/// 造一个只有位姿与编号、没有特征/深度/相机的关键帧请求。
KeyFrame* addPlainKeyFrame(Map& map, double timestamp) {
  return map.addKeyFrame(timestamp, utils::identityTransform(), features::Features{}, cv::Mat{},
                         nullptr);
}

/// 收集某个地图点观测者的编号，便于和手工构造的期望值比对。
std::vector<std::uint64_t> observerIds(const MapPoint& mapPoint) {
  std::vector<std::uint64_t> ids;
  for (const KeyFrame* keyFrame : mapPoint.observingKeyFrames()) {
    ids.push_back(keyFrame->id());
  }
  return ids;
}

/// 收集某个关键帧观测到的地图点编号。
std::vector<std::uint64_t> observedIds(const KeyFrame& keyFrame) {
  std::vector<std::uint64_t> ids;
  for (const MapPoint* mapPoint : keyFrame.observedMapPoints()) {
    ids.push_back(mapPoint->id());
  }
  return ids;
}

class MapTest : public ::testing::Test {
 protected:
  Map mMap;
};

TEST_F(MapTest, NewMapIsEmptyAndRevisionStartsAtZero) {
  EXPECT_TRUE(mMap.empty());
  EXPECT_EQ(mMap.keyFrameCount(), 0U);
  EXPECT_EQ(mMap.mapPointCount(), 0U);
  EXPECT_EQ(mMap.revision(), 0U);
}

TEST_F(MapTest, IdsStartAtOneAndIncrease) {
  KeyFrame* first = addPlainKeyFrame(mMap, 0.0);
  KeyFrame* second = addPlainKeyFrame(mMap, 1.0);
  MapPoint* point = mMap.addMapPoint(Eigen::Vector3d(1.0, 2.0, 3.0));

  // 0 被保留为「无效编号」哨兵，所以编号从 1 开始。
  EXPECT_EQ(first->id(), 1U);
  EXPECT_EQ(second->id(), 2U);
  EXPECT_EQ(point->id(), 1U);
  EXPECT_EQ(mMap.keyFrame(0), nullptr);
  EXPECT_EQ(mMap.mapPoint(0), nullptr);
}

TEST_F(MapTest, IdsAreNotReusedAfterErase) {
  KeyFrame* first = addPlainKeyFrame(mMap, 0.0);
  const std::uint64_t firstId = first->id();
  EXPECT_TRUE(mMap.eraseKeyFrame(first));

  KeyFrame* second = addPlainKeyFrame(mMap, 1.0);
  EXPECT_GT(second->id(), firstId);
}

TEST_F(MapTest, LookupByIdReturnsSameObject) {
  KeyFrame* keyFrame = addPlainKeyFrame(mMap, 0.0);
  MapPoint* mapPoint = mMap.addMapPoint(Eigen::Vector3d(0.5, -0.5, 2.0));

  EXPECT_EQ(mMap.keyFrame(keyFrame->id()), keyFrame);
  EXPECT_EQ(mMap.mapPoint(mapPoint->id()), mapPoint);
  EXPECT_EQ(mMap.keyFrame(9999), nullptr);
  EXPECT_EQ(mMap.mapPoint(9999), nullptr);
}

TEST_F(MapTest, AddObservationUpdatesBothSides) {
  KeyFrame* keyFrame = addPlainKeyFrame(mMap, 0.0);
  MapPoint* mapPoint = mMap.addMapPoint(Eigen::Vector3d(0.0, 0.0, 2.0));

  ASSERT_TRUE(mMap.addObservation(keyFrame, mapPoint, 7));

  EXPECT_TRUE(keyFrame->observes(mapPoint));
  EXPECT_TRUE(mapPoint->isObservedBy(keyFrame));
  ASSERT_TRUE(keyFrame->featureIndexOf(mapPoint).has_value());
  EXPECT_EQ(*keyFrame->featureIndexOf(mapPoint), 7U);
  ASSERT_TRUE(mapPoint->observationOf(keyFrame).has_value());
  EXPECT_EQ(mapPoint->observationOf(keyFrame)->featureIndex, 7U);
  EXPECT_EQ(keyFrame->observationCount(), 1U);
  EXPECT_EQ(mapPoint->observationCount(), 1U);
}

TEST_F(MapTest, AddObservationTwiceUpdatesIndexWithoutInflatingWeight) {
  KeyFrame* first = addPlainKeyFrame(mMap, 0.0);
  KeyFrame* second = addPlainKeyFrame(mMap, 1.0);
  MapPoint* mapPoint = mMap.addMapPoint(Eigen::Vector3d(0.0, 0.0, 2.0));

  ASSERT_TRUE(mMap.addObservation(first, mapPoint, 3));
  ASSERT_TRUE(mMap.addObservation(second, mapPoint, 4));
  ASSERT_EQ(mMap.covisibility().weight(first, second), 1);

  // 同一条观测重复登记：只该改特征索引，共视权重不能涨到 2。
  ASSERT_TRUE(mMap.addObservation(first, mapPoint, 9));

  EXPECT_EQ(*first->featureIndexOf(mapPoint), 9U);
  EXPECT_EQ(mMap.covisibility().weight(first, second), 1);
  EXPECT_EQ(mapPoint->observationCount(), 2U);
}

TEST_F(MapTest, SharedObservationCreatesCovisibilityEdge) {
  KeyFrame* first = addPlainKeyFrame(mMap, 0.0);
  KeyFrame* second = addPlainKeyFrame(mMap, 1.0);
  KeyFrame* third = addPlainKeyFrame(mMap, 2.0);

  MapPoint* shared = mMap.addMapPoint(Eigen::Vector3d(0.0, 0.0, 2.0));
  ASSERT_TRUE(mMap.addObservation(first, shared, 0));
  ASSERT_TRUE(mMap.addObservation(second, shared, 1));
  ASSERT_TRUE(mMap.addObservation(third, shared, 2));

  // 三个观测者共同看到一个点 → 两两各一条权重 1 的边。
  EXPECT_EQ(mMap.covisibility().weight(first, second), 1);
  EXPECT_EQ(mMap.covisibility().weight(first, third), 1);
  EXPECT_EQ(mMap.covisibility().weight(second, third), 1);
  EXPECT_EQ(mMap.covisibility().edgeCount(), 3U);
}

TEST_F(MapTest, WeightAccumulatesOverMultipleSharedPoints) {
  KeyFrame* first = addPlainKeyFrame(mMap, 0.0);
  KeyFrame* second = addPlainKeyFrame(mMap, 1.0);

  for (int i = 0; i < 4; ++i) {
    MapPoint* point = mMap.addMapPoint(Eigen::Vector3d(0.0, 0.0, 1.0 + i));
    ASSERT_TRUE(mMap.addObservation(first, point, static_cast<std::size_t>(i)));
    ASSERT_TRUE(mMap.addObservation(second, point, static_cast<std::size_t>(i)));
  }

  EXPECT_EQ(mMap.covisibility().weight(first, second), 4);
  EXPECT_EQ(mMap.covisibility().edgeCount(), 1U);
}

TEST_F(MapTest, EraseObservationUpdatesBothSidesAndWeight) {
  KeyFrame* first = addPlainKeyFrame(mMap, 0.0);
  KeyFrame* second = addPlainKeyFrame(mMap, 1.0);
  MapPoint* mapPoint = mMap.addMapPoint(Eigen::Vector3d(0.0, 0.0, 2.0));

  ASSERT_TRUE(mMap.addObservation(first, mapPoint, 0));
  ASSERT_TRUE(mMap.addObservation(second, mapPoint, 1));
  ASSERT_EQ(mMap.covisibility().weight(first, second), 1);

  ASSERT_TRUE(mMap.eraseObservation(first, mapPoint));

  EXPECT_FALSE(first->observes(mapPoint));
  EXPECT_FALSE(mapPoint->isObservedBy(first));
  EXPECT_EQ(first->observationCount(), 0U);
  EXPECT_EQ(mapPoint->observationCount(), 1U);
  // 两人共视降到只剩一个人看到 → 边消失。
  EXPECT_EQ(mMap.covisibility().weight(first, second), 0);
  EXPECT_EQ(mMap.covisibility().edgeCount(), 0U);
}

TEST_F(MapTest, EraseMissingObservationReturnsFalse) {
  KeyFrame* keyFrame = addPlainKeyFrame(mMap, 0.0);
  MapPoint* mapPoint = mMap.addMapPoint(Eigen::Vector3d(0.0, 0.0, 2.0));

  EXPECT_FALSE(mMap.eraseObservation(keyFrame, mapPoint));
  EXPECT_FALSE(mMap.eraseObservation(nullptr, mapPoint));
  EXPECT_FALSE(mMap.eraseObservation(keyFrame, nullptr));
}

TEST_F(MapTest, AddObservationRejectsForeignObjects) {
  Map other;
  KeyFrame* foreignFrame = addPlainKeyFrame(other, 0.0);
  MapPoint* foreignPoint = other.addMapPoint(Eigen::Vector3d(0.0, 0.0, 1.0));
  KeyFrame* localFrame = addPlainKeyFrame(mMap, 0.0);
  MapPoint* localPoint = mMap.addMapPoint(Eigen::Vector3d(0.0, 0.0, 1.0));

  EXPECT_FALSE(mMap.addObservation(foreignFrame, localPoint, 0));
  EXPECT_FALSE(mMap.addObservation(localFrame, foreignPoint, 0));
  EXPECT_FALSE(mMap.addObservation(nullptr, localPoint, 0));
  EXPECT_FALSE(mMap.addObservation(localFrame, nullptr, 0));
  EXPECT_FALSE(localFrame->observes(localPoint));
}

TEST_F(MapTest, EraseKeyFrameClearsItsObservationsAndEdges) {
  KeyFrame* first = addPlainKeyFrame(mMap, 0.0);
  KeyFrame* second = addPlainKeyFrame(mMap, 1.0);
  MapPoint* firstPoint = mMap.addMapPoint(Eigen::Vector3d(0.0, 0.0, 1.0));
  MapPoint* secondPoint = mMap.addMapPoint(Eigen::Vector3d(0.0, 0.0, 2.0));

  ASSERT_TRUE(mMap.addObservation(first, firstPoint, 0));
  ASSERT_TRUE(mMap.addObservation(second, firstPoint, 1));
  ASSERT_TRUE(mMap.addObservation(first, secondPoint, 2));
  ASSERT_TRUE(mMap.addObservation(second, secondPoint, 3));
  ASSERT_EQ(mMap.covisibility().weight(first, second), 2);

  ASSERT_TRUE(mMap.eraseKeyFrame(first));

  EXPECT_EQ(mMap.keyFrameCount(), 1U);
  EXPECT_EQ(mMap.keyFrame(first->id()), nullptr);
  // 留下的那一侧不能还挂着指向已摘除帧的观测。
  EXPECT_EQ(second->observationCount(), 2U);
  EXPECT_EQ(secondPoint->observationCount(), 1U);
  EXPECT_FALSE(firstPoint->isObservedBy(first));
  EXPECT_EQ(mMap.covisibility().edgeCount(), 0U);
}

TEST_F(MapTest, EraseKeyFrameLeavesMapPointsAlive) {
  KeyFrame* keyFrame = addPlainKeyFrame(mMap, 0.0);
  MapPoint* mapPoint = mMap.addMapPoint(Eigen::Vector3d(0.0, 0.0, 1.0));
  ASSERT_TRUE(mMap.addObservation(keyFrame, mapPoint, 0));

  ASSERT_TRUE(mMap.eraseKeyFrame(keyFrame));

  // 摘帧不等于摘点：地图点可能还被别的帧看着，判死是 LocalMapping 的职责。
  EXPECT_EQ(mMap.mapPointCount(), 1U);
  EXPECT_EQ(mMap.mapPoint(mapPoint->id()), mapPoint);
  EXPECT_EQ(mapPoint->observationCount(), 0U);
}

TEST_F(MapTest, EraseKeyFrameRejectsForeignAndAlreadyErased) {
  Map other;
  KeyFrame* foreignFrame = addPlainKeyFrame(other, 0.0);
  KeyFrame* localFrame = addPlainKeyFrame(mMap, 0.0);

  EXPECT_FALSE(mMap.eraseKeyFrame(foreignFrame));
  EXPECT_FALSE(mMap.eraseKeyFrame(nullptr));
  ASSERT_TRUE(mMap.eraseKeyFrame(localFrame));
  EXPECT_FALSE(mMap.eraseKeyFrame(localFrame));
}

TEST_F(MapTest, EraseMapPointClearsAllObservationsAndPairwiseWeights) {
  KeyFrame* first = addPlainKeyFrame(mMap, 0.0);
  KeyFrame* second = addPlainKeyFrame(mMap, 1.0);
  KeyFrame* third = addPlainKeyFrame(mMap, 2.0);

  MapPoint* doomed = mMap.addMapPoint(Eigen::Vector3d(0.0, 0.0, 1.0));
  MapPoint* shared = mMap.addMapPoint(Eigen::Vector3d(0.0, 0.0, 2.0));
  ASSERT_TRUE(mMap.addObservation(first, doomed, 0));
  ASSERT_TRUE(mMap.addObservation(second, doomed, 1));
  ASSERT_TRUE(mMap.addObservation(third, doomed, 2));
  ASSERT_TRUE(mMap.addObservation(first, shared, 3));
  ASSERT_TRUE(mMap.addObservation(second, shared, 4));

  // 摘除前：1-2 通过 doomed 与 shared 各得 1，共 2；1-3 与 2-3 通过 doomed 各得 1。
  ASSERT_EQ(mMap.covisibility().weight(first, second), 2);
  ASSERT_EQ(mMap.covisibility().weight(first, third), 1);
  ASSERT_EQ(mMap.covisibility().weight(second, third), 1);

  // 摘除前先存编号：eraseMapPoint 返回后对象已销毁，任何对 doomed 的解引用都是悬空读。
  const std::uint64_t doomedId = doomed->id();
  ASSERT_TRUE(mMap.eraseMapPoint(doomed));

  // 摘除后：只剩 shared 贡献的那 1；涉及 third 的两条边应当整个消失。
  EXPECT_EQ(mMap.covisibility().weight(first, second), 1);
  EXPECT_EQ(mMap.covisibility().weight(first, third), 0);
  EXPECT_EQ(mMap.covisibility().weight(second, third), 0);
  EXPECT_EQ(mMap.covisibility().edgeCount(), 1U);
  EXPECT_EQ(mMap.mapPointCount(), 1U);
  EXPECT_EQ(first->observationCount(), 1U);
  EXPECT_EQ(second->observationCount(), 1U);
  EXPECT_EQ(third->observationCount(), 0U);
  // 编号查不到了 —— 这正是「Map 是唯一所有者」的语义。
  EXPECT_EQ(mMap.mapPoint(doomedId), nullptr);
}

TEST_F(MapTest, EraseMapPointRejectsForeignAndAlreadyErased) {
  Map other;
  MapPoint* foreignPoint = other.addMapPoint(Eigen::Vector3d(0.0, 0.0, 1.0));
  MapPoint* localPoint = mMap.addMapPoint(Eigen::Vector3d(0.0, 0.0, 1.0));

  EXPECT_FALSE(mMap.eraseMapPoint(foreignPoint));
  EXPECT_FALSE(mMap.eraseMapPoint(nullptr));
  ASSERT_TRUE(mMap.eraseMapPoint(localPoint));
  EXPECT_FALSE(mMap.eraseMapPoint(localPoint));
}

TEST_F(MapTest, FullEraseLeavesNoResidue) {
  KeyFrame* first = addPlainKeyFrame(mMap, 0.0);
  KeyFrame* second = addPlainKeyFrame(mMap, 1.0);
  MapPoint* mapPoint = mMap.addMapPoint(Eigen::Vector3d(0.0, 0.0, 1.0));
  ASSERT_TRUE(mMap.addObservation(first, mapPoint, 0));
  ASSERT_TRUE(mMap.addObservation(second, mapPoint, 1));

  ASSERT_TRUE(mMap.eraseMapPoint(mapPoint));
  ASSERT_TRUE(mMap.eraseKeyFrame(first));
  ASSERT_TRUE(mMap.eraseKeyFrame(second));

  EXPECT_TRUE(mMap.empty());
  EXPECT_EQ(mMap.covisibility().edgeCount(), 0U);
  EXPECT_EQ(mMap.covisibility().nodeCount(), 0U);
}

TEST_F(MapTest, RevisionAdvancesOnEveryStructuralChange) {
  const std::uint64_t start = mMap.revision();
  KeyFrame* keyFrame = addPlainKeyFrame(mMap, 0.0);
  const std::uint64_t afterFrame = mMap.revision();
  MapPoint* mapPoint = mMap.addMapPoint(Eigen::Vector3d(0.0, 0.0, 1.0));
  const std::uint64_t afterPoint = mMap.revision();
  (void)mMap.addObservation(keyFrame, mapPoint, 0);
  const std::uint64_t afterObservation = mMap.revision();
  (void)mMap.eraseObservation(keyFrame, mapPoint);
  const std::uint64_t afterEraseObservation = mMap.revision();

  EXPECT_GT(afterFrame, start);
  EXPECT_GT(afterPoint, afterFrame);
  EXPECT_GT(afterObservation, afterPoint);
  EXPECT_GT(afterEraseObservation, afterObservation);
}

TEST_F(MapTest, KeyFrameOrderIsById) {
  addPlainKeyFrame(mMap, 5.0);
  addPlainKeyFrame(mMap, 1.0);
  addPlainKeyFrame(mMap, 3.0);

  const std::vector<const KeyFrame*> frames = mMap.keyFrames();
  ASSERT_EQ(frames.size(), 3U);
  EXPECT_EQ(frames[0]->id(), 1U);
  EXPECT_EQ(frames[1]->id(), 2U);
  EXPECT_EQ(frames[2]->id(), 3U);
}

TEST_F(MapTest, BestCovisibilityKeyFramesExcludesSelfAndHonoursLimit) {
  KeyFrame* center = addPlainKeyFrame(mMap, 0.0);
  KeyFrame* weak = addPlainKeyFrame(mMap, 1.0);
  KeyFrame* strong = addPlainKeyFrame(mMap, 2.0);

  MapPoint* weakPoint = mMap.addMapPoint(Eigen::Vector3d(0.0, 0.0, 1.0));
  ASSERT_TRUE(mMap.addObservation(center, weakPoint, 0));
  ASSERT_TRUE(mMap.addObservation(weak, weakPoint, 1));

  for (int i = 0; i < 3; ++i) {
    MapPoint* point = mMap.addMapPoint(Eigen::Vector3d(0.0, 0.0, 2.0 + i));
    ASSERT_TRUE(mMap.addObservation(center, point, static_cast<std::size_t>(i)));
    ASSERT_TRUE(mMap.addObservation(strong, point, static_cast<std::size_t>(i)));
  }

  const std::vector<const KeyFrame*> best = mMap.bestCovisibilityKeyFrames(center, 1);
  ASSERT_EQ(best.size(), 1U);
  EXPECT_EQ(best[0], strong);
  EXPECT_EQ(mMap.bestCovisibilityKeyFrames(center, 5).size(), 2U);
}

TEST_F(MapTest, KeyFramePoseCanBeUpdated) {
  KeyFrame* keyFrame = addPlainKeyFrame(mMap, 0.0);
  EXPECT_TRUE(utils::isRigidTransform(keyFrame->pose()));

  utils::Mat4 moved = utils::identityTransform();
  moved(0, 3) = 1.5;
  keyFrame->setPose(moved);

  EXPECT_EQ(utils::translationOf(mMap.keyFrame(keyFrame->id())->pose()).x(), 1.5);
}

TEST_F(MapTest, MapPointPositionCanBeUpdated) {
  MapPoint* mapPoint = mMap.addMapPoint(Eigen::Vector3d(0.0, 0.0, 1.0));
  mapPoint->setPosition(Eigen::Vector3d(0.1, 0.2, 3.0));

  EXPECT_EQ(mMap.mapPoint(mapPoint->id())->position(), Eigen::Vector3d(0.1, 0.2, 3.0));
}

TEST_F(MapTest, ObserverIdsAreSortedById) {
  KeyFrame* first = addPlainKeyFrame(mMap, 0.0);
  KeyFrame* second = addPlainKeyFrame(mMap, 1.0);
  MapPoint* mapPoint = mMap.addMapPoint(Eigen::Vector3d(0.0, 0.0, 1.0));
  ASSERT_TRUE(mMap.addObservation(second, mapPoint, 0));
  ASSERT_TRUE(mMap.addObservation(first, mapPoint, 1));

  // 局部建图按这个顺序取共视邻域，顺序必须稳定，不能依赖插入历史。
  const std::vector<std::uint64_t> expected{first->id(), second->id()};
  EXPECT_EQ(observerIds(*mapPoint), expected);
  EXPECT_EQ(observedIds(*first), std::vector<std::uint64_t>{mapPoint->id()});
}

TEST_F(MapTest, MapIsNonCopyable) {
  EXPECT_FALSE(std::is_copy_constructible_v<Map>);
  EXPECT_FALSE(std::is_copy_assignable_v<Map>);
}

}  // namespace
}  // namespace sfc_slam::map
