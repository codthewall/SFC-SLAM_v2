#include "map/covisibility_graph.h"

#include <gtest/gtest.h>

#include <memory>
#include <vector>

#include "map/key_frame.h"
#include "utils/se3.h"

namespace sfc_slam::map {
namespace {

/**
 * @brief 测试用的关键帧工厂。
 *
 * 共视图只用到关键帧的地址与编号，所以这里用最小构造（空特征、空深度、
 * 无相机）就能造出合法对象，不必真的跑一次特征提取。
 */
std::unique_ptr<KeyFrame> makeKeyFrame(std::uint64_t id) {
  return std::make_unique<KeyFrame>(id, 0.0, utils::identityTransform(),
                                    features::Features{}, cv::Mat{}, nullptr);
}

/// 从邻居列表里抽出指针序列，便于断言顺序。
std::vector<const KeyFrame*> pointersOf(const std::vector<CovisibilityGraph::Neighbor>& neighbors) {
  std::vector<const KeyFrame*> pointers;
  pointers.reserve(neighbors.size());
  for (const auto& [keyFrame, weight] : neighbors) {
    pointers.push_back(keyFrame);
  }
  return pointers;
}

class CovisibilityGraphTest : public ::testing::Test {
 protected:
  std::unique_ptr<KeyFrame> mFirst = makeKeyFrame(1);
  std::unique_ptr<KeyFrame> mSecond = makeKeyFrame(2);
  std::unique_ptr<KeyFrame> mThird = makeKeyFrame(3);
  std::unique_ptr<KeyFrame> mFourth = makeKeyFrame(4);
  CovisibilityGraph mGraph;
};

TEST_F(CovisibilityGraphTest, EmptyGraphHasNoEdges) {
  EXPECT_EQ(mGraph.edgeCount(), 0U);
  EXPECT_EQ(mGraph.nodeCount(), 0U);
  EXPECT_EQ(mGraph.weight(mFirst.get(), mSecond.get()), 0);
  EXPECT_FALSE(mGraph.hasEdge(mFirst.get(), mSecond.get()));
  EXPECT_TRUE(mGraph.neighbors(mFirst.get()).empty());
}

TEST_F(CovisibilityGraphTest, AddWeightCreatesSymmetricEdge) {
  mGraph.addWeight(mFirst.get(), mSecond.get(), 3);

  EXPECT_EQ(mGraph.weight(mFirst.get(), mSecond.get()), 3);
  EXPECT_EQ(mGraph.weight(mSecond.get(), mFirst.get()), 3);
  EXPECT_EQ(mGraph.edgeCount(), 1U);
  EXPECT_EQ(mGraph.nodeCount(), 2U);
}

TEST_F(CovisibilityGraphTest, AccumulatesWeightAcrossCalls) {
  mGraph.addWeight(mFirst.get(), mSecond.get(), 2);
  mGraph.addWeight(mFirst.get(), mSecond.get(), 5);

  EXPECT_EQ(mGraph.weight(mFirst.get(), mSecond.get()), 7);
  EXPECT_EQ(mGraph.edgeCount(), 1U);
}

TEST_F(CovisibilityGraphTest, WeightDroppingToZeroRemovesEdge) {
  mGraph.addWeight(mFirst.get(), mSecond.get(), 4);
  mGraph.addWeight(mFirst.get(), mSecond.get(), -4);

  EXPECT_EQ(mGraph.weight(mFirst.get(), mSecond.get()), 0);
  EXPECT_FALSE(mGraph.hasEdge(mFirst.get(), mSecond.get()));
  EXPECT_EQ(mGraph.edgeCount(), 0U);
  // 节点也随之摘掉：留着权重为 0 的节点会让 nodeCount 变成不可断言的数量。
  EXPECT_EQ(mGraph.nodeCount(), 0U);
}

TEST_F(CovisibilityGraphTest, NegativeWeightIsClampedToNoEdge) {
  mGraph.addWeight(mFirst.get(), mSecond.get(), -3);

  EXPECT_EQ(mGraph.weight(mFirst.get(), mSecond.get()), 0);
  EXPECT_EQ(mGraph.nodeCount(), 0U);
}

TEST_F(CovisibilityGraphTest, SelfEdgeIsIgnored) {
  mGraph.addWeight(mFirst.get(), mFirst.get(), 5);

  EXPECT_EQ(mGraph.edgeCount(), 0U);
  EXPECT_EQ(mGraph.nodeCount(), 0U);
  EXPECT_TRUE(mGraph.neighbors(mFirst.get()).empty());
}

TEST_F(CovisibilityGraphTest, NullPointersAreIgnored) {
  mGraph.addWeight(nullptr, mSecond.get(), 3);
  mGraph.addWeight(mFirst.get(), nullptr, 3);
  mGraph.addWeight(nullptr, nullptr, 3);

  EXPECT_EQ(mGraph.edgeCount(), 0U);
  EXPECT_EQ(mGraph.weight(nullptr, mSecond.get()), 0);
}

TEST_F(CovisibilityGraphTest, ZeroDeltaIsNoOp) {
  mGraph.addWeight(mFirst.get(), mSecond.get(), 0);

  EXPECT_EQ(mGraph.edgeCount(), 0U);
  EXPECT_EQ(mGraph.nodeCount(), 0U);
}

TEST_F(CovisibilityGraphTest, NeighborsSortedByWeightThenById) {
  // 权重：1-2 = 5，1-3 = 5，1-4 = 9。并列的 2、3 必须按编号升序。
  mGraph.addWeight(mFirst.get(), mSecond.get(), 5);
  mGraph.addWeight(mFirst.get(), mThird.get(), 5);
  mGraph.addWeight(mFirst.get(), mFourth.get(), 9);

  const std::vector<CovisibilityGraph::Neighbor> neighbors = mGraph.neighbors(mFirst.get());
  ASSERT_EQ(neighbors.size(), 3U);
  EXPECT_EQ(neighbors[0].first, mFourth.get());
  EXPECT_EQ(neighbors[0].second, 9);
  EXPECT_EQ(neighbors[1].first, mSecond.get());
  EXPECT_EQ(neighbors[1].second, 5);
  EXPECT_EQ(neighbors[2].first, mThird.get());
  EXPECT_EQ(neighbors[2].second, 5);
}

TEST_F(CovisibilityGraphTest, BestNeighborsRespectsMaxCount) {
  mGraph.addWeight(mFirst.get(), mSecond.get(), 5);
  mGraph.addWeight(mFirst.get(), mThird.get(), 7);
  mGraph.addWeight(mFirst.get(), mFourth.get(), 9);

  const std::vector<CovisibilityGraph::Neighbor> best = mGraph.bestNeighbors(mFirst.get(), 2);
  ASSERT_EQ(best.size(), 2U);
  EXPECT_EQ(best[0].first, mFourth.get());
  EXPECT_EQ(best[1].first, mThird.get());
}

TEST_F(CovisibilityGraphTest, BestNeighborsWithZeroCountReturnsEmpty) {
  mGraph.addWeight(mFirst.get(), mSecond.get(), 5);

  EXPECT_TRUE(mGraph.bestNeighbors(mFirst.get(), 0).empty());
}

TEST_F(CovisibilityGraphTest, BestNeighborsOfUnknownNodeReturnsEmpty) {
  EXPECT_TRUE(mGraph.bestNeighbors(mFirst.get(), 3).empty());
  EXPECT_TRUE(mGraph.bestNeighbors(nullptr, 3).empty());
}

TEST_F(CovisibilityGraphTest, EraseKeyFrameRemovesAllItsEdges) {
  mGraph.addWeight(mFirst.get(), mSecond.get(), 5);
  mGraph.addWeight(mFirst.get(), mThird.get(), 3);
  mGraph.addWeight(mSecond.get(), mThird.get(), 1);
  ASSERT_EQ(mGraph.edgeCount(), 3U);

  mGraph.eraseKeyFrame(mFirst.get());

  EXPECT_EQ(mGraph.weight(mFirst.get(), mSecond.get()), 0);
  EXPECT_EQ(mGraph.weight(mFirst.get(), mThird.get()), 0);
  // 不相干的边保留下来。
  EXPECT_EQ(mGraph.weight(mSecond.get(), mThird.get()), 1);
  EXPECT_EQ(mGraph.edgeCount(), 1U);
  EXPECT_EQ(mGraph.nodeCount(), 2U);
}

TEST_F(CovisibilityGraphTest, EraseUnknownKeyFrameIsNoOp) {
  mGraph.addWeight(mFirst.get(), mSecond.get(), 5);

  mGraph.eraseKeyFrame(mThird.get());
  mGraph.eraseKeyFrame(nullptr);

  EXPECT_EQ(mGraph.edgeCount(), 1U);
  EXPECT_EQ(mGraph.nodeCount(), 2U);
}

TEST_F(CovisibilityGraphTest, EraseIsIdempotent) {
  mGraph.addWeight(mFirst.get(), mSecond.get(), 5);
  mGraph.eraseKeyFrame(mFirst.get());
  mGraph.eraseKeyFrame(mFirst.get());

  EXPECT_EQ(mGraph.edgeCount(), 0U);
  EXPECT_EQ(mGraph.nodeCount(), 0U);
}

TEST_F(CovisibilityGraphTest, AddBackAfterDropRestoresEdge) {
  mGraph.addWeight(mFirst.get(), mSecond.get(), 3);
  mGraph.addWeight(mFirst.get(), mSecond.get(), -3);
  mGraph.addWeight(mFirst.get(), mSecond.get(), 2);

  EXPECT_EQ(mGraph.weight(mFirst.get(), mSecond.get()), 2);
  EXPECT_EQ(mGraph.edgeCount(), 1U);
  EXPECT_EQ(mGraph.nodeCount(), 2U);
}

TEST_F(CovisibilityGraphTest, StarGraphCountsMatchHandComputation) {
  // 以 mFirst 为中心连 3 条边，另加 2-3 一条非中心边。
  mGraph.addWeight(mFirst.get(), mSecond.get(), 1);
  mGraph.addWeight(mFirst.get(), mThird.get(), 1);
  mGraph.addWeight(mFirst.get(), mFourth.get(), 1);
  mGraph.addWeight(mSecond.get(), mThird.get(), 1);

  EXPECT_EQ(mGraph.edgeCount(), 4U);
  EXPECT_EQ(mGraph.nodeCount(), 4U);
  EXPECT_EQ(mGraph.neighbors(mFirst.get()).size(), 3U);
  EXPECT_EQ(mGraph.neighbors(mSecond.get()).size(), 2U);
  EXPECT_EQ(mGraph.neighbors(mFourth.get()).size(), 1U);
}

TEST_F(CovisibilityGraphTest, NeighborsAreDeterministicAcrossInsertionOrder) {
  // 同样的权重，先连 4 再连 2 与反过来连，邻居顺序必须一致。
  CovisibilityGraph forward;
  forward.addWeight(mFirst.get(), mFourth.get(), 2);
  forward.addWeight(mFirst.get(), mSecond.get(), 2);

  CovisibilityGraph backward;
  backward.addWeight(mFirst.get(), mSecond.get(), 2);
  backward.addWeight(mFirst.get(), mFourth.get(), 2);

  EXPECT_EQ(pointersOf(forward.neighbors(mFirst.get())),
            pointersOf(backward.neighbors(mFirst.get())));
}

}  // namespace
}  // namespace sfc_slam::map
