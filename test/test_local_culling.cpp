#include "mapping/local_culling.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "local_culling_fixture.h"
#include "map/covisibility_graph.h"
#include "map/key_frame.h"
#include "map/map.h"
#include "map/map_point.h"

namespace sfc_slam {
namespace {

using test::buildCullingMap;
using test::cullingErrorOf;
using test::cullingSummaryOf;
using test::CullingHandles;
using test::fullyObservedPlan;
using test::keyFrameIds;
using test::liveObserverCount;
using test::makeTimelineRig;
using test::mapPointIds;
using test::sharedPointCount;
using test::TimelineRig;

// 本文件只管「地图真的被改对了吗」：统计、摘点、摘帧、流水线顺序。
// 纯判据与配置校验在 test_local_culling_decisions.cpp。

constexpr std::size_t kFrameCount = 5;
constexpr std::size_t kPointCount = 24;
constexpr double kFrameStepMeters = 0.15;

mapping::LocalCullingConfig defaultConfig() { return mapping::LocalCullingConfig{}; }

/// 把 minKeyFrameObservations 压到 1，便于用少量点构造比例相关的用例。
mapping::LocalCullingConfig smallRatioConfig() {
  mapping::LocalCullingConfig config;
  config.minKeyFrameObservations = 1;
  return config;
}

/// 观测计划里出现过的最大点下标加一，保证场景只造真正用得上的点。
std::size_t referencedPointCount(const std::vector<std::vector<std::size_t>>& plan) {
  std::size_t highest = 0;
  for (const std::vector<std::size_t>& row : plan) {
    for (const std::size_t index : row) {
      highest = std::max(highest, index + 1);
    }
  }
  return highest == 0 ? 1 : highest;
}

struct CullingHarness {
  TimelineRig rig;
  map::Map map;
  CullingHandles handles;
  std::vector<std::uint64_t> frameIds;
  std::vector<std::uint64_t> pointIds;

  explicit CullingHarness(const std::vector<std::vector<std::size_t>>& plan,
                          std::size_t frameCount = kFrameCount)
      : rig(makeTimelineRig(frameCount, referencedPointCount(plan), kFrameStepMeters)) {
    handles = buildCullingMap(map, rig, plan);
    for (const map::KeyFrame* frame : handles.frames) {
      frameIds.push_back(frame->id());
    }
    for (const map::MapPoint* mapPoint : handles.points) {
      pointIds.push_back(mapPoint->id());
    }
  }

  [[nodiscard]] map::KeyFrame& frame(std::size_t index) const { return *handles.frames[index]; }
  [[nodiscard]] map::MapPoint& point(std::size_t index) const { return *handles.points[index]; }
  [[nodiscard]] map::KeyFrame& current() const { return *handles.frames.back(); }
  [[nodiscard]] const map::Map& constMap() const { return map; }
  [[nodiscard]] bool survived(std::uint64_t id) const { return map.keyFrame(id) != nullptr; }
};

// ---------------------------------------------------------------------------
// 统计：inspectKeyFrame
// ---------------------------------------------------------------------------

TEST(LocalCullingInspect, CountsEveryLivePoint) {
  CullingHarness harness(fullyObservedPlan(3, 4), 3);
  const mapping::KeyFrameCullingInput input = mapping::inspectKeyFrame(harness.frame(0), smallRatioConfig());
  EXPECT_EQ(input.observedMapPoints, 4u);
  EXPECT_EQ(input.redundantMapPoints, 4u);
  EXPECT_FALSE(input.isBad);
  EXPECT_FALSE(input.isCurrentKeyFrame) << "本函数不知道谁是当前帧，标记留给调用方";
}

TEST(LocalCullingInspect, SkipsBadPoints) {
  CullingHarness harness(fullyObservedPlan(3, 4), 3);
  harness.point(0).setBad();
  EXPECT_EQ(mapping::inspectKeyFrame(harness.frame(0), smallRatioConfig()).observedMapPoints, 3u)
      << "坏点正要被摘掉，算进分母会让冗余比例虚低";
}

TEST(LocalCullingInspect, RedundantCountFollowsThreshold) {
  // 前两帧只观测前 2 个点，其余帧观测全部 4 个点：前 2 个点有 5 个观测者，后 2 个只有 3 个。
  std::vector<std::vector<std::size_t>> plan(kFrameCount, std::vector<std::size_t>{0, 1, 2, 3});
  plan[0] = {0, 1};
  plan[1] = {0, 1};
  CullingHarness harness(plan);
  mapping::LocalCullingConfig strict;
  strict.minKeyFrameObservations = 1;
  strict.redundantObservationThreshold = 5;
  const mapping::KeyFrameCullingInput strictInput = mapping::inspectKeyFrame(harness.frame(2), strict);
  EXPECT_EQ(strictInput.observedMapPoints, 4u);
  EXPECT_EQ(strictInput.redundantMapPoints, 2u) << "只有前两个点达到了 5 个观测者";
  EXPECT_EQ(mapping::inspectKeyFrame(harness.frame(2), smallRatioConfig()).redundantMapPoints, 4u)
      << "阈值 3 时四个点都算充分约束";
}

TEST(LocalCullingInspect, SkipsBadObserversWhenCountingSupport) {
  CullingHarness harness(fullyObservedPlan(3, 2), 3);
  harness.frame(2).setBad();
  EXPECT_EQ(liveObserverCount(harness.point(0)), 2u) << "坏帧不再贡献约束，不算进支撑度";
}

// ---------------------------------------------------------------------------
// 摘地图点
// ---------------------------------------------------------------------------

TEST(LocalCullingPoints, RemovesPointsBelowMinimumObservations) {
  // 点 0 只被第 0 帧观测，点 1 被前两帧观测，点 2、3 被全部三帧观测。
  const std::vector<std::vector<std::size_t>> plan = {{0, 1, 2, 3}, {1, 2, 3}, {2, 3}};
  CullingHarness harness(plan, 3);
  ASSERT_EQ(harness.pointIds.size(), 4u);
  const mapping::CullingOutcome outcome = mapping::cullMapPoints(harness.map);
  const mapping::CullingSummary* summary = cullingSummaryOf(outcome);
  ASSERT_NE(summary, nullptr);
  ASSERT_EQ(summary->removedMapPointIds.size(), 1u);
  EXPECT_EQ(summary->removedMapPointIds.front(), harness.pointIds[0]);
  EXPECT_EQ(summary->examinedMapPoints, 4u);
  EXPECT_EQ(harness.constMap().mapPointCount(), 3u);
  EXPECT_EQ(harness.constMap().mapPoint(harness.pointIds[0]), nullptr) << "摘除后编号必须查不到";
}

TEST(LocalCullingPoints, KeepsPointsAtMinimumObservations) {
  // 边界：恰好 minObservationsPerPoint 个观测者的点必须留下，判据是「少于」而不是「不多于」。
  const std::vector<std::vector<std::size_t>> plan = {{0, 1}, {1}};
  CullingHarness harness(plan, 2);
  const mapping::CullingOutcome outcome = mapping::cullMapPoints(harness.map);
  const mapping::CullingSummary* summary = cullingSummaryOf(outcome);
  ASSERT_NE(summary, nullptr);
  ASSERT_EQ(summary->removedMapPointIds.size(), 1u) << "只有点 0 掉到 1 个观测者";
  EXPECT_EQ(summary->removedMapPointIds.front(), harness.pointIds[0]);
  EXPECT_EQ(harness.constMap().mapPointCount(), 1u);
}

TEST(LocalCullingPoints, IgnoresObservationsFromBadKeyFrames) {
  CullingHarness harness({{0, 1}, {0, 1}}, 2);
  harness.frame(1).setBad();
  const mapping::CullingOutcome outcome = mapping::cullMapPoints(harness.map);
  const mapping::CullingSummary* summary = cullingSummaryOf(outcome);
  ASSERT_NE(summary, nullptr);
  EXPECT_EQ(summary->removedMapPointIds.size(), 2u) << "坏帧的观测不算，两个点都只剩 1 个真实观测者";
}

TEST(LocalCullingPoints, DoesNotTouchMapWhenNothingQualifies) {
  CullingHarness harness(fullyObservedPlan(kFrameCount, 6));
  const std::uint64_t revisionBefore = harness.constMap().revision();
  const mapping::CullingOutcome outcome = mapping::cullMapPoints(harness.map, defaultConfig());
  const mapping::CullingSummary* summary = cullingSummaryOf(outcome);
  ASSERT_NE(summary, nullptr);
  EXPECT_TRUE(summary->removedMapPointIds.empty());
  EXPECT_EQ(harness.constMap().revision(), revisionBefore) << "没有结构变化就不该推进版本号";
}

TEST(LocalCullingPoints, AdvancesRevisionOnEveryRemoval) {
  CullingHarness harness({{0}, {}}, 2);
  const std::uint64_t revisionBefore = harness.constMap().revision();
  const mapping::CullingOutcome outcome = mapping::cullMapPoints(harness.map);
  ASSERT_NE(cullingSummaryOf(outcome), nullptr);
  EXPECT_GT(harness.constMap().revision(), revisionBefore);
}

// ---------------------------------------------------------------------------
// 摘关键帧
// ---------------------------------------------------------------------------

TEST(LocalCullingFrames, RemovesFullyRedundantNeighbour) {
  CullingHarness harness(fullyObservedPlan(kFrameCount, kPointCount));
  const std::uint64_t currentId = harness.current().id();
  const mapping::CullingOutcome outcome = mapping::cullKeyFrames(harness.map, harness.current());
  const mapping::CullingSummary* summary = cullingSummaryOf(outcome);
  ASSERT_NE(summary, nullptr);
  EXPECT_EQ(summary->removedKeyFrameIds, std::vector<std::uint64_t>(harness.frameIds.begin(), harness.frameIds.end() - 1))
      << "除当前帧外全部冗余，全部摘掉";
  EXPECT_EQ(harness.constMap().keyFrameCount(), 1u);
  EXPECT_TRUE(harness.survived(currentId));
}

TEST(LocalCullingFrames, KeepsCurrentKeyFrame) {
  CullingHarness harness(fullyObservedPlan(kFrameCount, kPointCount));
  const std::uint64_t currentId = harness.current().id();
  const mapping::CullingOutcome outcome = mapping::cullKeyFrames(harness.map, harness.current());
  ASSERT_NE(cullingSummaryOf(outcome), nullptr);
  const map::KeyFrame* current = harness.constMap().keyFrame(currentId);
  ASSERT_NE(current, nullptr);
  EXPECT_FALSE(current->isBad());
}

TEST(LocalCullingFrames, KeepsFrameWithUniquePoints) {
  // 第 2 帧额外观测只有它看得到的点 3，冗余比例被压到 3/4。
  std::vector<std::vector<std::size_t>> plan(kFrameCount, std::vector<std::size_t>{0, 1, 2});
  plan[2].push_back(3);
  CullingHarness harness(plan);
  const std::uint64_t uniqueFrameId = harness.frameIds[2];
  const mapping::CullingOutcome outcome = mapping::cullKeyFrames(harness.map, harness.frame(0), smallRatioConfig());
  const mapping::CullingSummary* summary = cullingSummaryOf(outcome);
  ASSERT_NE(summary, nullptr);
  EXPECT_TRUE(harness.survived(uniqueFrameId)) << "有点只被这一帧观测，摘掉就永久丢了这部分约束";
  EXPECT_EQ(harness.constMap().keyFrameCount(), 2u) << "只留下当前帧和这一帧";
}

TEST(LocalCullingFrames, HonoursCovisibleLimit) {
  CullingHarness harness(fullyObservedPlan(kFrameCount, kPointCount));
  mapping::LocalCullingConfig config;
  config.maxCovisibleKeyFrames = 1;
  const mapping::CullingOutcome outcome = mapping::cullKeyFrames(harness.map, harness.current(), config);
  const mapping::CullingSummary* summary = cullingSummaryOf(outcome);
  ASSERT_NE(summary, nullptr);
  EXPECT_EQ(summary->examinedKeyFrames, 1u) << "上限 1 只检查最近的一个邻居";
}

TEST(LocalCullingFrames, RejectsForeignCurrentKeyFrame) {
  CullingHarness harness(fullyObservedPlan(3, 6), 3);
  map::Map stranger;
  const TimelineRig other = makeTimelineRig(2, 6, kFrameStepMeters);
  map::KeyFrame* foreign =
      stranger.addKeyFrame(0.0, other.truthPoses[0], other.frameFeatures[0], cv::Mat(), &other.camera);
  const mapping::CullingOutcome outcome = mapping::cullKeyFrames(harness.map, *foreign);
  const mapping::CullingError* error = cullingErrorOf(outcome);
  ASSERT_NE(error, nullptr);
  EXPECT_EQ(error->code, mapping::CullingErrorCode::kInvalidInput);
  EXPECT_NE(error->describe().find("不属于这张地图"), std::string::npos);
}

TEST(LocalCullingFrames, RejectsInvalidConfigBeforeTouchingMap) {
  CullingHarness harness(fullyObservedPlan(3, 6), 3);
  const std::uint64_t revisionBefore = harness.constMap().revision();
  mapping::LocalCullingConfig config;
  config.maxCovisibleKeyFrames = 0;
  const mapping::CullingOutcome outcome = mapping::cullKeyFrames(harness.map, harness.frame(0), config);
  const mapping::CullingError* error = cullingErrorOf(outcome);
  ASSERT_NE(error, nullptr);
  EXPECT_EQ(error->code, mapping::CullingErrorCode::kInvalidConfig);
  EXPECT_EQ(harness.constMap().revision(), revisionBefore);
}

// ---------------------------------------------------------------------------
// 主入口：顺序与整体一致性
// ---------------------------------------------------------------------------

TEST(LocalCullingPipeline, CullsPointsThenFrames) {
  // 点 0 只有第 0 帧观测——摘点时它该消失；摘完点之后第 0 帧只剩与别人共享的点，
  // 于是它才够格被判冗余。顺序反过来，第 0 帧会因为「有独有点」被保留。
  std::vector<std::vector<std::size_t>> plan(kFrameCount, std::vector<std::size_t>{1, 2, 3});
  plan[0].push_back(0);
  CullingHarness harness(plan);
  const std::uint64_t weakFrameId = harness.frameIds[0];
  const mapping::CullingOutcome outcome = mapping::cullLocalMap(harness.map, harness.current(), smallRatioConfig());
  const mapping::CullingSummary* summary = cullingSummaryOf(outcome);
  ASSERT_NE(summary, nullptr);
  ASSERT_EQ(summary->removedMapPointIds.size(), 1u);
  ASSERT_EQ(summary->removedMapPointIds.front(), harness.pointIds[0]);
  EXPECT_NE(std::find(summary->removedKeyFrameIds.begin(), summary->removedKeyFrameIds.end(), weakFrameId),
            summary->removedKeyFrameIds.end())
      << "先摘点之后第 0 帧才是冗余的";
  EXPECT_FALSE(harness.survived(weakFrameId));
}

TEST(LocalCullingPipeline, LeavesNoUnderConstrainedPointsAfterPointPass) {
  std::vector<std::vector<std::size_t>> plan = fullyObservedPlan(kFrameCount, kPointCount);
  plan[3].push_back(kPointCount);  // 点 24 只被第 3 帧看到
  CullingHarness harness(plan);
  ASSERT_EQ(harness.pointIds.size(), kPointCount + 1);

  const mapping::CullingOutcome outcome = mapping::cullMapPoints(harness.map);
  const mapping::CullingSummary* summary = cullingSummaryOf(outcome);
  ASSERT_NE(summary, nullptr);
  EXPECT_EQ(summary->removedMapPointIds.size(), 1u);
  EXPECT_EQ(summary->removedMapPointIds.front(), harness.pointIds[kPointCount]);
  for (const map::MapPoint* mapPoint : harness.constMap().mapPoints()) {
    EXPECT_GE(liveObserverCount(*mapPoint), defaultConfig().minObservationsPerPoint)
        << "点 " << mapPoint->id() << " 仍然欠约束，说明摘点没有跑到底";
  }
}

TEST(LocalCullingPipeline, UnderConstrainedPointsReturnAfterFramePass) {
  // 一轮完整剔除只保证每一步的判据成立，不保证最终每个点都有两个观测者：
  // 摘掉独有点之后，只剩该点观测者的帧也会变冗余并被摘掉，共享点的观测者数随之下降。
  // 这条用例把这个已知行为钉住，避免有人以为它是一次到位的收敛过程。
  std::vector<std::vector<std::size_t>> plan = fullyObservedPlan(kFrameCount, kPointCount);
  plan[3].push_back(kPointCount);
  CullingHarness harness(plan);
  const mapping::CullingOutcome outcome = mapping::cullLocalMap(harness.map, harness.current());
  const mapping::CullingSummary* summary = cullingSummaryOf(outcome);
  ASSERT_NE(summary, nullptr);
  EXPECT_EQ(summary->removedMapPointIds.size(), 1u);
  EXPECT_EQ(harness.constMap().mapPoint(harness.pointIds[kPointCount]), nullptr)
      << "独有点必须整条摘掉，而不是留在地图里等下一轮";

  // 第二轮摘点才是收敛步：把所有掉到 1 个观测者的点清掉。
  const mapping::CullingOutcome second = mapping::cullMapPoints(harness.map);
  ASSERT_NE(cullingSummaryOf(second), nullptr);
  for (const map::MapPoint* mapPoint : harness.constMap().mapPoints()) {
    EXPECT_GE(liveObserverCount(*mapPoint), defaultConfig().minObservationsPerPoint)
        << "第二轮之后点 " << mapPoint->id() << " 仍欠约束";
  }
}

TEST(LocalCullingPipeline, LeavesMapAndCovisibilityConsistent) {
  // 帧 0..3 全互见点 0..23；点 24..28 只被帧 2、3 看到，让这两帧的冗余比例落到阈值以下。
  std::vector<std::vector<std::size_t>> plan(kFrameCount, std::vector<std::size_t>{});
  for (std::size_t frame = 0; frame < kFrameCount; ++frame) {
    for (std::size_t point = 0; point < kPointCount; ++point) {
      plan[frame].push_back(point);
    }
  }
  for (std::size_t extra = kPointCount; extra < kPointCount + 5; ++extra) {
    plan[2].push_back(extra);
    plan[3].push_back(extra);
  }
  CullingHarness harness(plan);
  const mapping::CullingOutcome outcome = mapping::cullLocalMap(harness.map, harness.frame(0));
  const mapping::CullingSummary* summary = cullingSummaryOf(outcome);
  ASSERT_NE(summary, nullptr);
  EXPECT_EQ(harness.constMap().keyFrameCount(), 3u) << "留下当前帧与两个观测独有的帧";

  std::size_t expectedEdges = 0;
  const std::vector<const map::KeyFrame*> survivors = harness.constMap().keyFrames();
  for (std::size_t left = 0; left < survivors.size(); ++left) {
    for (std::size_t right = left + 1; right < survivors.size(); ++right) {
      const int weight = harness.constMap().covisibility().weight(survivors[left], survivors[right]);
      const int shared = static_cast<int>(sharedPointCount(*survivors[left], *survivors[right]));
      EXPECT_EQ(weight, shared) << "共视权重必须等于真实共享点数";
      if (shared > 0) {
        ++expectedEdges;
      }
    }
  }
  EXPECT_EQ(harness.constMap().covisibility().edgeCount(), expectedEdges);

  for (const map::KeyFrame* frame : survivors) {
    for (const map::CovisibilityGraph::Neighbor& neighbour : harness.constMap().covisibility().neighbors(frame)) {
      ASSERT_NE(harness.constMap().keyFrame(neighbour.first->id()), nullptr) << "邻接表里残留了已摘除的帧";
    }
  }
  EXPECT_LE(harness.constMap().covisibility().nodeCount(), survivors.size());

  for (const map::MapPoint* mapPoint : harness.constMap().mapPoints()) {
    for (const map::KeyFrame* observer : mapPoint->observingKeyFrames()) {
      ASSERT_NE(harness.constMap().keyFrame(observer->id()), nullptr) << "点仍挂着已摘除的帧";
    }
  }
}

TEST(LocalCullingPipeline, SmallMapIsAnoOp) {
  // 两帧各只看到 4 个点，低于默认的 minKeyFrameObservations（20），冗余比例没有统计意义，
  // 于是闸门不放行——点太少时宁可不动地图。
  CullingHarness harness(fullyObservedPlan(2, 4), 2);
  const std::uint64_t revisionBefore = harness.constMap().revision();
  const mapping::CullingOutcome outcome = mapping::cullLocalMap(harness.map, harness.frame(0));
  const mapping::CullingSummary* summary = cullingSummaryOf(outcome);
  ASSERT_NE(summary, nullptr);
  EXPECT_TRUE(summary->removedMapPointIds.empty());
  EXPECT_TRUE(summary->removedKeyFrameIds.empty());
  EXPECT_EQ(harness.constMap().revision(), revisionBefore) << "没有任何结构变化";
  EXPECT_EQ(harness.constMap().keyFrameCount(), 2u);
}

}  // namespace
}  // namespace sfc_slam
