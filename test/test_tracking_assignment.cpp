/**
 * @file test_tracking_assignment.cpp
 * @brief 投影匹配的判据与分配：比值检验、最近/次近邻、按距离统一分配。
 *
 * 为什么单独一个文件：这些断言测的是「谁和谁配对」，不涉及 PnP 与 BA。
 * 混在 test_tracker.cpp 里时，一旦失败就分不清是配对错了还是求解错了
 * （R-002 的子主题拆分）。
 */

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include <Eigen/Core>
#include <gtest/gtest.h>
#include <opencv2/core.hpp>

#include "camera/camera.h"
#include "features/feature_extractor.h"
#include "map/key_frame.h"
#include "map/map.h"
#include "map/map_point.h"
#include "tracking/projection_match.h"
#include "tracking/tracker.h"

#include "synthetic_geometry.h"
#include "tracker_fixture.h"

namespace sfc_slam::test {
namespace {

using tracking::detail::MatchContext;
using tracking::detail::RadiusMatch;

/// 造一行描述子：先取确定性的第 seed 个描述子，再按 bitFlips 翻转低位。
///
/// 翻转位数直接就是 Hamming 距离，因此「最近邻 / 次近邻差几位」可以在测试里
/// 精确指定，不必依赖随机描述子碰巧接近。
cv::Mat flippedDescriptor(std::size_t seed, int bitFlips) {
  cv::Mat row = descriptorRow(seed);
  for (int bit = 0; bit < bitFlips; ++bit) {
    const int index = bit / 8;
    row.at<unsigned char>(0, index) ^= static_cast<unsigned char>(1u << (bit % 8));
  }
  return row;
}

/// 造一帧特征：像素与描述子逐条给出（本文件要精确控制两者）。
features::Features makeFeatures(const std::vector<Eigen::Vector2d>& pixels,
                                const std::vector<cv::Mat>& descriptors) {
  features::Features features;
  features.keyPoints.reserve(pixels.size());
  for (const Eigen::Vector2d& pixel : pixels) {
    features::KeyPoint keyPoint;
    keyPoint.pixel = pixel;
    features.keyPoints.push_back(keyPoint);
  }
  features.descriptors = cv::Mat(static_cast<int>(descriptors.size()), kDescriptorBytes, CV_8U);
  for (std::size_t index = 0; index < descriptors.size(); ++index) {
    descriptors[index].copyTo(features.descriptors.row(static_cast<int>(index)));
  }
  return features;
}

/// 拼一个匹配上下文（半径按像素给出，内部存平方）。
MatchContext makeContext(const features::Features& features, double radiusPixels,
                         int maxDistance = 64) {
  MatchContext context;
  context.features = &features;
  context.radiusSquared = radiusPixels * radiusPixels;
  context.maxDistance = maxDistance;
  return context;
}

// ---------------------------------------------------------------------------
// 最近邻 / 次近邻
// ---------------------------------------------------------------------------

TEST(TrackingAssignment, 半径内取最近邻并给出次近邻距离) {
  const features::Features features =
      makeFeatures({{100.0, 100.0}, {105.0, 100.0}, {300.0, 100.0}},
                   {flippedDescriptor(0, 8), flippedDescriptor(0, 3), flippedDescriptor(0, 0)});
  const MatchContext context = makeContext(features, 20.0);

  const std::optional<RadiusMatch> match =
      tracking::detail::findRadiusMatch(context, descriptorRow(0), Eigen::Vector2d(100.0, 100.0));
  ASSERT_TRUE(match.has_value());
  // 8 位 > 3 位，所以次近邻是索引 1；索引 2 距投影 200 像素，不在半径内。
  EXPECT_EQ(match->index, 1u);
  EXPECT_EQ(match->bestDistance, 3);
  EXPECT_EQ(match->secondDistance, 8);
}

TEST(TrackingAssignment, 半径内只有一个候选时次近邻为无穷大) {
  const features::Features features = makeFeatures({{100.0, 100.0}}, {flippedDescriptor(0, 3)});
  const MatchContext context = makeContext(features, 20.0);

  const std::optional<RadiusMatch> match =
      tracking::detail::findRadiusMatch(context, descriptorRow(0), Eigen::Vector2d(100.0, 100.0));
  ASSERT_TRUE(match.has_value());
  EXPECT_EQ(match->bestDistance, 3);
  EXPECT_EQ(match->secondDistance, std::numeric_limits<int>::max());
}

TEST(TrackingAssignment, 半径内无候选返回空) {
  const features::Features features = makeFeatures({{400.0, 400.0}}, {flippedDescriptor(0, 0)});
  const MatchContext context = makeContext(features, 20.0);

  EXPECT_FALSE(
      tracking::detail::findRadiusMatch(context, descriptorRow(0), Eigen::Vector2d(100.0, 100.0))
          .has_value());
}

TEST(TrackingAssignment, 最近邻距离超过上限时返回空) {
  const features::Features features = makeFeatures({{100.0, 100.0}}, {flippedDescriptor(0, 30)});
  const MatchContext context = makeContext(features, 20.0, /*maxDistance=*/20);

  EXPECT_FALSE(
      tracking::detail::findRadiusMatch(context, descriptorRow(0), Eigen::Vector2d(100.0, 100.0))
          .has_value());
}

// ---------------------------------------------------------------------------
// Lowe 比值检验
// ---------------------------------------------------------------------------

TEST(TrackingAssignment, 比值检验在歧义时否决) {
  RadiusMatch match;
  match.bestDistance = 50;
  match.secondDistance = 60;
  // 50 > 0.75 * 60 = 45：最近邻只差 10 位，说明纹理里有另一个同样像的候选。
  EXPECT_FALSE(tracking::detail::passesRatioTest(match, 0.75));
}

TEST(TrackingAssignment, 比值检验在差距明显时通过) {
  RadiusMatch match;
  match.bestDistance = 40;
  match.secondDistance = 60;
  // 40 <= 45：最近邻明显更近，认下这条对应。
  EXPECT_TRUE(tracking::detail::passesRatioTest(match, 0.75));
}

TEST(TrackingAssignment, 比值检验关闭时恒通过) {
  RadiusMatch match;
  match.bestDistance = 50;
  match.secondDistance = 50;
  EXPECT_TRUE(tracking::detail::passesRatioTest(match, 0.0));
  EXPECT_TRUE(tracking::detail::passesRatioTest(match, -1.0));
}

TEST(TrackingAssignment, 无次近邻时比值检验通过) {
  RadiusMatch match;
  match.bestDistance = 40;
  match.secondDistance = std::numeric_limits<int>::max();
  EXPECT_TRUE(tracking::detail::passesRatioTest(match, 0.75));
}

// ---------------------------------------------------------------------------
// 端到端：按距离统一分配
// ---------------------------------------------------------------------------

/// 一套「地图点 → 参考帧特征 → 当前帧特征」完全可控的场景。
struct AssignmentScene {
  camera::PinholeRgbdCamera camera = makeCamera();
  map::Map map;
  map::KeyFrame* reference = nullptr;
  features::Features current;
};

/// 世界点：在参考帧（单位位姿）前方 2 米处铺开，避免共线导致 PnP 退化。
std::vector<Eigen::Vector3d> gridPoints(int columns, int rows) {
  std::vector<Eigen::Vector3d> points;
  for (int row = 0; row < rows; ++row) {
    for (int column = 0; column < columns; ++column) {
      points.emplace_back(-0.6 + 0.4 * column, -0.4 + 0.4 * row, 2.0);
    }
  }
  return points;
}

/**
 * @brief 就地构造场景：参考帧观测 gridPoints，当前帧特征像素与参考帧一致。
 *
 * @param referenceDescriptor 参考帧第 index 个点用的描述子生成方式。
 * @param currentDescriptor 当前帧第 index 个特征用的描述子。
 */
template <typename ReferenceFn, typename CurrentFn>
void buildScene(AssignmentScene& scene, const std::vector<Eigen::Vector3d>& points,
                ReferenceFn referenceDescriptor, CurrentFn currentDescriptor) {
  std::vector<Eigen::Vector2d> pixels;
  std::vector<cv::Mat> referenceRows;
  for (std::size_t index = 0; index < points.size(); ++index) {
    const std::optional<Eigen::Vector2d> pixel =
        projectPixel(scene.camera, utils::identityTransform(), points[index]);
    if (!pixel.has_value()) {
      // ASSERT_* 在这种返回非空的函数里不可用（宏里带 return;），因此记失败并
      // 用原点占位继续——测试已经红了，后续数值不再有意义，但保持两条数组等长。
      ADD_FAILURE() << "第 " << index << " 个世界点投影到画面外，测试场景构造失败";
      pixels.push_back(Eigen::Vector2d::Zero());
      referenceRows.push_back(referenceDescriptor(index));
      continue;
    }
    pixels.push_back(*pixel);
    referenceRows.push_back(referenceDescriptor(index));
  }

  features::Features referenceFeatures = makeFeatures(pixels, referenceRows);
  scene.reference = scene.map.addKeyFrame(1.0, utils::identityTransform(), referenceFeatures,
                                          cv::Mat(), &scene.camera);
  EXPECT_NE(scene.reference, nullptr);
  for (std::size_t index = 0; index < points.size(); ++index) {
    map::MapPoint* mapPoint = scene.map.addMapPoint(points[index]);
    EXPECT_NE(mapPoint, nullptr);
    if (mapPoint == nullptr) {
      continue;
    }
    scene.map.addObservation(scene.reference, mapPoint, index);
  }

  std::vector<cv::Mat> currentRows;
  for (std::size_t index = 0; index < points.size(); ++index) {
    currentRows.push_back(currentDescriptor(index));
  }
  scene.current = makeFeatures(pixels, currentRows);
}

/// 在当前帧追加一份「和某地图点几乎重合」的候选特征，用来构造歧义匹配。
///
/// @param scene 目标场景（当前帧会被就地修改）。
/// @param worldPoint 参考帧观测到的世界点，用它算投影位置。
/// @param pixelOffset 候选在水平方向偏离投影的像素数。
/// @param bitFlips 候选描述子相对该点参考描述子的 Hamming 距离。
void appendAmbiguousFeature(AssignmentScene& scene, const Eigen::Vector3d& worldPoint,
                            double pixelOffset, int bitFlips) {
  const std::optional<Eigen::Vector2d> pixel =
      projectPixel(scene.camera, utils::identityTransform(), worldPoint);
  EXPECT_TRUE(pixel.has_value());
  features::KeyPoint extra;
  extra.pixel = *pixel + Eigen::Vector2d(pixelOffset, 0.0);
  scene.current.keyPoints.push_back(extra);

  const int rows = scene.current.descriptors.rows;
  cv::Mat descriptors(rows + 1, kDescriptorBytes, CV_8U);
  scene.current.descriptors.copyTo(descriptors.rowRange(0, rows));
  flippedDescriptor(0, bitFlips).copyTo(descriptors.row(rows));
  scene.current.descriptors = descriptors;
}

tracking::TrackOutcome runTrack(const AssignmentScene& scene, double ratioTest,
                                std::uint32_t tieBreakMargin = 0,
                                const std::vector<std::uint64_t>* history = nullptr) {
  tracking::TrackerConfig config;
  config.minInliers = 1;
  config.refineWithBa = false;
  config.matchRatioTest = ratioTest;
  config.matchTieBreakMargin = tieBreakMargin;
  const tracking::Tracker tracker(config);
  tracking::TrackInput input = makeTrackInput(scene.current, 2.0, utils::identityTransform(),
                                              scene.reference, scene.camera);
  input.map = &scene.map;
  input.previousMatchedPointIds = history;
  return tracker.track(input);
}

/// 参考帧第 featureIndex 个特征上观测到的地图点（用来断言「配到的到底是哪一个」）。
const map::MapPoint* pointAtFeature(const map::KeyFrame& reference, std::size_t featureIndex) {
  for (const map::MapPoint* point : reference.observedMapPoints()) {
    const std::optional<std::size_t> index = reference.featureIndexOf(point);
    if (index.has_value() && *index == featureIndex) {
      return point;
    }
  }
  return nullptr;
}

/// 结果里的地图点编号是否含有 pointId。
bool hasPointId(const std::vector<std::uint64_t>& ids, std::uint64_t pointId) {
  return std::find(ids.begin(), ids.end(), pointId) != ids.end();
}

// ---------------------------------------------------------------------------
// 历史 tie-break：距离只差几位时，谁先占特征
// ---------------------------------------------------------------------------

/**
 * @brief 造一个「两个候选抢同一个特征、距离只差 2 位」的场景。
 *
 * 12 个网格点之外再放一个**对手点**：它与 0 号点世界位置只差 1 cm、投影只差
 * 1 像素，但参考帧给它的描述子比 0 号点多翻 2 位。于是两个候选都指向当前帧的
 * 第 0 个特征——0 号点距离 0、对手点距离 2。
 *
 * 对手点自己的当前帧特征（下标 12）用了一个与 0 号点毫不相干的描述子，避免它
 * 反过来抢自己；本组用例一律把比值检验关掉（0.0），要测的是分配，不是比价。
 */
struct RivalScene {
  AssignmentScene scene;
  const map::MapPoint* closePoint = nullptr;  ///< 0 号点：描述子距离 0。
  const map::MapPoint* rivalPoint = nullptr;  ///< 对手点：描述子距离 2。
};

void buildRivalScene(RivalScene& rival) {
  std::vector<Eigen::Vector3d> points = gridPoints(4, 3);
  // 第 13 个点（下标 12）贴着 0 号点，投影只偏 1 像素。
  points.push_back(points[0] + Eigen::Vector3d(0.0, 0.0, 0.01));
  constexpr std::size_t kRivalIndex = 12;

  buildScene(
      rival.scene, points,
      [](std::size_t index) {
        return index == kRivalIndex ? flippedDescriptor(0, 2) : descriptorRow(index);
      },
      [](std::size_t index) {
        return index == kRivalIndex ? descriptorRow(5) : descriptorRow(index);
      });
  rival.closePoint = pointAtFeature(*rival.scene.reference, 0);
  rival.rivalPoint = pointAtFeature(*rival.scene.reference, kRivalIndex);
}

TEST(TrackingAssignment, 历史tie_break在距离只差几位时优先上一帧配到的点) {
  RivalScene rival;
  buildRivalScene(rival);
  ASSERT_NE(rival.closePoint, nullptr);
  ASSERT_NE(rival.rivalPoint, nullptr);
  const std::vector<std::uint64_t> history{rival.rivalPoint->id()};

  // 带宽 4 > 距离差 2：对手点虽然有 2 位的劣势，仍凭「上一帧也配到」先占特征。
  const std::optional<tracking::TrackResult> result =
      trackResultOf(runTrack(rival.scene, 0.0, /*tieBreakMargin=*/4, &history));
  ASSERT_TRUE(result.has_value());
  EXPECT_TRUE(hasPointId(result->matchedPointIds, rival.rivalPoint->id()));
  EXPECT_FALSE(hasPointId(result->matchedPointIds, rival.closePoint->id()));
  // 抢输的那个在分配阶段被丢弃，不是从结果里悄悄消失。
  EXPECT_EQ(result->droppedConflict, 1u);
  EXPECT_EQ(result->correspondenceCount, 12u);
}

TEST(TrackingAssignment, tie_break关闭时按描述子距离取更近的候选) {
  RivalScene rival;
  buildRivalScene(rival);
  ASSERT_NE(rival.closePoint, nullptr);
  ASSERT_NE(rival.rivalPoint, nullptr);
  const std::vector<std::uint64_t> history{rival.rivalPoint->id()};

  // 带宽 0（默认）：历史不参与裁决，距离 0 的 0 号点照旧先占。
  const std::optional<tracking::TrackResult> result =
      trackResultOf(runTrack(rival.scene, 0.0, /*tieBreakMargin=*/0, &history));
  ASSERT_TRUE(result.has_value());
  EXPECT_TRUE(hasPointId(result->matchedPointIds, rival.closePoint->id()));
  EXPECT_FALSE(hasPointId(result->matchedPointIds, rival.rivalPoint->id()));
  EXPECT_EQ(result->droppedConflict, 1u);
}

TEST(TrackingAssignment, tie_break带宽小于距离差时仍按距离裁决) {
  RivalScene rival;
  buildRivalScene(rival);
  ASSERT_NE(rival.closePoint, nullptr);
  ASSERT_NE(rival.rivalPoint, nullptr);
  const std::vector<std::uint64_t> history{rival.rivalPoint->id()};

  // 带宽 1 < 距离差 2：两条候选不在同一组，历史点不会跨组插队。
  const std::optional<tracking::TrackResult> result =
      trackResultOf(runTrack(rival.scene, 0.0, /*tieBreakMargin=*/1, &history));
  ASSERT_TRUE(result.has_value());
  EXPECT_TRUE(hasPointId(result->matchedPointIds, rival.closePoint->id()));
  EXPECT_FALSE(hasPointId(result->matchedPointIds, rival.rivalPoint->id()));
}

TEST(TrackingAssignment, 匹配结果给出升序去重的地图点编号) {
  const std::vector<Eigen::Vector3d> points = gridPoints(4, 3);
  AssignmentScene scene;
  buildScene(scene, points, [](std::size_t index) { return descriptorRow(index); },
             [](std::size_t index) { return descriptorRow(index); });

  const std::optional<tracking::TrackResult> result = trackResultOf(runTrack(scene, 0.75));
  ASSERT_TRUE(result.has_value());
  ASSERT_EQ(result->matchedPointIds.size(), points.size());
  // 升序：下一帧要用 binary_search 查它，序乱了会静默查不到。
  EXPECT_TRUE(std::is_sorted(result->matchedPointIds.begin(), result->matchedPointIds.end()));
  EXPECT_EQ(std::adjacent_find(result->matchedPointIds.begin(), result->matchedPointIds.end()),
            result->matchedPointIds.end());
}


TEST(TrackingAssignment, 描述子完全一致时每个点各自配上自己的特征) {
  const std::vector<Eigen::Vector3d> points = gridPoints(4, 3);
  AssignmentScene scene;
  buildScene(scene, points, [](std::size_t index) { return descriptorRow(index); },
             [](std::size_t index) { return descriptorRow(index); });

  const std::optional<tracking::TrackResult> result = trackResultOf(runTrack(scene, 0.75));
  ASSERT_TRUE(result.has_value()) << "跟踪失败：配对阶段没有产出足够对应";
  EXPECT_EQ(result->correspondenceCount, points.size());
  EXPECT_EQ(result->droppedConflict, 0u);
  EXPECT_EQ(result->rejectedByRatio, 0u);
}

TEST(TrackingAssignment, 两个地图点抢同一个特征时只保留一个) {
  // 12 个点的场景里，第 0 号点额外造一个「描述子完全相同、投影几乎重叠」的点。
  const std::vector<Eigen::Vector3d> points = gridPoints(4, 3);
  AssignmentScene base;
  buildScene(base, points, [](std::size_t index) { return descriptorRow(index); },
             [](std::size_t index) { return descriptorRow(index); });

  // 追加第 13 个点：位置偏离 1 厘米，投影几乎重合，描述子与第 0 号点相同。
  map::MapPoint* duplicate = base.map.addMapPoint(points[0] + Eigen::Vector3d(0.0, 0.0, 0.01));
  ASSERT_NE(duplicate, nullptr);
  base.map.addObservation(base.reference, duplicate, 0);

  const std::optional<tracking::TrackResult> result = trackResultOf(runTrack(base, 0.0));
  ASSERT_TRUE(result.has_value());
  // 同一个特征只能被一个地图点占用，另一个必须在分配阶段被丢弃。
  EXPECT_EQ(result->correspondenceCount, points.size());
  ASSERT_EQ(result->droppedConflict, 1u);
}

TEST(TrackingAssignment, 当前帧出现歧义候选时比值检验丢弃该点) {
  // 第 0 号点对应两份候选特征：一份完全一致，一份只差 2 位。
  // 2 位仍满足任何 maxHammingDistance，只有比值检验能挡住它（0 > 0.75*2 不成立）。
  const std::vector<Eigen::Vector3d> points = gridPoints(4, 3);
  // 第 0 号点的真匹配故意差 4 位（完全一致的描述子永远能通过任何比值门），
  // 诱饵差 5 位：4 <= 0.75 * 5 不成立，只有比值检验能挡下。
  AssignmentScene scene;
  buildScene(scene, points,
             [](std::size_t index) { return descriptorRow(index); },
             [](std::size_t index) {
               return index == 0 ? flippedDescriptor(0, 4) : descriptorRow(index);
             });

  appendAmbiguousFeature(scene, points[0], /*pixelOffset=*/3.0, /*bitFlips=*/5);

  const std::optional<tracking::TrackResult> rejected = trackResultOf(runTrack(scene, 0.75));
  ASSERT_TRUE(rejected.has_value());
  EXPECT_EQ(rejected->rejectedByRatio, 1u);
  EXPECT_EQ(rejected->correspondenceCount, points.size() - 1);

  // 关掉比值检验后同一批数据不再丢点：证明丢掉的那一条确实是比值检验挡下的。
  const std::optional<tracking::TrackResult> kept = trackResultOf(runTrack(scene, 0.0));
  ASSERT_TRUE(kept.has_value());
  EXPECT_EQ(kept->rejectedByRatio, 0u);
  EXPECT_EQ(kept->correspondenceCount, points.size());
}


TEST(TrackingAssignment, 观测数门槛挡掉只有一条观测的点) {
  // 场景里每个点都只有建点那一条观测：门槛设成 2 时应当一条对应都不剩，
  // 而且全部记在 skippedFewObservations 上——这是「只拿多视核验过的点解位姿」
  // 这条思路能不能测的前提，漏斗数必须对得上。
  const std::vector<Eigen::Vector3d> points = gridPoints(4, 3);
  AssignmentScene scene;
  buildScene(scene, points,
             [](std::size_t index) { return descriptorRow(index); },
             [](std::size_t index) { return descriptorRow(index); });
  tracking::TrackerConfig config;
  config.minInliers = 1;
  config.refineWithBa = false;
  config.matchRatioTest = 0.0;
  config.minPointObservationsForTracking = 2;
  const tracking::Tracker tracker(config);
  tracking::TrackInput input =
      makeTrackInput(scene.current, 2.0, utils::identityTransform(), scene.reference, scene.camera);
  input.map = &scene.map;
  const tracking::TrackOutcome outcome = tracker.track(input);
  // 全部候选被门槛挡掉 ⇒ 一条对应都不剩，PnP 直接报「投影匹配太少」。
  // 这正是门槛的作用：不是把点换成更差的，而是让这一帧没有可解的观测。
  ASSERT_TRUE(std::holds_alternative<tracking::TrackingError>(outcome));
  EXPECT_EQ(std::get<tracking::TrackingError>(outcome).code,
            tracking::TrackingErrorCode::kTooFewProjected);

  // 门槛关掉后同一批数据正常解出 12 条对应：证明挡掉它们的就是这道门槛。
  tracking::TrackerConfig open = config;
  open.minPointObservationsForTracking = 1;
  const tracking::Tracker openTracker(open);
  const std::optional<tracking::TrackResult> kept = trackResultOf(openTracker.track(input));
  ASSERT_TRUE(kept.has_value());
  EXPECT_EQ(kept->correspondenceCount, points.size());
  EXPECT_EQ(kept->skippedFewObservations, 0u);
}

TEST(TrackingAssignment, 观测数门槛默认不过滤任何点) {
  // 默认值 1 必须与加这个门槛之前逐位相同（R-034）。
  const std::vector<Eigen::Vector3d> points = gridPoints(4, 3);
  AssignmentScene defaultScene;
  buildScene(defaultScene, points,
             [](std::size_t index) { return descriptorRow(index); },
             [](std::size_t index) { return descriptorRow(index); });
  AssignmentScene explicitScene;
  buildScene(explicitScene, points,
             [](std::size_t index) { return descriptorRow(index); },
             [](std::size_t index) { return descriptorRow(index); });
  const std::optional<tracking::TrackResult> byDefault = trackResultOf(runTrack(defaultScene, 0.0));
  const std::optional<tracking::TrackResult> unchanged =
      trackResultOf(runTrack(explicitScene, 0.0));
  ASSERT_TRUE(byDefault.has_value());
  ASSERT_TRUE(unchanged.has_value());
  EXPECT_EQ(byDefault->correspondenceCount, unchanged->correspondenceCount);
  EXPECT_EQ(byDefault->skippedFewObservations, 0u);
}

TEST(TrackingAssignment, 最大深度门挡掉比门槛更远的地图点) {
  // 场景里所有点都在参考帧前方 2 m。门槛设 1 m 时应当一条对应都不剩，
  // 门槛设 3 m 时应当与不设门槛逐位一致——后者才是「这个开关默认无害」的证据。
  const std::vector<Eigen::Vector3d> points = gridPoints(4, 3);
  AssignmentScene scene;
  buildScene(scene, points,
             [](std::size_t index) { return descriptorRow(index); },
             [](std::size_t index) { return descriptorRow(index); });

  tracking::TrackerConfig nearConfig;
  nearConfig.minInliers = 1;
  nearConfig.refineWithBa = false;
  nearConfig.matchRatioTest = 0.0;
  nearConfig.maxMatchingDepthMeters = 1.0;
  const tracking::Tracker nearTracker(nearConfig);
  tracking::TrackInput input =
      makeTrackInput(scene.current, 2.0, utils::identityTransform(), scene.reference, scene.camera);
  input.map = &scene.map;
  const tracking::TrackOutcome outcome = nearTracker.track(input);
  ASSERT_TRUE(std::holds_alternative<tracking::TrackingError>(outcome));
  EXPECT_EQ(std::get<tracking::TrackingError>(outcome).code,
            tracking::TrackingErrorCode::kTooFewProjected);

  tracking::TrackerConfig openConfig = nearConfig;
  openConfig.maxMatchingDepthMeters = 3.0;
  const tracking::Tracker openTracker(openConfig);
  const std::optional<tracking::TrackResult> kept = trackResultOf(openTracker.track(input));
  ASSERT_TRUE(kept.has_value());
  EXPECT_EQ(kept->correspondenceCount, points.size());
  EXPECT_EQ(kept->skippedFarPoints, 0u);
}

}  // namespace
}  // namespace sfc_slam::test
