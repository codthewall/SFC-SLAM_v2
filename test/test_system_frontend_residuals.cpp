#include "system/frontend_residuals.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "camera/camera.h"
#include "camera/pinhole_rgbd_camera.h"
#include "features/feature_extractor.h"
#include "map/key_frame.h"
#include "map/map.h"
#include "map/map_point.h"
#include "mapping_fixture.h"
#include "synthetic_geometry.h"
#include "utils/se3.h"

namespace sfc_slam {
namespace {

using system::FrontendResidualConfig;
using system::FrontendResidualReport;
using system::ResidualBucket;
using system::ResidualRow;
using system::collectFrontendResiduals;

/// 合成场景的固定形状：参考帧在原点，当前帧沿 x 平移 5 cm。
struct ResidualScene {
  camera::PinholeRgbdCamera camera;
  test::MappingScene scene;
};

constexpr int kScenePointCount = 40;
constexpr std::size_t kMappedPointCount = 20;

ResidualScene makeResidualScene() {
  ResidualScene fixture{camera::PinholeRgbdCamera(test::tumIntrinsics()), {}};
  const utils::Mat4 referencePose = utils::identityTransform();
  const utils::Mat4 currentPose =
      utils::makeTransform(Eigen::Matrix3d::Identity(), Eigen::Vector3d(0.05, 0.0, 0.0));
  fixture.scene =
      test::makeMappingScene(fixture.camera, referencePose, currentPose, kScenePointCount, 0);
  return fixture;
}

/// 在全量统计里按标签找一行。
std::optional<ResidualBucket> findRow(const std::vector<ResidualRow>& rows,
                                      const std::string& label) {
  for (const ResidualRow& row : rows) {
    if (row.label == label) {
      return row.bucket;
    }
  }
  return std::nullopt;
}

/// 某维度所有桶的样本数之和。
std::size_t totalSamples(const std::vector<ResidualRow>& rows) {
  std::size_t total = 0;
  for (const ResidualRow& row : rows) {
    total += row.bucket.samples;
  }
  return total;
}

/// 某维度所有桶的能量占比之和。
double totalShare(const FrontendResidualReport& report, const std::vector<ResidualRow>& rows) {
  double total = 0.0;
  for (const ResidualRow& row : rows) {
    total += report.shareOf(row.bucket);
  }
  return total;
}

/// 单桶的四项基本统计要能用手算数字复现。
///
/// 值得钉住的理由：RMS 由平方和算、均值由绝对值和算，任一路径写错都会让
/// 「哪个桶最该动」的排序失真，而这种错在小样本上看不出异常。
TEST(FrontendResiduals, BucketAggregatesMatchHandCalculation) {
  ResidualBucket bucket;
  bucket.add(3.0, 4.0);
  bucket.add(4.0, 4.0);
  bucket.add(0.0, 4.0);

  EXPECT_EQ(bucket.samples, 3u);
  EXPECT_DOUBLE_EQ(bucket.sumSquared, 25.0);
  EXPECT_DOUBLE_EQ(bucket.sumAbsolute, 7.0);
  EXPECT_EQ(bucket.overThreshold, 0u) << "严格大于阈值才算超阈值，等于不算";
  EXPECT_DOUBLE_EQ(bucket.meanPixels(), 7.0 / 3.0);
  EXPECT_DOUBLE_EQ(bucket.rmsPixels(), std::sqrt(25.0 / 3.0));
}

TEST(FrontendResiduals, BucketRejectsNonFiniteAndNegativeSamples) {
  ResidualBucket bucket;
  bucket.add(std::nan(""), 4.0);
  bucket.add(HUGE_VAL, 4.0);
  bucket.add(-1.0, 4.0);
  EXPECT_EQ(bucket.samples, 0u) << "非有限值与负残差都不该进统计，否则 RMS 会变成 nan";

  bucket.add(10.0, 4.0);
  EXPECT_EQ(bucket.samples, 1u);
  EXPECT_EQ(bucket.overThreshold, 1u);
  EXPECT_DOUBLE_EQ(bucket.overThresholdRatio(), 1.0);
}

TEST(FrontendResiduals, EmptyBucketReportsZeroRatherThanNan) {
  const ResidualBucket bucket;
  EXPECT_DOUBLE_EQ(bucket.rmsPixels(), 0.0);
  EXPECT_DOUBLE_EQ(bucket.meanPixels(), 0.0);
  EXPECT_DOUBLE_EQ(bucket.overThresholdRatio(), 0.0);
}

/// 空地图不该崩，也不该报出非零 RMS；标签行必须预填，否则日志看不出有哪些桶。
TEST(FrontendResiduals, EmptyMapYieldsZeroReportWithPrefilledRows) {
  map::Map map;
  const FrontendResidualReport report = collectFrontendResiduals(map, FrontendResidualConfig{});
  EXPECT_EQ(report.keyFrames, 0u);
  EXPECT_EQ(report.observations, 0u);
  EXPECT_DOUBLE_EQ(report.all.rmsPixels(), 0.0);
  EXPECT_EQ(report.byObservationCount.size(), 4u) << "obs=1/2/3/>=4 四桶";
  EXPECT_EQ(report.bySource.size(), 4u) << "initialization/measuredDepth/triangulation/unknown";
  EXPECT_EQ(report.byDepthBand.size(), 6u) << "<1/1-2/2-3/3-4/4-6/>=6 米";
  EXPECT_EQ(report.byGridCell.size(), 48u) << "默认 8×6 网格";
}

/// 零点校准：地图点位置与观测像素完全一致时残差应当为零。
///
/// 这里若出现几个像素的偏差，说明投影方向或位姿约定写反了，后面所有分桶数字
/// 都不可信，所以这条必须先绿。
TEST(FrontendResiduals, ConsistentSceneYieldsNearZeroResidual) {
  ResidualScene fixture = makeResidualScene();
  map::Map map;
  const test::MappingMapRig rig = test::buildMappingMap(map, fixture.scene, fixture.camera,
                                                       kMappedPointCount);
  ASSERT_NE(rig.reference, nullptr);
  ASSERT_NE(rig.current, nullptr);
  ASSERT_FALSE(rig.sharedPoints.empty());

  const FrontendResidualReport report = collectFrontendResiduals(map, FrontendResidualConfig{});
  EXPECT_EQ(report.keyFrames, 2u);
  EXPECT_EQ(report.observations, rig.sharedPoints.size() * 2);
  EXPECT_LT(report.all.rmsPixels(), 1e-6) << "同一场景的自投影残差应当为零："
                                          << report.all.rmsPixels();
  EXPECT_EQ(report.all.overThreshold, 0u);
}

/// 把某个观测的特征像素挪开，残差平方和至少等于位移的平方。
///
/// 这条钉住「残差 = 投影与观测像素的欧氏距离」这个定义，而不是归一化平面距离
/// 或带信息矩阵的 chi2——三种口径出来的分桶排序完全不同。
TEST(FrontendResiduals, ShiftedObservationProducesExpectedPixelResidual) {
  ResidualScene fixture = makeResidualScene();
  ASSERT_FALSE(fixture.scene.reference.features.keyPoints.empty());
  // 在造地图之前挪：这样关键帧里存的观测像素就是被挪过的那个。
  fixture.scene.reference.features.keyPoints.front().pixel += Eigen::Vector2d(3.0, 4.0);

  map::Map map;
  test::buildMappingMap(map, fixture.scene, fixture.camera, kMappedPointCount);

  const FrontendResidualReport report = collectFrontendResiduals(map, FrontendResidualConfig{});
  ASSERT_GT(report.observations, 0u);
  EXPECT_GE(report.all.sumSquared, 25.0 - 1e-6)
      << "挪动 5 像素的那条观测至少要贡献 25 的平方和：" << report.all.sumSquared;
}

/// 按建点来源分桶：三种来源各归各桶，样本数与点的观测数对得上。
TEST(FrontendResiduals, SourceBucketsSeparateMeasuredDepthFromTriangulation) {
  ResidualScene fixture = makeResidualScene();
  map::Map map;
  const test::MappingMapRig rig =
      test::buildMappingMap(map, fixture.scene, fixture.camera, kMappedPointCount);
  ASSERT_GE(rig.sharedPoints.size(), 2u);

  rig.sharedPoints[0]->setSource(map::MapPointSource::kMeasuredDepth);
  rig.sharedPoints[1]->setSource(map::MapPointSource::kTriangulation);
  const std::size_t measuredSamples = rig.sharedPoints[0]->observationCount();
  const std::size_t triangulatedSamples = rig.sharedPoints[1]->observationCount();

  const FrontendResidualReport report = collectFrontendResiduals(map, FrontendResidualConfig{});
  const std::optional<ResidualBucket> measured = findRow(report.bySource, "source=measuredDepth");
  const std::optional<ResidualBucket> triangulated =
      findRow(report.bySource, "source=triangulation");
  const std::optional<ResidualBucket> unknown = findRow(report.bySource, "source=unknown");
  ASSERT_TRUE(measured.has_value());
  ASSERT_TRUE(triangulated.has_value());
  ASSERT_TRUE(unknown.has_value());

  EXPECT_EQ(measured->samples, measuredSamples);
  EXPECT_EQ(triangulated->samples, triangulatedSamples);
  EXPECT_GT(unknown->samples, 0u) << "fixture 未标注来源的点应当落在 unknown 桶";
  EXPECT_EQ(totalSamples(report.bySource), report.observations);
}

/// 按观测数分桶：每个观测必须落进且只落进一个桶，两帧共享观测的点落在 obs=2。
TEST(FrontendResiduals, ObservationCountBucketsPartitionEveryObservation) {
  ResidualScene fixture = makeResidualScene();
  map::Map map;
  const test::MappingMapRig rig =
      test::buildMappingMap(map, fixture.scene, fixture.camera, kMappedPointCount);
  ASSERT_FALSE(rig.sharedPoints.empty());

  const FrontendResidualReport report = collectFrontendResiduals(map, FrontendResidualConfig{});
  EXPECT_EQ(totalSamples(report.byObservationCount), report.observations);

  if (rig.sharedPoints.front()->observationCount() == 2) {
    const std::optional<ResidualBucket> two = findRow(report.byObservationCount, "obs=2");
    ASSERT_TRUE(two.has_value());
    EXPECT_GT(two->samples, 0u) << "两帧共享观测的点应当落在 obs=2 桶";
  }
}

/// 网格维度的桶数与配置一致，且覆盖全部像素合法的观测。
TEST(FrontendResiduals, GridBucketFollowsConfiguredShape) {
  ResidualScene fixture = makeResidualScene();
  map::Map map;
  test::buildMappingMap(map, fixture.scene, fixture.camera, kMappedPointCount);

  FrontendResidualConfig config;
  config.gridColumns = 4;
  config.gridRows = 3;
  const FrontendResidualReport report = collectFrontendResiduals(map, config);

  ASSERT_EQ(report.byGridCell.size(), 12u);
  EXPECT_EQ(totalSamples(report.byGridCell), report.observations)
      << "场景里的像素都在图像内，网格桶应当覆盖全部观测";
}

/// 深度维度的覆盖范围是「有实测深度的那些观测」，不是全部观测。
///
/// fixture 只在特征像素上写深度、其余留 0（深度洞），所以这里必然有一批观测
/// 进不了深度桶。断言两侧：不超过全量、且大于零（否则分桶根本没生效）。
TEST(FrontendResiduals, DepthBucketsCoverOnlyObservationsWithMeasuredDepth) {
  ResidualScene fixture = makeResidualScene();
  map::Map map;
  test::buildMappingMap(map, fixture.scene, fixture.camera, kMappedPointCount);

  const FrontendResidualReport report = collectFrontendResiduals(map, FrontendResidualConfig{});
  const std::size_t depthSamples = totalSamples(report.byDepthBand);
  EXPECT_LE(depthSamples, report.observations);
  EXPECT_GT(depthSamples, 0u) << "fixture 在特征像素上写了深度，深度桶不该全空";
}

/// 剔除估算：剩余 RMS 落在 [0, 全量 RMS] 之间，且剔掉最多能量的桶后不升高。
TEST(FrontendResiduals, RmsWithoutBucketStaysWithinBounds) {
  ResidualScene fixture = makeResidualScene();
  ASSERT_FALSE(fixture.scene.reference.features.keyPoints.empty());
  fixture.scene.reference.features.keyPoints.front().pixel += Eigen::Vector2d(30.0, 40.0);

  map::Map map;
  test::buildMappingMap(map, fixture.scene, fixture.camera, kMappedPointCount);

  const FrontendResidualReport report = collectFrontendResiduals(map, FrontendResidualConfig{});
  ASSERT_GT(report.observations, 0u);
  ASSERT_GT(report.all.sumSquared, 0.0);

  const ResidualBucket& worst = report.byGridCell.front().bucket;
  const double remaining = report.rmsWithout(worst);
  EXPECT_GE(remaining, 0.0);
  EXPECT_LE(remaining, report.all.rmsPixels() + 1e-9);
}

/// 被标坏的关键帧要计入 skippedBadKeyFrame 且不再贡献观测。
TEST(FrontendResiduals, BadKeyFrameIsSkippedAndCounted) {
  ResidualScene fixture = makeResidualScene();
  map::Map map;
  const test::MappingMapRig rig =
      test::buildMappingMap(map, fixture.scene, fixture.camera, kMappedPointCount);
  ASSERT_NE(rig.current, nullptr);

  const std::size_t before = collectFrontendResiduals(map, FrontendResidualConfig{}).observations;
  rig.current->setBad();
  const FrontendResidualReport report = collectFrontendResiduals(map, FrontendResidualConfig{});

  EXPECT_EQ(report.skippedBadKeyFrame, 1u);
  EXPECT_EQ(report.keyFrames, 1u);
  EXPECT_LT(report.observations, before) << "标坏的帧不该再贡献观测";
}

/// 被标坏的地图点要计入 skippedBadPoint。
TEST(FrontendResiduals, BadMapPointIsSkippedAndCounted) {
  ResidualScene fixture = makeResidualScene();
  map::Map map;
  const test::MappingMapRig rig =
      test::buildMappingMap(map, fixture.scene, fixture.camera, kMappedPointCount);
  ASSERT_FALSE(rig.sharedPoints.empty());

  rig.sharedPoints.front()->setBad();
  const FrontendResidualReport report = collectFrontendResiduals(map, FrontendResidualConfig{});

  EXPECT_GE(report.skippedBadPoint, 1u);
}

/// 阈值随配置进报告——日志要用它打「超阈值占比」，写死会让读数与配置脱节。
TEST(FrontendResiduals, ThresholdFromConfigTravelsInReport) {
  ResidualScene fixture = makeResidualScene();
  map::Map map;
  test::buildMappingMap(map, fixture.scene, fixture.camera, kMappedPointCount);

  FrontendResidualConfig config;
  config.inlierThresholdPixels = 2.5;
  const FrontendResidualReport report = collectFrontendResiduals(map, config);
  EXPECT_DOUBLE_EQ(report.thresholdPixels, 2.5);
}

/// 四个维度的能量占比各自必须加起来等于 1（深度维度只算了有深度的观测）。
///
/// 占比的分母是全量平方和；如果某个维度重复记账或漏账，这里立刻露出来。
TEST(FrontendResiduals, ShareOfSumsToOnePerDimension) {
  ResidualScene fixture = makeResidualScene();
  ASSERT_FALSE(fixture.scene.reference.features.keyPoints.empty());
  fixture.scene.reference.features.keyPoints.front().pixel += Eigen::Vector2d(6.0, 0.0);

  map::Map map;
  test::buildMappingMap(map, fixture.scene, fixture.camera, kMappedPointCount);

  const FrontendResidualReport report = collectFrontendResiduals(map, FrontendResidualConfig{});
  ASSERT_GT(report.all.sumSquared, 0.0);

  EXPECT_NEAR(totalShare(report, report.byObservationCount), 1.0, 1e-9);
  EXPECT_NEAR(totalShare(report, report.bySource), 1.0, 1e-9);
  EXPECT_NEAR(totalShare(report, report.byGridCell), 1.0, 1e-9);
  // 深度维度覆盖不全（像素没写深度就进不了桶），所以只能断言「不超过 1」。
  const double depthShare = totalShare(report, report.byDepthBand);
  EXPECT_LE(depthShare, 1.0 + 1e-9);
}

/// 分桶按能量降序：第一行必须是平方和最大的那个桶（日志第一行即行动项）。
TEST(FrontendResiduals, DimensionRowsAreSortedByEnergyDescending) {
  ResidualScene fixture = makeResidualScene();
  ASSERT_FALSE(fixture.scene.reference.features.keyPoints.empty());
  fixture.scene.reference.features.keyPoints.front().pixel += Eigen::Vector2d(30.0, 40.0);

  map::Map map;
  test::buildMappingMap(map, fixture.scene, fixture.camera, kMappedPointCount);

  const FrontendResidualReport report = collectFrontendResiduals(map, FrontendResidualConfig{});
  const auto isDescending = [](const std::vector<ResidualRow>& rows) {
    for (std::size_t index = 1; index < rows.size(); ++index) {
      if (rows[index - 1].bucket.sumSquared < rows[index].bucket.sumSquared) {
        return false;
      }
    }
    return true;
  };
  EXPECT_TRUE(isDescending(report.byObservationCount));
  EXPECT_TRUE(isDescending(report.bySource));
  EXPECT_TRUE(isDescending(report.byDepthBand));
  EXPECT_TRUE(isDescending(report.byGridCell));
}

}  // namespace
}  // namespace sfc_slam
