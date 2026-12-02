#include "system/frontend_residuals.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "camera/camera.h"
#include "features/feature_extractor.h"
#include "map/key_frame.h"
#include "map/map_point.h"
#include "mapping/local_match.h"
#include "tracking/projection_match.h"

namespace sfc_slam::system {

namespace {

/// 深度分桶的下边界（米），区间取 [下界, 上界)，最后一桶封顶到无穷。
///
/// 切点选 1/2/3/4/6 米：TUM fr2 desk 的有效深度集中在 1.2~4.5 米，这几个切点让
/// 每个桶都有足够样本，同时把「近处深度噪声占比大」与「远处三角化几何差」这两类
/// 原因分开——它们的修复方向正好相反。
constexpr double kDepthBandEdges[] = {1.0, 2.0, 3.0, 4.0, 6.0};

/// 深度桶数量 = 切点数 + 1。
constexpr std::size_t kDepthBandCount = 6;

/// 观测数分桶的下边界（个），区间取 [下界, 上界)，最后一桶封顶到无穷。
///
/// 1 / 2 / 3 直接对应几何强度：1 条观测的点只被一条重投影边（加可能的深度边）
/// 约束，自由度上几乎不定；2~3 条靠两三个视角定住，是最常见形态；4 条以上已冗余。
constexpr std::size_t kObservationCountEdges[] = {2, 3, 4};

/// 观测数桶数量 = 切点数 + 1。
constexpr std::size_t kObservationCountBandCount = 4;

/// 建点来源桶数量（与 `map::MapPointSource` 的枚举基数一致）。
constexpr std::size_t kSourceCount = 4;

/// 像素坐标的合理上界；超出即视为非法像素，不参与网格统计。
constexpr double kMaxPixelCoordinate = 1.0e6;

/// 深度桶标签。
std::string depthBandLabel(std::size_t band) {
  if (band == 0) {
    return "depth<1m";
  }
  if (band + 1 >= kDepthBandCount) {
    return "depth>=6m";
  }
  return "depth=" + std::to_string(static_cast<int>(kDepthBandEdges[band - 1])) + "-" +
         std::to_string(static_cast<int>(kDepthBandEdges[band])) + "m";
}

/// 观测数桶标签。
std::string observationCountLabel(std::size_t band) {
  if (band == 0) {
    return "obs=1";
  }
  if (band + 1 >= kObservationCountBandCount) {
    return "obs>=4";
  }
  return "obs=" + std::to_string(kObservationCountEdges[band - 1]);
}

/// 建点来源桶标签。
std::string sourceLabel(std::size_t index) {
  switch (index) {
    case 0:
      return "source=initialization";
    case 1:
      return "source=measuredDepth";
    case 2:
      return "source=triangulation";
    default:
      return "source=unknown";
  }
}

/// 建点来源的桶下标。
std::size_t sourceIndex(map::MapPointSource source) {
  switch (source) {
    case map::MapPointSource::kInitialization:
      return 0;
    case map::MapPointSource::kMeasuredDepth:
      return 1;
    case map::MapPointSource::kTriangulation:
      return 2;
    case map::MapPointSource::kUnknown:
      return 3;
  }
  return 3;
}

/// 深度所属桶的下标；非有限值返回空（该像素没有实测深度）。
std::optional<std::size_t> depthBandOf(double depthMeters) {
  if (!std::isfinite(depthMeters)) {
    return std::nullopt;
  }
  std::size_t band = 0;
  while (band + 1 < kDepthBandCount && depthMeters >= kDepthBandEdges[band]) {
    ++band;
  }
  return band;
}

/// 观测数所属桶的下标。
std::size_t observationCountBandOf(std::size_t observationCount) {
  std::size_t band = 0;
  while (band + 1 < kObservationCountBandCount &&
         observationCount >= kObservationCountEdges[band]) {
    ++band;
  }
  return band;
}

/// 网格列数（至少 1）。
std::size_t gridColumnsOf(const FrontendResidualConfig& config) {
  return static_cast<std::size_t>(std::max(config.gridColumns, 1));
}

/// 网格行数（至少 1）。
std::size_t gridRowsOf(const FrontendResidualConfig& config) {
  return static_cast<std::size_t>(std::max(config.gridRows, 1));
}

/// 像素所属网格格号；非法像素返回空。
std::optional<std::size_t> gridCellOf(const Eigen::Vector2d& pixel,
                                      const FrontendResidualConfig& config,
                                      const camera::CameraIntrinsics& intrinsics) {
  const double x = pixel.x();
  const double y = pixel.y();
  if (!std::isfinite(x) || !std::isfinite(y) || x < 0.0 || y < 0.0 ||
      x > kMaxPixelCoordinate || y > kMaxPixelCoordinate) {
    return std::nullopt;
  }
  const int columns = std::max(config.gridColumns, 1);
  const int rows = std::max(config.gridRows, 1);
  // 网格按「图像尺寸 / 格数」切，而不是按固定像素块：换分辨率时格数仍代表同样的
  // 视野划分，桶的语义不随数据集变。
  const int width = std::max(intrinsics.width, columns);
  const int height = std::max(intrinsics.height, rows);
  const int cellColumn = std::min(static_cast<int>(x) * columns / width, columns - 1);
  const int cellRow = std::min(static_cast<int>(y) * rows / height, rows - 1);
  return static_cast<std::size_t>(cellRow) * static_cast<std::size_t>(columns) +
         static_cast<std::size_t>(cellColumn);
}

/// 网格格号对应的标签。
std::string gridCellLabel(std::size_t cell, const FrontendResidualConfig& config) {
  const std::size_t columns = gridColumnsOf(config);
  return "grid=r" + std::to_string(cell / columns) + "c" + std::to_string(cell % columns);
}

/// 一条观测的残差与它在四个维度上的归属。
struct ObservationProbe {
  /// 重投影残差（像素）。
  double residualPixels = 0.0;
  /// 观测数桶下标。
  std::size_t observationBand = 0;
  /// 建点来源桶下标。
  std::size_t source = 3;
  /// 实测深度桶下标；该像素没有深度时为空。
  std::optional<std::size_t> depthBand;
  /// 网格格号；像素非法时为空。
  std::optional<std::size_t> gridCell;
};

/**
 * @brief 算一条观测的残差并确定归属。
 *
 * @return 投影成功返回探针；点落在相机后方或投影失败返回空。
 */
std::optional<ObservationProbe> probeObservation(const map::MapPoint& point,
                                                 const map::KeyFrame& keyFrame,
                                                 const camera::Camera& camera,
                                                 const Eigen::Vector2d& pixel,
                                                 const FrontendResidualConfig& config) {
  const std::optional<Eigen::Vector2d> projected =
      tracking::detail::projectWorldPoint(camera, keyFrame.pose(), point.position());
  if (!projected.has_value()) {
    return std::nullopt;
  }
  ObservationProbe probe;
  probe.residualPixels = (*projected - pixel).norm();
  probe.observationBand = observationCountBandOf(point.observationCount());
  probe.source = sourceIndex(point.source());
  if (!keyFrame.depthMeters().empty()) {
    const std::optional<double> measured =
        mapping::detail::depthAtPixel(keyFrame.depthMeters(), pixel);
    if (measured.has_value()) {
      probe.depthBand = depthBandOf(*measured);
    }
  }
  probe.gridCell = gridCellOf(pixel, config, camera.intrinsics());
  return probe;
}

/// 把探针结果记进全量与四个维度。
void tally(const ObservationProbe& probe, double threshold, FrontendResidualReport& report) {
  report.all.add(probe.residualPixels, threshold);
  report.byObservationCount[probe.observationBand].bucket.add(probe.residualPixels, threshold);
  report.bySource[probe.source].bucket.add(probe.residualPixels, threshold);
  if (probe.depthBand.has_value()) {
    report.byDepthBand[*probe.depthBand].bucket.add(probe.residualPixels, threshold);
  }
  if (probe.gridCell.has_value()) {
    report.byGridCell[*probe.gridCell].bucket.add(probe.residualPixels, threshold);
  }
  ++report.observations;
}

/// 预填观测数维度的标签行。
void initializeObservationCountRows(FrontendResidualReport& report) {
  report.byObservationCount.clear();
  report.byObservationCount.reserve(kObservationCountBandCount);
  for (std::size_t band = 0; band < kObservationCountBandCount; ++band) {
    report.byObservationCount.push_back(ResidualRow{observationCountLabel(band), {}});
  }
}

/// 预填来源维度的标签行。
void initializeSourceRows(FrontendResidualReport& report) {
  report.bySource.clear();
  report.bySource.reserve(kSourceCount);
  for (std::size_t index = 0; index < kSourceCount; ++index) {
    report.bySource.push_back(ResidualRow{sourceLabel(index), {}});
  }
}

/// 预填深度维度的标签行。
void initializeDepthRows(FrontendResidualReport& report) {
  report.byDepthBand.clear();
  report.byDepthBand.reserve(kDepthBandCount);
  for (std::size_t band = 0; band < kDepthBandCount; ++band) {
    report.byDepthBand.push_back(ResidualRow{depthBandLabel(band), {}});
  }
}

/// 预填网格维度的标签行。
void initializeGridRows(FrontendResidualReport& report, const FrontendResidualConfig& config) {
  const std::size_t cells = gridColumnsOf(config) * gridRowsOf(config);
  report.byGridCell.clear();
  report.byGridCell.reserve(cells);
  for (std::size_t cell = 0; cell < cells; ++cell) {
    report.byGridCell.push_back(ResidualRow{gridCellLabel(cell, config), {}});
  }
}

/// 遍历一个关键帧的所有观测并记账。
void accumulateKeyFrame(const map::KeyFrame& keyFrame, const FrontendResidualConfig& config,
                        FrontendResidualReport& report) {
  const camera::Camera* camera = keyFrame.camera();
  if (camera == nullptr) {
    ++report.skippedNoCamera;
    return;
  }
  ++report.keyFrames;
  const features::Features& frameFeatures = keyFrame.features();
  for (const map::MapPoint* observed : keyFrame.observedMapPoints()) {
    if (observed == nullptr) {
      continue;
    }
    if (observed->isBad()) {
      ++report.skippedBadPoint;
      continue;
    }
    const std::optional<std::size_t> featureIndex = keyFrame.featureIndexOf(observed);
    if (!featureIndex.has_value() || *featureIndex >= frameFeatures.keyPoints.size()) {
      ++report.skippedNoFeature;
      continue;
    }
    const Eigen::Vector2d pixel = frameFeatures.keyPoints[*featureIndex].pixel;
    const std::optional<ObservationProbe> probe =
        probeObservation(*observed, keyFrame, *camera, pixel, config);
    if (!probe.has_value()) {
      ++report.skippedUnprojectable;
      continue;
    }
    tally(*probe, config.inlierThresholdPixels, report);
  }
}

/// 段内按能量（残差平方和）降序：第一行永远是最该动的地方。
void sortByContribution(std::vector<ResidualRow>& rows) {
  std::stable_sort(rows.begin(), rows.end(), [](const ResidualRow& lhs, const ResidualRow& rhs) {
    return lhs.bucket.sumSquared > rhs.bucket.sumSquared;
  });
}

}  // namespace

void ResidualBucket::add(double pixels, double threshold) {
  if (!std::isfinite(pixels) || pixels < 0.0) {
    return;
  }
  ++samples;
  sumSquared += pixels * pixels;
  sumAbsolute += pixels;
  if (pixels > threshold) {
    ++overThreshold;
  }
}

double ResidualBucket::rmsPixels() const {
  if (samples == 0) {
    return 0.0;
  }
  return std::sqrt(sumSquared / static_cast<double>(samples));
}

double ResidualBucket::meanPixels() const {
  if (samples == 0) {
    return 0.0;
  }
  return sumAbsolute / static_cast<double>(samples);
}

double ResidualBucket::overThresholdRatio() const {
  if (samples == 0) {
    return 0.0;
  }
  return static_cast<double>(overThreshold) / static_cast<double>(samples);
}

double FrontendResidualReport::shareOf(const ResidualBucket& bucket) const {
  if (!(all.sumSquared > 0.0)) {
    return 0.0;
  }
  return bucket.sumSquared / all.sumSquared;
}

double FrontendResidualReport::rmsWithout(const ResidualBucket& bucket) const {
  if (!(all.sumSquared > 0.0) || bucket.samples >= all.samples) {
    return 0.0;
  }
  const double remainingSquared = all.sumSquared - bucket.sumSquared;
  if (!(remainingSquared > 0.0)) {
    return 0.0;
  }
  const auto remaining = static_cast<double>(all.samples - bucket.samples);
  return std::sqrt(remainingSquared / remaining);
}

FrontendResidualReport collectFrontendResiduals(const map::Map& map,
                                                const FrontendResidualConfig& config) {
  FrontendResidualReport report;
  report.thresholdPixels = config.inlierThresholdPixels;
  initializeObservationCountRows(report);
  initializeSourceRows(report);
  initializeDepthRows(report);
  initializeGridRows(report, config);

  for (const map::KeyFrame* keyFrame : map.keyFrames()) {
    if (keyFrame == nullptr) {
      continue;
    }
    if (keyFrame->isBad()) {
      ++report.skippedBadKeyFrame;
      continue;
    }
    accumulateKeyFrame(*keyFrame, config, report);
  }

  sortByContribution(report.byObservationCount);
  sortByContribution(report.bySource);
  sortByContribution(report.byDepthBand);
  sortByContribution(report.byGridCell);
  return report;
}

}  // namespace sfc_slam::system
