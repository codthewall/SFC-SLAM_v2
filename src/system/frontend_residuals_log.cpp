#include "system/frontend_residuals.h"

#include <spdlog/spdlog.h>

#include <cstddef>
#include <string>
#include <vector>

namespace sfc_slam::system {

namespace {

/// 打一行分桶结果。
///
/// 单独抽出来只是因为循环体里要塞下「占比、剔除后 RMS、超阈值比例」三列，
/// 全挤在 spdlog 调用里读不成句子。
void logRow(const ResidualRow& row, const FrontendResidualReport& report) {
  spdlog::info("FrontendResiduals:   {:>22} 样本 {:>7}  RMS {:>8.3f} px  均值 {:>7.3f} px  "
               "超 {:.1f}px {:>5.1f}%  能量占比 {:>5.1f}%  剔除后 RMS {:>7.3f} px",
               row.label, row.bucket.samples, row.bucket.rmsPixels(), row.bucket.meanPixels(),
               report.thresholdPixels, row.bucket.overThresholdRatio() * 100.0,
               report.shareOf(row.bucket) * 100.0, report.rmsWithout(row.bucket));
}

/// 打一个维度：标题一行 + 各桶（空桶跳过）。
void logDimension(const char* title, const std::vector<ResidualRow>& rows,
                  const FrontendResidualReport& report) {
  spdlog::info("FrontendResiduals: [{}]", title);
  for (const ResidualRow& row : rows) {
    if (row.bucket.samples == 0) {
      continue;
    }
    logRow(row, report);
  }
}

}  // namespace

void logFrontendResiduals(const FrontendResidualReport& report) {
  if (report.observations == 0) {
    spdlog::info("FrontendResiduals: 没有可统计的观测（参与统计 {} 帧）", report.keyFrames);
    return;
  }
  spdlog::info("FrontendResiduals: 全量 {} 帧 {} 条观测，RMS {:.3f} px，均值 {:.3f} px，"
               "超 {:.1f} px 占比 {:.1f}%",
               report.keyFrames, report.observations, report.all.rmsPixels(),
               report.all.meanPixels(), report.thresholdPixels,
               report.all.overThresholdRatio() * 100.0);
  if (report.skippedBadKeyFrame != 0 || report.skippedBadPoint != 0 ||
      report.skippedNoFeature != 0 || report.skippedNoCamera != 0 ||
      report.skippedUnprojectable != 0) {
    // 跳过计数同时是「地图自洽度」的旁证：跳过很多说明大量观测已经对不上，
    // 那比残差大小本身更值得先处理。
    spdlog::info("FrontendResiduals: 跳过 坏帧 {} 坏点 {} 无特征 {} 无相机 {} 投影失败 {}",
                 report.skippedBadKeyFrame, report.skippedBadPoint, report.skippedNoFeature,
                 report.skippedNoCamera, report.skippedUnprojectable);
  }
  // 段内已按能量降序，第一行永远是最该动的地方。
  logDimension("按观测数", report.byObservationCount, report);
  logDimension("按建点来源", report.bySource, report);
  logDimension("按实测深度", report.byDepthBand, report);
  logDimension("按图像网格", report.byGridCell, report);
}

}  // namespace sfc_slam::system
