#include "system/stage_timings.h"

#include <spdlog/spdlog.h>

#include <array>
#include <cstddef>
#include <string_view>

namespace sfc_slam::system {

namespace {

/// 一段耗时的取样：名字、累计毫秒、占比基准（0 表示不参与占比）。
struct StageRow {
  std::string_view name;
  double millis;
};

constexpr double kMillisecondsPerSecond = 1000.0;
constexpr double kPercentScale = 100.0;

}  // namespace

double StageTimings::totalMillis() const {
  return ioMillis + extractMillis + lineMillis + trackMillis + fuseMillis + triangulateMillis +
         baMillis + cullMillis + loopMillis;
}

void StageTimings::logSummary() const {
  const double total = totalMillis();
  if (total <= 0.0) {
    return;
  }
  const std::array<StageRow, 9> rows{{
      {"io", ioMillis},
      {"extract", extractMillis},
      {"line", lineMillis},
      {"track", trackMillis},
      {"fuse", fuseMillis},
      {"triangulate", triangulateMillis},
      {"ba", baMillis},
      {"cull", cullMillis},
      {"loop", loopMillis},
  }};

  spdlog::info("System: 分段耗时合计 {:.1f} s（{} 帧，{} 关键帧）", total / kMillisecondsPerSecond,
               frames, keyFrames);
  // 按占比降序打印，第一行永远是最该动的地方，省得读者自己在七个数字里比较。
  std::array<StageRow, 9> sorted = rows;
  for (std::size_t i = 0; i < sorted.size(); ++i) {
    for (std::size_t j = i + 1; j < sorted.size(); ++j) {
      if (sorted[j].millis > sorted[i].millis) {
        const StageRow swapped = sorted[i];
        sorted[i] = sorted[j];
        sorted[j] = swapped;
      }
    }
  }
  for (const StageRow& row : sorted) {
    const double share = row.millis / total * kPercentScale;
    const double perFrame = frames > 0 ? row.millis / static_cast<double>(frames) : 0.0;
    spdlog::info("System:   {:>12} {:>9.1f} s  占比 {:>5.1f}%  每帧均摊 {:>7.3f} ms", row.name,
                 row.millis / kMillisecondsPerSecond, share, perFrame);
  }
}

ScopedStageTimer::ScopedStageTimer(double& target)
    : mTarget(target), mStart(std::chrono::steady_clock::now()) {}

ScopedStageTimer::~ScopedStageTimer() {
  const std::chrono::duration<double, std::milli> elapsed = std::chrono::steady_clock::now() - mStart;
  mTarget += elapsed.count();
}

}  // namespace sfc_slam::system
