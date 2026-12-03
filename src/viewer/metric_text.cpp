#include "viewer/metric_text.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <string>

#include <QStringList>

namespace sfc_slam::viewer {
namespace {

/// 九段的显示名与分母种类。顺序与 `StageTimings` 的声明一致，改字段时两边一起改。
struct StageRow {
  const char* label;
  double millis;
  bool perKeyFrame;  ///< true 表示只在插帧时跑，均值按关键帧摊
};

/// 面板一行最多列三段：再多就挤成一片，而优先级判断前三段就够。
constexpr std::size_t kTopStageCount = 3;
/// 小于这个数就当没跑过，不占显示位。
constexpr double kNegligibleMillis = 0.05;
/// 占比小于这个数按 0% 显示，避免一排「0%」。
constexpr double kMinVisibleSharePercent = 0.5;

[[nodiscard]] std::array<StageRow, 9> makeRows(const system::StageTimings& timings) {
  return {{
      {"读帧", timings.ioMillis, false},
      {"提取", timings.extractMillis, false},
      {"线段", timings.lineMillis, false},
      {"跟踪", timings.trackMillis, false},
      {"融合", timings.fuseMillis, true},
      {"三角化", timings.triangulateMillis, true},
      {"局部BA", timings.baMillis, true},
      {"剔除", timings.cullMillis, true},
      {"闭环", timings.loopMillis, false},
  }};
}

/// 每段的分母：插帧那几段按关键帧数摊，其余按帧数摊。
[[nodiscard]] double divisorFor(const StageRow& row, const system::StageTimings& timings) {
  const std::size_t count = row.perKeyFrame ? timings.keyFrames : timings.frames;
  return count == 0 ? 0.0 : static_cast<double>(count);
}

/// 一行的「均值 ms」。分母为 0（还没跑过）时返回 0，不做除法。
[[nodiscard]] double meanMillis(const StageRow& row, const system::StageTimings& timings) {
  const double divisor = divisorFor(row, timings);
  return divisor <= 0.0 ? 0.0 : row.millis / divisor;
}

[[nodiscard]] double sharePercent(double millis, double totalMillis) {
  if (totalMillis <= 0.0) {
    return 0.0;
  }
  return millis / totalMillis * 100.0;
}

[[nodiscard]] QString formatPercent(double percent) {
  if (percent < kMinVisibleSharePercent) {
    return QStringLiteral("0%");
  }
  return QStringLiteral("%1%").arg(percent, 0, 'f', percent < 10.0 ? 1 : 0);
}

}  // namespace

QString formatStageBreakdown(const system::StageTimings& timings) {
  const double total = timings.totalMillis();
  if (total <= 0.0) {
    return QStringLiteral("—");
  }

  std::array<StageRow, 9> rows = makeRows(timings);
  std::sort(rows.begin(), rows.end(), [](const StageRow& left, const StageRow& right) {
    return left.millis > right.millis;
  });

  QStringList parts;
  for (std::size_t index = 0; index < rows.size() && parts.size() < kTopStageCount; ++index) {
    const StageRow& row = rows[index];
    if (row.millis < kNegligibleMillis) {
      continue;
    }
    parts << QStringLiteral("%1 %2ms %3")
                 .arg(QString::fromUtf8(row.label))
                 .arg(meanMillis(row, timings), 0, 'f', 1)
                 .arg(formatPercent(sharePercent(row.millis, total)));
  }

  return parts.isEmpty() ? QStringLiteral("—") : parts.join(QStringLiteral(" · "));
}

QString formatStageDetail(const system::StageTimings& timings) {
  const double total = timings.totalMillis();
  const std::array<StageRow, 9> rows = makeRows(timings);

  QStringList lines;
  lines << QStringLiteral("分段耗时（每段 = 累计 / 该段触发次数）");
  for (const StageRow& row : rows) {
    const double divisor = divisorFor(row, timings);
    const QString divisorText = divisor <= 0.0
                                    ? QStringLiteral("-")
                                    : QString::number(static_cast<long long>(divisor));
    lines << QStringLiteral("  %1  累计 %2 ms  均值 %3 ms  占比 %4  (%5 次)")
                 .arg(QString::fromUtf8(row.label), -6)
                 .arg(row.millis, 0, 'f', 1)
                 .arg(meanMillis(row, timings), 0, 'f', 2)
                 .arg(formatPercent(sharePercent(row.millis, total)), -5)
                 .arg(divisorText);
  }
  lines << QStringLiteral("合计 %1 ms ／ %2 帧 ／ %3 关键帧")
               .arg(total, 0, 'f', 1)
               .arg(timings.frames)
               .arg(timings.keyFrames);
  return lines.join(QLatin1Char('\n'));
}

QString formatBackendLine(const system::BackendStats& stats, bool enabled) {
  if (!enabled) {
    return QStringLiteral("后台 BA 已关闭（localMapping.asyncLocalBa = false）");
  }
  const QString state = stats.busy ? QStringLiteral("计算中") : QStringLiteral("待命");
  QString line = QStringLiteral("后台 BA %1  提交 %2 / 写回 %3 / 丢弃 %4 / 失败 %5")
                     .arg(state)
                     .arg(stats.submitted)
                     .arg(stats.applied)
                     .arg(stats.discarded)
                     .arg(stats.solverFailures);
  if (stats.totalSolveMillis > 0.0) {
    line += QStringLiteral("  ·  累计 %1 ms").arg(stats.totalSolveMillis, 0, 'f', 0);
  }
  return line;
}

}  // namespace sfc_slam::viewer
