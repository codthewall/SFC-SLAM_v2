#include "viewer/monitor_panel.h"

#include <QFontMetrics>
#include <QHBoxLayout>
#include <QLabel>
#include <QLocale>
#include <QProgressBar>
#include <QStyle>
#include <QVBoxLayout>

#include "viewer/theme.h"

namespace sfc_slam::viewer {

namespace {

/// 「标签 ............ 数值 单位」一行。
struct MetricRow {
  QHBoxLayout* layout = nullptr;
  QLabel* label = nullptr;
  QLabel* value = nullptr;
  QLabel* unit = nullptr;
};

MetricRow makeMetricRow(QWidget* parent, const QString& label, const QString& unit) {
  MetricRow row;
  row.layout = new QHBoxLayout();
  row.layout->setContentsMargins(0, 0, 0, 0);
  row.layout->setSpacing(6);

  row.label = new QLabel(label, parent);
  row.label->setObjectName(QStringLiteral("MetricLabel"));
  row.value = new QLabel(QStringLiteral("—"), parent);
  row.value->setObjectName(QStringLiteral("MetricValue"));
  row.value->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  row.unit = new QLabel(unit, parent);
  row.unit->setObjectName(QStringLiteral("MetricUnit"));

  row.layout->addWidget(row.label);
  row.layout->addStretch(1);
  row.layout->addWidget(row.value);
  row.layout->addWidget(row.unit);
  return row;
}

/// 细资源条：高 8、圆角 4，颜色全部来自 theme。
QProgressBar* makeResourceBar(QWidget* parent) {
  auto* bar = new QProgressBar(parent);
  bar->setRange(0, 100);
  bar->setValue(0);
  bar->setTextVisible(false);
  bar->setFixedHeight(8);
  bar->setStyleSheet(QStringLiteral(R"(
QProgressBar { background: %1; border: none; border-radius: 4px; }
QProgressBar::chunk { background: %2; border-radius: 4px; }
)")
                          .arg(theme::groove(), theme::brand()));
  return bar;
}

/// 千位分隔，避免「1234567 个地图点」这种数不清的数字。
QString formatCount(std::size_t count) {
  return QLocale(QLocale::C).toString(static_cast<qulonglong>(count));
}

/// 解释性那一行的省略宽度：面板 472 - 左右内边距 16×2，留 40 px 余量不顶到边框。
constexpr int kHintTextWidth = 400;

}  // namespace

MonitorPanel::MonitorPanel(QWidget* parent) : PanelWidget(parent) {
  setTitle(QStringLiteral("运行状态与资源监控"));

  auto* body = contentLayout();

  // 当前数据集
  const MetricRow datasetRow = makeMetricRow(this, QStringLiteral("当前数据集"), QString());
  mDataset = datasetRow.value;
  body->addLayout(datasetRow.layout);

  // 实时帧率（大号数字）
  auto* rateRow = new QHBoxLayout();
  rateRow->setContentsMargins(0, 0, 0, 0);
  rateRow->setSpacing(6);
  auto* rateLabel = new QLabel(QStringLiteral("实时帧率"), this);
  rateLabel->setObjectName(QStringLiteral("MetricLabel"));
  mFrameRate = new QLabel(QStringLiteral("—"), this);
  mFrameRate->setObjectName(QStringLiteral("MetricValueLarge"));
  mFrameRate->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  auto* rateUnit = new QLabel(QStringLiteral("Hz"), this);
  rateUnit->setObjectName(QStringLiteral("MetricUnit"));
  rateRow->addWidget(rateLabel);
  rateRow->addStretch(1);
  rateRow->addWidget(mFrameRate);
  rateRow->addWidget(rateUnit);
  body->addLayout(rateRow);

  // 跟踪状态徽章
  auto* statusRow = new QHBoxLayout();
  statusRow->setContentsMargins(0, 0, 0, 0);
  statusRow->setSpacing(6);
  auto* statusLabel = new QLabel(QStringLiteral("跟踪状态"), this);
  statusLabel->setObjectName(QStringLiteral("MetricLabel"));
  mStatus = new QLabel(QStringLiteral("未开始"), this);
  mStatus->setProperty("badge", QStringLiteral("true"));
  statusRow->addWidget(statusLabel);
  statusRow->addStretch(1);
  statusRow->addWidget(mStatus);
  body->addLayout(statusRow);

  // 四项计数
  const MetricRow frameMillis = makeMetricRow(this, QStringLiteral("单帧耗时"), QStringLiteral("ms"));
  mFrameMillis = frameMillis.value;
  body->addLayout(frameMillis.layout);

  // D2：单帧耗时下面紧跟「耗时分布」。放在这一行之后是因为它解释的正是上面那个数——
  // 总时长变大了到底花在哪段，不展开看不到。单独占一行而不做成「标签…数值」行：
  // 三段加起来四十多个字符，跟标题挤一行必然被省略号截断，截断后信息量为零。
  mStageSummary = new QLabel(QStringLiteral("—"), this);
  mStageSummary->setObjectName(QStringLiteral("MetricHint"));
  mStageSummary->setContentsMargins(0, 0, 0, 0);
  body->addWidget(mStageSummary);

  // D3：后台局部 BA 一行。这一行的用处不是「好看」，是回答「为什么点云比轨迹慢」。
  mBackendSummary = new QLabel(QStringLiteral("—"), this);
  mBackendSummary->setObjectName(QStringLiteral("MetricHint"));
  mBackendSummary->setContentsMargins(0, 0, 0, 0);
  body->addWidget(mBackendSummary);

  const MetricRow features = makeMetricRow(this, QStringLiteral("提取特征点"), QStringLiteral("个"));
  mFeatures = features.value;
  body->addLayout(features.layout);

  const MetricRow mapPoints = makeMetricRow(this, QStringLiteral("3D 地图点"), QStringLiteral("个"));
  mMapPoints = mapPoints.value;
  body->addLayout(mapPoints.layout);

  const MetricRow inliers = makeMetricRow(this, QStringLiteral("有效内点"), QStringLiteral("个"));
  mInliers = inliers.value;
  body->addLayout(inliers.layout);

  body->addSpacing(4);

  // 资源：CPU / 内存
  auto addResourceRow = [this, body](const QString& name, QProgressBar*& bar, QLabel*& text) {
    auto* row = new QHBoxLayout();
    row->setContentsMargins(0, 0, 0, 0);
    row->setSpacing(8);
    auto* label = new QLabel(name, this);
    label->setObjectName(QStringLiteral("MetricLabel"));
    label->setFixedWidth(36);
    bar = makeResourceBar(this);
    text = new QLabel(QStringLiteral("—"), this);
    text->setObjectName(QStringLiteral("MetricUnit"));
    text->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    text->setFixedWidth(52);
    row->addWidget(label);
    row->addWidget(bar, 1);
    row->addWidget(text);
    body->addLayout(row);
  };

  addResourceRow(QStringLiteral("CPU"), mCpuBar, mCpuText);
  addResourceRow(QStringLiteral("内存"), mMemoryBar, mMemoryText);
}

void MonitorPanel::setDatasetName(const QString& name) {
  // 长路径用中间省略：结尾的序列名比开头的盘符有用得多。
  const QFontMetrics metrics(mDataset->font());
  mDataset->setText(metrics.elidedText(name, Qt::ElideMiddle, 260));
  mDataset->setToolTip(name);
}

void MonitorPanel::setFrameRate(double fps) {
  mFrameRate->setText(fps > 0.0 ? QString::number(fps, 'f', 1) : QStringLiteral("—"));
}

void MonitorPanel::setTrackingStatus(const QString& text, bool isError) {
  mStatus->setText(text);
  mStatus->setProperty("badge", isError ? QStringLiteral("error") : QStringLiteral("true"));
  // 动态属性变了必须重新套用样式，否则 QSS 的选择器不会重算。
  mStatus->style()->unpolish(mStatus);
  mStatus->style()->polish(mStatus);
}

void MonitorPanel::setFrameMillis(double millis) {
  mFrameMillis->setText(millis > 0.0 ? QString::number(millis, 'f', 1) : QStringLiteral("—"));
}

void MonitorPanel::setStageSummary(const QString& summary, const QString& detail) {
  const QFontMetrics metrics(mStageSummary->font());
  mStageSummary->setText(metrics.elidedText(summary, Qt::ElideRight, kHintTextWidth));
  // tooltip 给九段全文：一行放不下，但判断「该动哪一段」恰恰需要全部数字。
  mStageSummary->setToolTip(detail);
}

void MonitorPanel::setBackendSummary(const QString& summary, bool busy) {
  const QFontMetrics metrics(mBackendSummary->font());
  mBackendSummary->setText(metrics.elidedText(summary, Qt::ElideRight, kHintTextWidth));
  mBackendSummary->setToolTip(summary);
  // 忙的时候换成强调色：这一行是「点云慢半拍」的解释，不动声色就等于没写。
  mBackendSummary->setProperty("busy", busy ? QStringLiteral("true") : QStringLiteral("false"));
  mBackendSummary->style()->unpolish(mBackendSummary);
  mBackendSummary->style()->polish(mBackendSummary);
}

void MonitorPanel::setFeatureCount(std::size_t count) {
  mFeatures->setText(count > 0 ? formatCount(count) : QStringLiteral("—"));
}

void MonitorPanel::setMapPointCount(std::size_t count) {
  mMapPoints->setText(count > 0 ? formatCount(count) : QStringLiteral("—"));
}

void MonitorPanel::setInlierCount(std::size_t count) {
  mInliers->setText(count > 0 ? formatCount(count) : QStringLiteral("—"));
}

void MonitorPanel::setCpuPercent(double percent) {
  const int clamped = qBound(0, static_cast<int>(percent + 0.5), 100);
  mCpuBar->setValue(clamped);
  mCpuText->setText(QStringLiteral("%1%").arg(clamped));
}

void MonitorPanel::setMemoryMegabytes(double megabytes) {
  if (megabytes <= 0.0) {
    mMemoryBar->setValue(0);
    mMemoryText->setText(QStringLiteral("—"));
    return;
  }
  // 资源条按 2 GiB 满格：这个进程实测在 300–800 MiB，2 GiB 留足了余量。
  constexpr double kFullScaleMegabytes = 2048.0;
  const int ratio = static_cast<int>(megabytes / kFullScaleMegabytes * 100.0 + 0.5);
  mMemoryBar->setValue(qBound(0, ratio, 100));
  mMemoryText->setText(QStringLiteral("%1 MB").arg(QString::number(megabytes, 'f', 0)));
}

void MonitorPanel::resetValues() {
  setDatasetName(QString());
  setFrameRate(0.0);
  setTrackingStatus(QStringLiteral("未开始"), false);
  setFrameMillis(0.0);
  setStageSummary(QStringLiteral("—"), QString());
  setBackendSummary(QStringLiteral("—"), false);
  setFeatureCount(0);
  setMapPointCount(0);
  setInlierCount(0);
  setCpuPercent(0.0);
  setMemoryMegabytes(0.0);
}

}  // namespace sfc_slam::viewer
