#include "viewer/parameter_dialog.h"

#include <QDialogButtonBox>
#include <QFont>
#include <QGridLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QTabWidget>
#include <QVBoxLayout>
#include <QWidget>

#include "viewer/theme.h"

namespace sfc_slam::viewer {

namespace {

/// 弹窗尺寸与设计稿一致（Modal A：720×760）。
constexpr int kDialogWidth = 720;
constexpr int kDialogHeight = 760;
/// 名称列宽：够放「深度换算 depthScale」这类最长标签，又不把值列挤到边缘。
constexpr int kNameColumnWidth = 220;
/// 只读值的行高。QLineEdit 默认高度比设计稿的表格行更松，压一下更接近稿子。
constexpr int kValueHeight = 26;

}  // namespace

QString formatNumber(double value) {
  // 参数里既有 458.654 也有 5000 这种整数：整数不带小数点，其余最多 6 位有效数字。
  if (value == static_cast<double>(static_cast<long long>(value))) {
    return QString::number(static_cast<long long>(value));
  }
  return QString::number(value, 'g', 6);
}

QString formatSwitch(bool value) { return value ? QStringLiteral("开") : QStringLiteral("关"); }

ParameterDialog::ParameterDialog(const io::Settings& settings, QWidget* parent)
    : QDialog(parent), mSettings(settings) {
  setWindowTitle(QStringLiteral("参数调整"));
  setModal(true);
  setFixedSize(kDialogWidth, kDialogHeight);

  mRoot = new QVBoxLayout(this);
  mRoot->setContentsMargins(theme::cardPadding(), theme::cardPadding(), theme::cardPadding(),
                            theme::cardPadding());
  mRoot->setSpacing(theme::gap());

  buildHeader();
  buildTabs();
  buildFooter();
}

void ParameterDialog::buildHeader() {
  auto* title = new QLabel(QStringLiteral("参数调整"), this);
  title->setObjectName(QStringLiteral("CardTitle"));
  mRoot->addWidget(title);

  auto* hint = new QLabel(
      QStringLiteral("下面是本次运行真正生效的参数（只读）。改参数要重建 SLAM 流水线，"
                     "那部分在下一步交付。"),
      this);
  hint->setObjectName(QStringLiteral("StatusText"));
  hint->setWordWrap(true);
  mRoot->addWidget(hint);
}

void ParameterDialog::buildTabs() {
  mTabs = new QTabWidget(this);
  mTabs->setObjectName(QStringLiteral("ParameterTabs"));
  mTabs->addTab(buildCameraTab(), QStringLiteral("相机内参"));
  mTabs->addTab(buildExtractorTab(), QStringLiteral("特征提取"));
  mTabs->addTab(buildTrackingTab(), QStringLiteral("跟踪与匹配"));
  mTabs->addTab(buildBackendTab(), QStringLiteral("后端优化"));
  mRoot->addWidget(mTabs, 1);
}

void ParameterDialog::buildFooter() {
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, this);
  buttons->button(QDialogButtonBox::Close)->setText(QStringLiteral("关闭"));
  auto* reset = buttons->addButton(QStringLiteral("恢复默认"), QDialogButtonBox::ResetRole);
  reset->setToolTip(QStringLiteral("只把页签滚回第一页，不改磁盘上的配置文件"));
  connect(reset, &QPushButton::clicked, this, &ParameterDialog::scrollToTop);
  connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
  mRoot->addWidget(buttons);
}

void ParameterDialog::scrollToTop() {
  if (mTabs != nullptr) {
    mTabs->setCurrentIndex(0);
  }
}

int ParameterDialog::addRow(QGridLayout* grid, int row, const QString& name, const QString& value,
                            const QString& tooltip) {
  auto* label = new QLabel(name, this);
  label->setObjectName(QStringLiteral("StatusText"));
  label->setMinimumWidth(kNameColumnWidth);
  if (!tooltip.isEmpty()) {
    label->setToolTip(tooltip);
  }

  // 用只读 QLineEdit 而不是 QLabel：值可以直接选中复制。
  auto* field = new QLineEdit(value, this);
  field->setReadOnly(true);
  field->setFrame(false);
  field->setFixedHeight(kValueHeight);
  field->setCursorPosition(0);
  field->setToolTip(value);
  QFont mono = field->font();
  mono.setFamily(QStringLiteral("Consolas"));
  field->setFont(mono);

  grid->addWidget(label, row, 0);
  grid->addWidget(field, row, 1);
  return row + 1;
}

QWidget* ParameterDialog::buildCameraTab() {
  auto* page = new QWidget(this);
  auto* grid = new QGridLayout(page);
  grid->setContentsMargins(theme::cardPadding(), theme::cardPadding(), theme::cardPadding(),
                           theme::cardPadding());
  grid->setHorizontalSpacing(theme::gap());
  grid->setVerticalSpacing(6);
  grid->setColumnStretch(1, 1);

  const io::CameraSettings& camera = mSettings.camera;
  const camera::CameraIntrinsics& intrinsics = camera.intrinsics;
  int row = 0;
  row = addRow(grid, row, QStringLiteral("模型"), QString::fromStdString(camera.type),
               QStringLiteral("首版只支持 PinholeRGBD"));
  row = addRow(grid, row, QStringLiteral("焦距 fx"), formatNumber(intrinsics.fx));
  row = addRow(grid, row, QStringLiteral("焦距 fy"), formatNumber(intrinsics.fy));
  row = addRow(grid, row, QStringLiteral("光心 cx"), formatNumber(intrinsics.cx));
  row = addRow(grid, row, QStringLiteral("光心 cy"), formatNumber(intrinsics.cy));
  row = addRow(grid, row, QStringLiteral("畸变 k1"), formatNumber(intrinsics.k1));
  row = addRow(grid, row, QStringLiteral("畸变 k2"), formatNumber(intrinsics.k2));
  row = addRow(grid, row, QStringLiteral("畸变 p1"), formatNumber(intrinsics.p1));
  row = addRow(grid, row, QStringLiteral("畸变 p2"), formatNumber(intrinsics.p2));
  row = addRow(grid, row, QStringLiteral("畸变 k3"), formatNumber(intrinsics.k3));
  row = addRow(grid, row, QStringLiteral("图像尺寸"),
               QStringLiteral("%1 × %2").arg(intrinsics.width).arg(intrinsics.height));
  row = addRow(grid, row, QStringLiteral("深度换算 depthScale"), formatNumber(camera.depthScale),
               QStringLiteral("深度原始值 → 米。TUM 为 5000"));
  row = addRow(grid, row, QStringLiteral("深度标定修正"),
               formatNumber(camera.depthScaleCorrection),
               QStringLiteral("乘在米制深度上的实测修正系数，1.0 表示不修正"));
  row = addRow(grid, row, QStringLiteral("深度有效范围"),
               QStringLiteral("%1 – %2 m").arg(formatNumber(camera.depthMin),
                                               formatNumber(camera.depthMax)));
  row = addRow(grid, row, QStringLiteral("标称帧率"), formatNumber(camera.fps));
  grid->setRowStretch(row, 1);
  return page;
}

QWidget* ParameterDialog::buildExtractorTab() {
  auto* page = new QWidget(this);
  auto* grid = new QGridLayout(page);
  grid->setContentsMargins(theme::cardPadding(), theme::cardPadding(), theme::cardPadding(),
                           theme::cardPadding());
  grid->setHorizontalSpacing(theme::gap());
  grid->setVerticalSpacing(6);
  grid->setColumnStretch(1, 1);

  const features::OrbExtractorConfig& config = mSettings.orbExtractor;
  int row = 0;
  row = addRow(grid, row, QStringLiteral("最大特征点数"), QString::number(config.nFeatures));
  row = addRow(grid, row, QStringLiteral("金字塔层数"), QString::number(config.nLevels));
  row = addRow(grid, row, QStringLiteral("尺度因子"), formatNumber(config.scaleFactor));
  row = addRow(grid, row, QStringLiteral("FAST 阈值"), QString::number(config.fastThreshold));
  row = addRow(grid, row, QStringLiteral("FAST 最低阈值"),
               QString::number(config.minFastThreshold),
               QStringLiteral("跟踪吃力时自适应下调到这一档"));
  row = addRow(grid, row, QStringLiteral("网格边长"), QString::number(config.gridCellSize),
               QStringLiteral("按网格分配特征点，避免全挤在纹理强的角落"));
  row = addRow(grid, row, QStringLiteral("边缘留白"), QString::number(config.edgeThreshold));
  row = addRow(grid, row, QStringLiteral("描述子 patch"), QString::number(config.patchSize));
  grid->setRowStretch(row, 1);
  return page;
}

QWidget* ParameterDialog::buildTrackingTab() {
  auto* page = new QWidget(this);
  auto* grid = new QGridLayout(page);
  grid->setContentsMargins(theme::cardPadding(), theme::cardPadding(), theme::cardPadding(),
                           theme::cardPadding());
  grid->setHorizontalSpacing(theme::gap());
  grid->setVerticalSpacing(6);
  grid->setColumnStretch(1, 1);

  const io::TrackingSettings& tracking = mSettings.tracking;
  const features::FeatureMatcherConfig& matcher = mSettings.featureMatcher;
  int row = 0;
  row = addRow(grid, row, QStringLiteral("PnP 重投影误差"),
               QStringLiteral("%1 px").arg(formatNumber(tracking.pnpReprojectionError)));
  row = addRow(grid, row, QStringLiteral("PnP 最小内点"), QString::number(tracking.minInliers));
  row = addRow(grid, row, QStringLiteral("PnP 迭代上限"), QString::number(tracking.pnpIterations));
  row = addRow(grid, row, QStringLiteral("匹配搜索半径"),
               QStringLiteral("%1 px").arg(formatNumber(tracking.matchSearchRadius)));
  row = addRow(grid, row, QStringLiteral("跟踪 ratio 阈值"),
               formatNumber(tracking.matchRatioTest));
  row = addRow(grid, row, QStringLiteral("匹配 ratio 阈值"), formatNumber(matcher.nnRatio),
               QStringLiteral("描述子最近/次近的比值上限，越小越严"));
  row = addRow(grid, row, QStringLiteral("RANSAC 误差阈值"),
               QStringLiteral("%1 px").arg(formatNumber(matcher.ransacThreshold)));
  row = addRow(grid, row, QStringLiteral("关键帧间隔"),
               QStringLiteral("%1 – %2 帧").arg(tracking.minFramesBetweenKeyFrames)
                   .arg(tracking.maxFramesBetweenKeyFrames));
  grid->setRowStretch(row, 1);
  return page;
}

QWidget* ParameterDialog::buildBackendTab() {
  auto* page = new QWidget(this);
  auto* grid = new QGridLayout(page);
  grid->setContentsMargins(theme::cardPadding(), theme::cardPadding(), theme::cardPadding(),
                           theme::cardPadding());
  grid->setHorizontalSpacing(theme::gap());
  grid->setVerticalSpacing(6);
  grid->setColumnStretch(1, 1);

  const io::LocalMappingSettings& mapping = mSettings.localMapping;
  const io::LoopClosureSettings& loop = mSettings.loopClosure;
  int row = 0;
  row = addRow(grid, row, QStringLiteral("最小视差"),
               QStringLiteral("%1°").arg(formatNumber(mapping.minParallaxDeg)));
  row = addRow(grid, row, QStringLiteral("BA 重投影误差上限"),
               QStringLiteral("%1 px").arg(formatNumber(mapping.maxReprojectionError)));
  row = addRow(grid, row, QStringLiteral("三角化最少观测"),
               QString::number(mapping.minObservations));
  row = addRow(grid, row, QStringLiteral("异步局部 BA"), formatSwitch(mapping.asyncLocalBa),
               QStringLiteral("关掉时局部 BA 在 SLAM 线程同步跑，单帧耗时会明显变长"));
  row = addRow(grid, row, QStringLiteral("共视关键帧上限"),
               QString::number(mapping.maxCovisibleKeyFrames));
  row = addRow(grid, row, QStringLiteral("点融合半径"),
               QStringLiteral("%1 px").arg(formatNumber(mapping.fuseSearchRadiusPixels)));
  row = addRow(grid, row, QStringLiteral("使用实测深度"),
               formatSwitch(mapping.useMeasuredDepth));
  row = addRow(grid, row, QStringLiteral("回环检测"), formatSwitch(loop.enabled));
  row = addRow(grid, row, QStringLiteral("回环候选半径"),
               QStringLiteral("%1 m").arg(formatNumber(loop.candidateRadiusMeters)));
  row = addRow(grid, row, QStringLiteral("回环最少对应"),
               QString::number(loop.minCorrespondences));
  grid->setRowStretch(row, 1);
  return page;
}

}  // namespace sfc_slam::viewer
