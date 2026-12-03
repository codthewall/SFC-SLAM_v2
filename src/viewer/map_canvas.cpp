#include "viewer/map_canvas.h"

#include <QFont>
#include <QFontMetrics>
#include <QLineF>
#include <QMouseEvent>
#include <QPainter>
#include <QPolygonF>
#include <QVector>
#include <QWheelEvent>

#include <algorithm>
#include <cstdint>
#include <unordered_map>
#include <array>
#include <cmath>
#include <algorithm>
#include <limits>

#include <Eigen/Geometry>

#include "viewer/map_canvas_style.h"
#include "viewer/theme.h"

namespace sfc_slam::viewer {

MapCanvas::MapCanvas(QWidget* parent) : QWidget(parent) {
  setMinimumSize(320, 240);
  setEmptyHint(QStringLiteral("等待数据"));
  // 拖动要拿到按下之后的移动事件，所以必须开鼠标跟踪。
  setMouseTracking(true);
}

void MapCanvas::setMap(std::shared_ptr<const MapSnapshot> map) {
  mMap = std::move(map);
  update();
}

void MapCanvas::setGroundTruth(std::vector<Eigen::Vector3f> points) {
  mGroundTruth = std::move(points);
  update();
}

void MapCanvas::setTrajectoryError(bool hasError, double currentMeters, double maxMeters) {
  mHasError = hasError;
  mCurrentErrorMeters = currentMeters;
  mMaxErrorMeters = maxMeters;
  update();
}

void MapCanvas::setBackendStatus(bool busy, const QString& text) {
  // 只在真的变了才 update：这个值每帧都会送进来，无脑重画会把 3D 面板拖到 15 Hz 以下。
  if (mBackendBusy == busy && mBackendText == text) {
    return;
  }
  mBackendBusy = busy;
  mBackendText = text;
  update();
}

void MapCanvas::setEmptyHint(const QString& hint) {
  mEmptyHint = hint;
  update();
}

void MapCanvas::setMapPointsVisible(bool visible) {
  if (mShowMapPoints == visible) {
    return;
  }
  mShowMapPoints = visible;
  update();
}

void MapCanvas::setTrajectoryVisible(bool visible) {
  if (mShowTrajectory == visible) {
    return;
  }
  mShowTrajectory = visible;
  update();
}

void MapCanvas::setKeyFramesVisible(bool visible) {
  if (mShowKeyFrames == visible) {
    return;
  }
  mShowKeyFrames = visible;
  update();
}

void MapCanvas::resetView() {
  mYawRadians = 0.61F;
  mPitchRadians = 0.44F;
  mZoom = 1.0F;
  mPan = QPointF(0.0, 0.0);
  update();
}

MapCanvas::ViewProjection MapCanvas::computeProjection() const {
  ViewProjection view;
  if (mMap == nullptr) {
    return view;
  }

  // 包围盒：点云 + 轨迹 + 当前位姿 + 真值都要照顾到，否则「点在视野里、相机却跑出画面」。
  Eigen::Vector3f minimum = Eigen::Vector3f::Constant(std::numeric_limits<float>::max());
  Eigen::Vector3f maximum = Eigen::Vector3f::Constant(std::numeric_limits<float>::lowest());
  bool any = false;

  const auto extend = [&minimum, &maximum, &any](const Eigen::Vector3f& point) {
    minimum = minimum.cwiseMin(point);
    maximum = maximum.cwiseMax(point);
    any = true;
  };

  if (mMap->mapPoints != nullptr) {
    for (const Eigen::Vector3f& point : *mMap->mapPoints) {
      extend(point);
    }
  }
  for (const Eigen::Vector3f& point : mMap->trajectory) {
    extend(point);
  }
  for (const Eigen::Vector3f& point : mGroundTruth) {
    extend(point);
  }
  if (mMap->currentPose.has_value()) {
    extend(mMap->currentPose->block<3, 1>(0, 3).cast<float>());
  }

  if (!any) {
    return view;
  }

  view.center = (minimum + maximum) * 0.5F;
  const Eigen::Vector3f extent = maximum - minimum;
  const float widest = std::max({extent.x(), extent.y(), extent.z(), 0.15F});
  view.frustumSize = widest * canvas_style::kFrustumScaleFactor;

  view.rotation = (Eigen::AngleAxisf(mYawRadians, Eigen::Vector3f::UnitZ()) *
                   Eigen::AngleAxisf(-mPitchRadians, Eigen::Vector3f::UnitX()))
                      .toRotationMatrix();

  const float usable = static_cast<float>(std::min(width(), height())) * canvas_style::kFitRatio;
  view.scale = usable / widest * mZoom;
  view.valid = view.scale > 0.0F;
  return view;
}

QPointF MapCanvas::project(const Eigen::Vector3f& point, const ViewProjection& view) const {
  const Eigen::Vector3f local = view.rotation * (point - view.center);
  // 屏幕 y 轴朝下，世界里 z 朝上：y 取负，画面才不是上下颠倒的。
  return QPointF(width() * 0.5 + mPan.x() + local.x() * view.scale,
                 height() * 0.5 + mPan.y() - local.z() * view.scale);
}

void MapCanvas::paintOverlays(QPainter& painter) const {
  QFont font = painter.font();
  font.setFamily(theme::fontFamily());
  font.setPixelSize(theme::captionPixelSize());
  painter.setFont(font);

  // 图例只列当前**打开**的层：列了却没画，比不列更让人困惑。
  QStringList items;
  if (mShowMapPoints) {
    items.append(QStringLiteral("地图点"));
  }
  if (mShowTrajectory) {
    items.append(QStringLiteral("轨迹"));
  }
  if (mShowKeyFrames) {
    items.append(QStringLiteral("关键帧"));
  }
  if (!mGroundTruth.empty()) {
    items.append(QStringLiteral("真值"));
  }

  const QFontMetrics metrics(font);
  if (!items.isEmpty()) {
    const QString text = items.join(QStringLiteral(" · "));
    painter.setPen(Qt::NoPen);
    QColor background = theme::color(theme::panel());
    background.setAlphaF(0.82F);
    painter.setBrush(background);
    const QRect box(10, 10, metrics.horizontalAdvance(text) + 16, metrics.height() + 6);
    painter.drawRoundedRect(box, 6, 6);
    painter.setPen(theme::color(theme::textMuted()));
    painter.drawText(box, Qt::AlignCenter, text);
  }

  // 后台 BA 徽章放右上：图例占左上、误差占右下，右上本来是空的。只在忙时出现，
  // 出现即代表「这一帧的位姿可能还会被后台改写」，点云/视锥短暂错位不用怀疑。
  if (mBackendBusy && !mBackendText.isEmpty()) {
    const int badgeWidth = metrics.horizontalAdvance(mBackendText) + 16;
    const QRect badgeBox(width() - badgeWidth - 10, 10, badgeWidth, metrics.height() + 6);
    painter.setPen(Qt::NoPen);
    QColor badgeBackground = theme::color(theme::brandLight());
    badgeBackground.setAlphaF(0.92F);
    painter.setBrush(badgeBackground);
    painter.drawRoundedRect(badgeBox, 6, 6);
    painter.setPen(theme::color(theme::onBrand()));
    painter.drawText(badgeBox, Qt::AlignCenter, mBackendText);
  }

  // 误差读数放右下：右上要留给图例，左下会跟画布的空白撞上。
  if (!mHasError) {
    return;
  }
  const QString errorText =
      QStringLiteral("最大误差 %1 · 当前 %2")
          .arg(canvas_style::formatDistance(mMaxErrorMeters), canvas_style::formatDistance(mCurrentErrorMeters));
  const int textWidth = metrics.horizontalAdvance(errorText) + 16;
  const QRect errorBox(width() - textWidth - 10, height() - metrics.height() - 16, textWidth,
                       metrics.height() + 6);

  painter.setPen(Qt::NoPen);
  QColor background = theme::color(theme::panel());
  background.setAlphaF(0.82F);
  painter.setBrush(background);
  painter.drawRoundedRect(errorBox, 6, 6);
  // 超过 5 cm 视为跑飞：数字变红，不用再去看轨迹才知道出事了。
  painter.setPen(mMaxErrorMeters > 0.05 ? theme::color(theme::dangerText())
                                        : theme::color(theme::textMuted()));
  painter.drawText(errorBox, Qt::AlignCenter, errorText);
}

void MapCanvas::paintEvent(QPaintEvent* event) {
  Q_UNUSED(event);
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing, true);

  const QRectF area = rect();
  painter.fillRect(area, theme::color(theme::mapBackground()));

  const ViewProjection view = computeProjection();
  const bool hasContent = view.valid && (mMap != nullptr && (mMap->hasMap() ||
                                                            !mMap->trajectory.empty()));
  if (!hasContent && mGroundTruth.size() < 2) {
    // 「没有数据」与「有数据但全在视野外」必须能区分，所以提示语由调用方给。
    painter.setPen(theme::color(theme::textMuted()));
    painter.drawText(area, Qt::AlignCenter, mEmptyHint);
    return;
  }

  if (view.valid) {
    if (mShowMapPoints) {
      paintPointCloud(painter, view);
    }
    paintGroundTruth(painter, view);
    if (mShowKeyFrames) {
      paintKeyFrames(painter, view);
    }
    if (mShowTrajectory) {
      paintTrajectory(painter, view);
    }
    paintCurrentPose(painter, view);
  }
  paintOverlays(painter);
}

void MapCanvas::mousePressEvent(QMouseEvent* event) {
  mLastMousePosition = event->pos();
  if (event->button() == Qt::LeftButton) {
    mOrbiting = true;
  } else if (event->button() == Qt::MiddleButton || event->button() == Qt::RightButton) {
    mPanning = true;
  }
  QWidget::mousePressEvent(event);
}

void MapCanvas::mouseMoveEvent(QMouseEvent* event) {
  const QPoint delta = event->pos() - mLastMousePosition;
  mLastMousePosition = event->pos();

  if (mOrbiting) {
    mYawRadians += static_cast<float>(delta.x()) * canvas_style::kOrbitRadiansPerPixel;
    mPitchRadians = std::clamp(mPitchRadians + static_cast<float>(delta.y()) * canvas_style::kOrbitRadiansPerPixel,
                               -canvas_style::kPitchLimit, canvas_style::kPitchLimit);
    update();
  } else if (mPanning) {
    mPan += QPointF(delta);
    update();
  }
  QWidget::mouseMoveEvent(event);
}

void MapCanvas::mouseReleaseEvent(QMouseEvent* event) {
  if (event->button() == Qt::LeftButton) {
    mOrbiting = false;
  } else if (event->button() == Qt::MiddleButton || event->button() == Qt::RightButton) {
    mPanning = false;
  }
  QWidget::mouseReleaseEvent(event);
}

void MapCanvas::mouseDoubleClickEvent(QMouseEvent* event) {
  // 双击复位：拖歪了总要能一键回到默认视角，否则每次都得手动找回来。
  resetView();
  QWidget::mouseDoubleClickEvent(event);
}

void MapCanvas::wheelEvent(QWheelEvent* event) {
  const int steps = event->angleDelta().y();
  if (steps == 0) {
    return;
  }
  mZoom = std::clamp(mZoom * (steps > 0 ? canvas_style::kZoomStep : 1.0F / canvas_style::kZoomStep), 0.15F, 40.0F);
  update();
  event->accept();
}

}  // namespace sfc_slam::viewer
