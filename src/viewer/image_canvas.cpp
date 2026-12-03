#include "viewer/image_canvas.h"

#include <QFontMetrics>
#include <QLineF>
#include <QPainter>
#include <QRect>
#include <QVector>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <chrono>
#include <cmath>

#include "viewer/theme.h"

namespace sfc_slam::viewer {

namespace {

/// 内点圆点半径（屏幕像素）。太小看不见，太大会糊住底下的图像内容。
constexpr double kInlierRadius = 2.0;
/// 未匹配/外点圆点半径：比内点小一圈，让内点在视觉上先跳出来。
constexpr double kOutlierRadius = 1.3;
/// 圆点不画描边，只用填充色；描边会让密集区糊成一片。
constexpr int kMatchLineAlpha = 150;
constexpr double kMatchLineWidth = 1.0;
constexpr int kOutlierAlpha = 130;

}  // namespace

ImageCanvas::ImageCanvas(QWidget* parent) : QWidget(parent) {
  setMinimumSize(320, 240);
  // 画布自己画底色：面板底色与视频区底色不同（设计稿 #FCFAF4 vs #E7E3D8）。
  setAutoFillBackground(false);
  setEmptyHint(QStringLiteral("尚未加载帧"));
}

void ImageCanvas::setImage(const QImage& image, const QString& caption) {
  mImage = image;
  mCaption = caption;
  update();
}

void ImageCanvas::setFeatures(std::vector<CanvasFeature> features) {
  mFeatures = std::move(features);
  update();
}

void ImageCanvas::clearImage() {
  mImage = QImage();
  mCaption.clear();
  mFeatures.clear();
  update();
}

void ImageCanvas::setEmptyHint(const QString& hint) {
  mEmptyHint = hint;
  update();
}

void ImageCanvas::setFeaturesVisible(bool visible) {
  if (mShowFeatures == visible) {
    return;
  }
  mShowFeatures = visible;
  update();
}

void ImageCanvas::setMatchesVisible(bool visible) {
  if (mShowMatches == visible) {
    return;
  }
  mShowMatches = visible;
  update();
}

QPointF ImageCanvas::toWidget(const QPointF& pixel, const QRect& destination) const {
  if (mImage.isNull()) {
    return {};
  }
  const double scaleX = static_cast<double>(destination.width()) / static_cast<double>(mImage.width());
  const double scaleY = static_cast<double>(destination.height()) / static_cast<double>(mImage.height());
  return QPointF(destination.left() + pixel.x() * scaleX, destination.top() + pixel.y() * scaleY);
}

void ImageCanvas::paintOverlay(QPainter& painter, const QRect& destination) const {
  if (mFeatures.empty()) {
    return;
  }

  // 匹配线先画：线段要从圆点底下穿过去，后画的圆点才不会被线覆盖。
  if (mShowMatches) {
    QVector<QLineF> lines;
    lines.reserve(static_cast<int>(mFeatures.size()));
    for (const CanvasFeature& feature : mFeatures) {
      if (!feature.hasReference) {
        continue;
      }
      lines.append(QLineF(toWidget(feature.referencePixel, destination),
                          toWidget(feature.pixel, destination)));
    }
    if (!lines.isEmpty()) {
      QColor lineColor = theme::color(theme::matchLine());
      lineColor.setAlpha(kMatchLineAlpha);
      painter.setPen(QPen(lineColor, kMatchLineWidth));
      painter.setBrush(Qt::NoBrush);
      painter.drawLines(lines);
    }
  }

  if (!mShowFeatures) {
    return;
  }

  QColor inlierColor = theme::color(theme::teal());
  QColor outlierColor = theme::color(theme::textMuted());
  outlierColor.setAlpha(kOutlierAlpha);
  painter.setPen(Qt::NoPen);

  // 两趟画：先外点后内点。一趟里交替设画笔会在密集区产生上千次状态切换，
  // 而两趟只是多遍历一次 vector，代价可忽略但看起来干净得多。
  painter.setBrush(outlierColor);
  for (const CanvasFeature& feature : mFeatures) {
    if (feature.isInlier) {
      continue;
    }
    painter.drawEllipse(toWidget(feature.pixel, destination), kOutlierRadius, kOutlierRadius);
  }

  painter.setBrush(inlierColor);
  for (const CanvasFeature& feature : mFeatures) {
    if (!feature.isInlier) {
      continue;
    }
    painter.drawEllipse(toWidget(feature.pixel, destination), kInlierRadius, kInlierRadius);
  }
}

void ImageCanvas::paintCaption(QPainter& painter, const QRect& destination) const {
  if (mCaption.isEmpty()) {
    return;
  }

  // 叠层文字：底色用面板色压 85% 不透明度，避免盖住左上角的特征却被背景吃掉。
  QFont font = painter.font();
  font.setFamily(theme::fontFamily());
  font.setPixelSize(theme::captionPixelSize());
  painter.setFont(font);

  const QFontMetrics metrics(font);
  const QRect textRect = metrics.boundingRect(mCaption).adjusted(-10, -4, 10, 4);
  const QRect box(destination.left() + 12, destination.top() + 12, textRect.width(),
                  textRect.height());

  QColor background = theme::color(theme::panel());
  background.setAlphaF(0.85F);
  painter.setPen(Qt::NoPen);
  painter.setBrush(background);
  painter.drawRoundedRect(box, 6, 6);

  painter.setPen(theme::color(theme::textMuted()));
  painter.drawText(box, Qt::AlignCenter, mCaption);
}

void ImageCanvas::paintEvent(QPaintEvent* event) {
  Q_UNUSED(event);
  const auto paintStart = std::chrono::steady_clock::now();
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing, true);
  painter.setRenderHint(QPainter::SmoothPixmapTransform, true);

  const QRectF area = rect();
  painter.fillRect(area, theme::color(theme::videoBackground()));

  if (mImage.isNull()) {
    painter.setPen(theme::color(theme::textMuted()));
    painter.drawText(area, Qt::AlignCenter, mEmptyHint);
    return;
  }

  // 等比缩放并居中：留白比拉伸更能看出「这一帧的宽高比对不对」。
  // 平滑缩放 640×480 → 约 980×735 每帧要花几毫秒，而这在 60 Hz 的刷新里就是丢帧，
  // 所以按「源图 + 目标尺寸」缓存一份缩放结果，尺寸没变就直接贴图。
  const QSize target = mImage.size().scaled(size(), Qt::KeepAspectRatio);
  const QRect destination((width() - target.width()) / 2, (height() - target.height()) / 2,
                          target.width(), target.height());
  const quint64 cacheKey =
      (static_cast<quint64>(mImage.cacheKey()) << 16) ^ static_cast<quint64>(target.width() * 4096U + target.height());
  if (mScaledCache.isNull() || cacheKey != mScaledCacheKey || mScaledCache.size() != target) {
    mScaledCache = mImage.scaled(target, Qt::IgnoreAspectRatio, Qt::SmoothTransformation);
    mScaledCacheKey = cacheKey;
  }
  painter.drawImage(destination, mScaledCache);

  paintOverlay(painter, destination);
  paintCaption(painter, destination);

  static const bool trace = qEnvironmentVariableIsSet("SFC_VIEWER_TRACE");
  if (trace) {
    static int paints = 0;
    if (++paints % 30 == 0) {
      std::fprintf(stderr, "[trace] image paint=%.1fms\n",
                   std::chrono::duration<double, std::milli>(
                       std::chrono::steady_clock::now() - paintStart)
                       .count());
    }
  }
}

}  // namespace sfc_slam::viewer
