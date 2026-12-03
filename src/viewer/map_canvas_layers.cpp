#include "viewer/map_canvas.h"

#include <QColor>
#include <QLineF>
#include <QPainter>
#include <QPolygonF>
#include <QStringList>
#include <QVector>

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <vector>

#include "viewer/map_canvas_style.h"
#include "viewer/theme.h"

namespace sfc_slam::viewer {

void MapCanvas::renderDenseLayer(QPixmap& target, const ViewProjection& view) const {
  // 快照来自核心库（`System::denseMap()`），顶点与颜色是「同序同长」的扁平数组，
  // 不是可空指针：缺颜色时按长度不等判出来，退回单色。
  const std::vector<Eigen::Vector3f>& points = mMap->dense->points;
  const bool hasColors = mMap->dense->colors.size() == points.size();
  const std::vector<Eigen::Vector3f>* colors =
      hasColors ? &mMap->dense->colors : nullptr;

  QImage layer(size(), QImage::Format_ARGB32_Premultiplied);
  layer.fill(Qt::transparent);

  const int width = layer.width();
  const int height = layer.height();
  const float halfWidth = static_cast<float>(width) * 0.5F + static_cast<float>(mPan.x());
  const float halfHeight = static_cast<float>(height) * 0.5F + static_cast<float>(mPan.y());
  const Eigen::Matrix3f rotation = view.rotation;
  const Eigen::Vector3f center = view.center;
  const float scale = view.scale;
  const QRgb fallback = qRgb(140, 158, 184);

  for (std::size_t index = 0; index < points.size(); ++index) {
    const Eigen::Vector3f local = rotation * (points[index] - center);
    const int pixelX = static_cast<int>(std::lround(halfWidth + local.x() * scale));
    // 屏幕 y 轴朝下、世界 z 朝上，所以 y 取负。
    const int pixelY = static_cast<int>(std::lround(halfHeight - local.z() * scale));
    if (pixelX < 0 || pixelX >= width || pixelY < 0 || pixelY >= height) {
      continue;
    }

    QRgb value = fallback;
    if (colors != nullptr) {
      const Eigen::Vector3f& color = (*colors)[index];
      // 暗处的点会沉进米色底，所以统一提亮一档（乘 canvas_style::kPointGain 再加 kPointLift）。
      const auto lift = [](float channel) {
        const int value8 = static_cast<int>(std::lround(static_cast<double>(channel) * 255.0 *
                                                        canvas_style::kPointGain + canvas_style::kPointLift));
        return std::clamp(value8, 0, 255);
      };
      value = qRgb(lift(color.x()), lift(color.y()), lift(color.z()));
    }

    auto* row = reinterpret_cast<QRgb*>(layer.scanLine(pixelY));
    row[pixelX] = value;

    // 相邻像素再补一点：1 px 的点在高分屏上会显得太稀，2×2 的方块刚好。
    // 用 `if constexpr`：`canvas_style::kDensePointFootprint` 是编译期常量，普通 if 会触发 C4127。
    if constexpr (canvas_style::kDensePointFootprint > 1) {
      const int extra = canvas_style::kDensePointFootprint - 1;
      for (int dy = 1; dy <= extra && pixelY + dy < height; ++dy) {
        reinterpret_cast<QRgb*>(layer.scanLine(pixelY + dy))[pixelX] = value;
      }
      for (int dx = 1; dx <= extra && pixelX + dx < width; ++dx) {
        row[pixelX + dx] = value;
        for (int dy = 1; dy <= extra && pixelY + dy < height; ++dy) {
          reinterpret_cast<QRgb*>(layer.scanLine(pixelY + dy))[pixelX + dx] = value;
        }
      }
    }
  }

  target = QPixmap::fromImage(layer);
}

void MapCanvas::renderPointLayer(QPixmap& target, const ViewProjection& view) const {
  // 稠密点云走逐像素光栅化：几十万个点用 QPainter 画，一帧要几十毫秒；
  // 直接往 QImage 的像素里写，只受内存带宽限制，实测快一个数量级。
  if (mMap != nullptr && mMap->dense != nullptr && !mMap->dense->points.empty()) {
    renderDenseLayer(target, view);
    return;
  }

  target = QPixmap(size());
  target.fill(Qt::transparent);

  QPainter painter(&target);
  // 点云层不开抗锯齿：四万个点上 AA 只让边缘糊一点，却要多花好几毫秒；
  // 真正需要 AA 的是轨迹折线与视锥，那些在 paintEvent 里画。
  painter.setRenderHint(QPainter::Antialiasing, false);
  painter.setBrush(Qt::NoBrush);

  if (mMap == nullptr || mMap->mapPoints == nullptr || mMap->mapPoints->empty()) {
    return;
  }

  const float penWidth = static_cast<float>(2.0 * canvas_style::kPointRadius);

  // 逐点改笔色是最直接的「真彩色」，但四万个点各换一次画笔会掉到 7 Hz（实测）。
  // 改成按颜色分桶：颜色量化到每通道 5 位（人眼在 1–2 px 的点上看不出差别），
  // 同色点凑成一个多边形一次画完——画笔只换几百次，颜色照样是照片色。
  if (mMap->mapPointColors != nullptr &&
      mMap->mapPointColors->size() == mMap->mapPoints->size()) {
    const std::vector<Eigen::Vector3f>& colors = *mMap->mapPointColors;
    std::unordered_map<std::uint32_t, QPolygonF> buckets;
    buckets.reserve(1024);

    for (std::size_t index = 0; index < mMap->mapPoints->size(); ++index) {
      const Eigen::Vector3f& color = colors[index];
      const std::uint32_t red = static_cast<std::uint32_t>(std::lround(color.x() * 255.0F)) >> 3;
      const std::uint32_t green =
          static_cast<std::uint32_t>(std::lround(color.y() * 255.0F)) >> 3;
      const std::uint32_t blue = static_cast<std::uint32_t>(std::lround(color.z() * 255.0F)) >> 3;
      const std::uint32_t key = (red << 10) | (green << 5) | blue;
      buckets[key].append(project((*mMap->mapPoints)[index], view));
    }

    for (const auto& [key, polygon] : buckets) {
      // 颜色取自原图，暗处的点会暗到看不见；统一提亮一档
      // （乘 canvas_style::kPointGain 再加 kPointLift），让点云在米色底上始终读得出来。
      const auto lift = [](std::uint32_t channel) {
        const double value = static_cast<double>(channel) * canvas_style::kPointGain + canvas_style::kPointLift;
        return static_cast<int>(std::lround(std::min(value, 255.0)));
      };
      QColor color(lift(((key >> 10) & 0x1FU) * 8 + 4), lift(((key >> 5) & 0x1FU) * 8 + 4),
                   lift((key & 0x1FU) * 8 + 4));
      color.setAlpha(canvas_style::kPointAlpha);
      painter.setPen(QPen(color, penWidth, Qt::SolidLine, Qt::RoundCap));
      painter.drawPoints(polygon);
    }
    return;
  }

  QColor fallback = canvas_style::fallbackPointColor();
  fallback.setAlpha(canvas_style::kPointAlpha);
  painter.setPen(QPen(fallback, penWidth, Qt::SolidLine, Qt::RoundCap));
  for (const Eigen::Vector3f& point : *mMap->mapPoints) {
    painter.drawPoint(project(point, view));
  }
}

void MapCanvas::paintPointCloud(QPainter& painter, const ViewProjection& view) const {
  // 缓存键覆盖所有会影响点云像素的东西：地图版本、视角三件套、画布尺寸。
  std::uint64_t key = 1469598103934665603ULL;
  const auto mix = [&key](std::uint64_t value) {
    key ^= value;
    key *= 1099511628211ULL;
  };
  mix(mMap == nullptr ? 0U : mMap->mapRevision);
  // 地图版本号每帧都在变（三角化会不断加点），拿它做缓存键等于缓存永不命中。
  // 改成「点数每涨 500 才重画一次」：视觉上看不出差 500 个点的延迟，
  // 但把每帧四万点的重绘降到了几秒一次。
  const std::size_t pointCount =
      (mMap == nullptr || mMap->mapPoints == nullptr) ? 0U : mMap->mapPoints->size();
  mix(static_cast<std::uint64_t>(pointCount / 500U));
  // 稠密点云用快照自己的版本号：后台重建（BA 写回、回环修正）只涨 revision，
  // 点数可能一个不变，用点数当缓存键就会漏掉那次重建。
  mix(mMap == nullptr || mMap->dense == nullptr ? 0U : mMap->dense->revision);
  mix(static_cast<std::uint64_t>(std::lround(static_cast<double>(mYawRadians) * 1.0e4)));
  mix(static_cast<std::uint64_t>(std::lround(static_cast<double>(mPitchRadians) * 1.0e4)));
  mix(static_cast<std::uint64_t>(std::lround(static_cast<double>(mZoom) * 1.0e4)));
  mix(static_cast<std::uint64_t>(std::lround(mPan.x())));
  mix(static_cast<std::uint64_t>(std::lround(mPan.y())));
  mix(static_cast<std::uint64_t>(width()));
  mix(static_cast<std::uint64_t>(height()));

  if (!mCloudCacheValid || key != mCloudCacheKey || mCloudCache.size() != size()) {
    renderPointLayer(mCloudCache, view);
    mCloudCacheKey = key;
    mCloudCacheValid = true;
  }
  painter.drawPixmap(0, 0, mCloudCache);
}

void MapCanvas::paintGroundTruth(QPainter& painter, const ViewProjection& view) const {
  if (mGroundTruth.size() < 2) {
    return;
  }
  QPolygonF polyline;
  polyline.reserve(static_cast<int>(mGroundTruth.size()));
  for (const Eigen::Vector3f& point : mGroundTruth) {
    polyline.append(project(point, view));
  }
  painter.setBrush(Qt::NoBrush);
  // 真值线用「比背景深、比轨迹浅」的灰：#B9B3A6 在 #F8F5EE 上几乎看不见，
  // 而调试时这条线是用来判读漂移的基准，宁可深一点也不该隐身。
  painter.setPen(QPen(theme::color(theme::textMuted()), canvas_style::kGroundTruthWidth, Qt::DashLine,
                      Qt::RoundCap));
  painter.drawPolyline(polyline);
}

void MapCanvas::paintTrajectory(QPainter& painter, const ViewProjection& view) const {
  if (mMap == nullptr || mMap->trajectory.size() < 2) {
    return;
  }
  QPolygonF polyline;
  polyline.reserve(static_cast<int>(mMap->trajectory.size()));
  for (const Eigen::Vector3f& point : mMap->trajectory) {
    polyline.append(project(point, view));
  }
  painter.setBrush(Qt::NoBrush);
  painter.setPen(QPen(theme::color(theme::brand()), canvas_style::kTrajectoryWidth, Qt::SolidLine, Qt::RoundCap,
                      Qt::RoundJoin));
  painter.drawPolyline(polyline);
}

void MapCanvas::paintKeyFrames(QPainter& painter, const ViewProjection& view) const {
  if (mMap == nullptr || mMap->keyFramePoses == nullptr) {
    return;
  }
  QColor color = theme::color(theme::textMuted());
  color.setAlpha(140);
  painter.setPen(QPen(color, canvas_style::kFrustumWidth));
  painter.setBrush(Qt::NoBrush);

  for (const utils::Mat4& pose : *mMap->keyFramePoses) {
    const Eigen::Matrix3f rotation = pose.block<3, 3>(0, 0).cast<float>();
    const Eigen::Vector3f origin = pose.block<3, 1>(0, 3).cast<float>();

    // 视锥在相机系里取 z=1 的四个角，再按包围盒尺度放大，最后搬到世界系。
    const std::array<Eigen::Vector3f, 4> corners = {
        Eigen::Vector3f(-canvas_style::kFrustumHalfWidth, -canvas_style::kFrustumHalfHeight, 1.0F),
        Eigen::Vector3f(canvas_style::kFrustumHalfWidth, -canvas_style::kFrustumHalfHeight, 1.0F),
        Eigen::Vector3f(canvas_style::kFrustumHalfWidth, canvas_style::kFrustumHalfHeight, 1.0F),
        Eigen::Vector3f(-canvas_style::kFrustumHalfWidth, canvas_style::kFrustumHalfHeight, 1.0F)};

    std::array<QPointF, 4> projected{};
    for (std::size_t index = 0; index < corners.size(); ++index) {
      const Eigen::Vector3f world = origin + rotation * (corners[index] * view.frustumSize);
      projected[index] = project(world, view);
    }

    const QPointF apex = project(origin, view);
    for (const QPointF& corner : projected) {
      painter.drawLine(apex, corner);
    }
    painter.drawPolygon(
        QPolygonF(QVector<QPointF>{projected[0], projected[1], projected[2], projected[3]}));
  }
}

void MapCanvas::paintCurrentPose(QPainter& painter, const ViewProjection& view) const {
  if (mMap == nullptr || !mMap->currentPose.has_value()) {
    return;
  }
  const utils::Mat4& pose = *mMap->currentPose;
  const Eigen::Matrix3f rotation = pose.block<3, 3>(0, 0).cast<float>();
  const Eigen::Vector3f origin = pose.block<3, 1>(0, 3).cast<float>();

  painter.setBrush(Qt::NoBrush);
  painter.setPen(QPen(theme::color(theme::teal()), 1.6));

  std::array<QPointF, 4> projected{};
  const std::array<Eigen::Vector3f, 4> corners = {
      Eigen::Vector3f(-canvas_style::kFrustumHalfWidth, -canvas_style::kFrustumHalfHeight, 1.0F),
      Eigen::Vector3f(canvas_style::kFrustumHalfWidth, -canvas_style::kFrustumHalfHeight, 1.0F),
      Eigen::Vector3f(canvas_style::kFrustumHalfWidth, canvas_style::kFrustumHalfHeight, 1.0F),
      Eigen::Vector3f(-canvas_style::kFrustumHalfWidth, canvas_style::kFrustumHalfHeight, 1.0F)};
  for (std::size_t index = 0; index < corners.size(); ++index) {
    projected[index] = project(origin + rotation * (corners[index] * view.frustumSize), view);
  }

  const QPointF apex = project(origin, view);
  for (const QPointF& corner : projected) {
    painter.drawLine(apex, corner);
  }
  painter.drawPolygon(
      QPolygonF(QVector<QPointF>{projected[0], projected[1], projected[2], projected[3]}));
}


}  // namespace sfc_slam::viewer
