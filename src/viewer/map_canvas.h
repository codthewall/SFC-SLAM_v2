#pragma once

/**
 * @file map_canvas.h
 * @brief 右下角 3D 画布：彩色地图点云、关键帧视锥、当前帧视锥、估计轨迹、真值轨迹。
 *
 * ## 为什么用正交投影
 * 这块面板的用途是「这一帧有没有跑飞、地图长得像不像那个房间」，不是建模。
 * 正交投影不随距离缩水，同一面墙上的点不会挤成一团；视角可拖但默认固定，
 * 让两帧之间的画面对得上，人眼才能看出「刚才那个点是不是跳了」。
 *
 * ## 为什么不用 QOpenGLWidget
 * 交接 §8 的结论是 GL_POINTS/GL_LINES 足够，但 QOpenGLWidget 套在
 * QGraphicsDropShadowEffect 的父级下不刷新。四万点用 QPainter 画一次约 3–5 ms，
 * 在 19 fps 的预算里可以接受；等单帧超过十万点再考虑换 GL 并去掉卡片阴影。
 *
 * ## 交互
 * 左键拖动 = 转（绕世界 Z 轴偏航 + 俯仰），中键/右键拖动 = 平移，
 * 滚轮 = 缩放（正交下就是改比例尺）。双击复位。
 */

#include <QPoint>
#include <QPixmap>
#include <QPointF>
#include <QWidget>

#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include <Eigen/Core>

#include "viewer/map_snapshot.h"

namespace sfc_slam::viewer {

class MapCanvas final : public QWidget {
  Q_OBJECT

 public:
  explicit MapCanvas(QWidget* parent = nullptr);

  /// 换一份快照（不可变对象，直接换指针即可）。
  void setMap(std::shared_ptr<const MapSnapshot> map);
  /// 真值轨迹（估计世界系下的折线）。空表示这个数据集没有真值。
  void setGroundTruth(std::vector<Eigen::Vector3f> points);
  /// 误差显示：`hasError` 为 false 时只画真值线、不报数字。
  void setTrajectoryError(bool hasError, double currentMeters, double maxMeters);
  /// D3：后台局部 BA 徽章。`busy` 为真时在右上角显示 `text`（例如「后台 BA 计算中」），
  /// 用来解释「点云比轨迹慢半拍」这件事本身就是正常的。
  void setBackendStatus(bool busy, const QString& text);
  /// 空状态提示（例如「等待数据」）。
  void setEmptyHint(const QString& hint);

  /// 工具栏三个开关的去处。
  void setMapPointsVisible(bool visible);
  void setTrajectoryVisible(bool visible);
  void setKeyFramesVisible(bool visible);

  [[nodiscard]] bool mapPointsVisible() const { return mShowMapPoints; }
  [[nodiscard]] bool trajectoryVisible() const { return mShowTrajectory; }
  [[nodiscard]] bool keyFramesVisible() const { return mShowKeyFrames; }

 protected:
  void paintEvent(QPaintEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;
  void mouseDoubleClickEvent(QMouseEvent* event) override;
  void wheelEvent(QWheelEvent* event) override;

 private:
  /// 一次绘制用的投影参数（按当前快照与当前视角算一次，画点云时复用）。
  struct ViewProjection {
    Eigen::Vector3f center = Eigen::Vector3f::Zero();
    Eigen::Matrix3f rotation = Eigen::Matrix3f::Identity();
    float scale = 1.0F;
    /// 世界单位下的「一米在屏幕上多长」，用来定视锥尺寸。
    float frustumSize = 0.1F;
    bool valid = false;
  };

  /// 拖动到一半时不让包围盒重算：每帧重算会让画面自己「抖」起来。
  [[nodiscard]] ViewProjection computeProjection() const;
  [[nodiscard]] QPointF project(const Eigen::Vector3f& point, const ViewProjection& view) const;
  void paintPointCloud(QPainter& painter, const ViewProjection& view) const;
  /// 只画点云的一层（透明底），供缓存使用。
  void renderPointLayer(QPixmap& target, const ViewProjection& view) const;
  /// 稠密点云专用：逐像素光栅化到 QImage，避开 QPainter 的逐点开销。
  void renderDenseLayer(QPixmap& target, const ViewProjection& view) const;
  void paintGroundTruth(QPainter& painter, const ViewProjection& view) const;
  void paintTrajectory(QPainter& painter, const ViewProjection& view) const;
  void paintKeyFrames(QPainter& painter, const ViewProjection& view) const;
  void paintCurrentPose(QPainter& painter, const ViewProjection& view) const;
  void paintOverlays(QPainter& painter) const;
  void resetView();

  std::shared_ptr<const MapSnapshot> mMap;
  /// 点云层缓存：点云只在「视角/尺寸/地图版本」变化时才需要重画，
  /// 否则每帧都在重画四万个点，实测把刷新拖到 5 Hz。
  mutable QPixmap mCloudCache;
  mutable std::uint64_t mCloudCacheKey = 0;
  mutable bool mCloudCacheValid = false;
  std::vector<Eigen::Vector3f> mGroundTruth;
  QString mEmptyHint;
  bool mShowMapPoints = true;
  bool mShowTrajectory = true;
  bool mShowKeyFrames = false;

  // 视角状态（正交下只有两个角度 + 比例 + 平移）。
  float mYawRadians = 0.61F;
  float mPitchRadians = 0.44F;
  float mZoom = 1.0F;
  QPointF mPan;
  bool mHasError = false;
  double mCurrentErrorMeters = 0.0;
  double mMaxErrorMeters = 0.0;
  bool mBackendBusy = false;
  QString mBackendText;

  QPoint mLastMousePosition;
  bool mOrbiting = false;
  bool mPanning = false;
};

}  // namespace sfc_slam::viewer
