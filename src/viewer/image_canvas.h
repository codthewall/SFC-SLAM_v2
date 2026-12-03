#pragma once

/**
 * @file image_canvas.h
 * @brief 主图像画布：按窗口等比缩放显示当前帧，叠加特征点、匹配线与左上角说明。
 *
 * 为什么用 QPainter 自绘而不是 QLabel::setPixmap：需要叠加特征点、匹配线、状态
 * 文字三层，并且缩放要「按窗口等比、居中、不拉伸」。QLabel 的 `scaledContents`
 * 会拉伸变形，`setScaledContents(false)` 又不居中，两样都要就只能自绘。
 *
 * 缩放用 `SmoothPixmapTransform`：调试时人眼看的是「这一帧有没有跑飞」，
 * 最近邻缩放的锯齿会让特征点密集区判断失真。
 *
 * 画布**不认识** `system::FrameObservation`：叠加数据由 `MainWindow` 换算成
 * `CanvasFeature` 再送进来。这样观测结构加字段时画布不用改，画布也能被
 * 单独测试（塞一组假坐标即可）。
 */

#include <QImage>
#include <QPointF>
#include <QString>
#include <QWidget>

#include <vector>

namespace sfc_slam::viewer {

/// 一个要画在图像上的特征点。坐标是**原图**像素坐标，缩放由画布负责。
struct CanvasFeature {
  QPointF pixel;                        ///< 当前帧像素坐标。
  QPointF referencePixel;               ///< 参考关键帧上的对应像素（仅 `hasReference` 有效）。
  bool hasReference = false;            ///< 有参考端坐标才画匹配线。
  bool isInlier = false;                ///< 最终位姿下的内点（口径与监控面板的内点数一致）。
};

class ImageCanvas final : public QWidget {
  Q_OBJECT

 public:
  explicit ImageCanvas(QWidget* parent = nullptr);

  /// 设置要显示的帧图与左上角说明（例如 `Cam0: 640x480`）。
  void setImage(const QImage& image, const QString& caption);
  /// 设置本帧要叠加的特征点；与 `setImage` 分开调用，因为回放缓存里图与观测可能来自不同帧。
  void setFeatures(std::vector<CanvasFeature> features);
  /// 清空（换数据集、或首帧之前的空状态）。
  void clearImage();

  /// 显示在画布中央的提示语，例如「尚未加载帧」。
  void setEmptyHint(const QString& hint);

  /// 是否画特征点（工具栏「特征点」开关）。
  void setFeaturesVisible(bool visible);
  /// 是否画匹配线（工具栏「匹配线」开关）。
  void setMatchesVisible(bool visible);

 protected:
  void paintEvent(QPaintEvent* event) override;

 private:
  /// 把原图像素坐标映射到控件坐标；`destination` 是当前帧在控件里的落位。
  [[nodiscard]] QPointF toWidget(const QPointF& pixel, const QRect& destination) const;
  void paintOverlay(QPainter& painter, const QRect& destination) const;
  void paintCaption(QPainter& painter, const QRect& destination) const;

  QImage mImage;
  QString mCaption;
  QString mEmptyHint;
  std::vector<CanvasFeature> mFeatures;
  bool mShowFeatures = true;
  bool mShowMatches = false;
  /// 缩放结果缓存：源图与目标尺寸都没变时直接贴图，省掉每帧的平滑缩放。
  mutable QImage mScaledCache;
  mutable quint64 mScaledCacheKey = 0;
};

}  // namespace sfc_slam::viewer
