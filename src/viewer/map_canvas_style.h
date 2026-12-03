#ifndef SFC_SLAM_VIEWER_MAP_CANVAS_STYLE_H
#define SFC_SLAM_VIEWER_MAP_CANVAS_STYLE_H

#include <QColor>
#include <QString>

/// 3D 面板的绘制参数。
///
/// 单独成头是因为地图画布按职责拆成了两个实现文件（视图序列化与叠层在
/// `map_canvas.cpp`，点云/轨迹/视锥这些几何层在 `map_canvas_layers.cpp`），
/// 两边必须用同一套数值——各自抄一份匿名常量迟早会漂。
/// 这里只有「绘制几何」的常数，颜色一律走 `theme.h`（见 R-017）。
namespace sfc_slam::viewer::canvas_style {

/// 包围盒缩到画布的 84%，四周留白免得点贴边。
inline constexpr float kFitRatio = 0.84F;
/// 稀疏点半径（屏幕像素）。2.3 在四万点规模下既看得出结构，又不至于糊成一块。
inline constexpr double kPointRadius = 2.3;
/// 彩色点的提亮参数：乘系数再加偏移，暗部不至于沉进米色底。
inline constexpr double kPointGain = 1.18;
inline constexpr double kPointLift = 26.0;
inline constexpr int kPointAlpha = 235;
/// 稠密点的像素边长：高 DPI 下 1 px 太稀，2 px 刚好铺满。
inline constexpr int kDensePointFootprint = 2;

/// 视锥的「一米」对应的世界长度系数：0.06 表示按包围盒尺度的 6%。
inline constexpr float kFrustumScaleFactor = 0.06F;
inline constexpr double kTrajectoryWidth = 2.0;
inline constexpr double kGroundTruthWidth = 1.8;
inline constexpr double kFrustumWidth = 1.0;

/// 相机视锥的四个角在相机坐标系里的位置（z 轴朝前，单位深度）。
inline constexpr float kFrustumHalfWidth = 0.42F;
inline constexpr float kFrustumHalfHeight = 0.32F;

/// 拖动灵敏度：一像素对应多少弧度。
inline constexpr float kOrbitRadiansPerPixel = 0.008F;
/// 俯仰限位，避免翻到地平线以下变成镜像。
inline constexpr float kPitchLimit = 1.45F;
inline constexpr float kZoomStep = 1.15F;

/// 没有颜色信息时的兜底色（蓝）。
inline QColor fallbackPointColor() { return QColor(91, 141, 184); }

/// 把米换成好读的单位：一米以上用米，以下用毫米。
inline QString formatDistance(double meters) {
  if (meters >= 1.0) {
    return QStringLiteral("%1 m").arg(meters, 0, 'f', 3);
  }
  return QStringLiteral("%1 mm").arg(meters * 1000.0, 0, 'f', 1);
}

}  // namespace sfc_slam::viewer::canvas_style

#endif  // SFC_SLAM_VIEWER_MAP_CANVAS_STYLE_H
