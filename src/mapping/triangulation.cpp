/**
 * @file triangulation.cpp
 * @brief 三角化的实现：归一化坐标 DLT + 几何校验。
 *
 * 实现上刻意只用**归一化平面坐标**参与求解，不用原始像素：像素要先经
 * `Camera::unproject` 才能去掉畸变，而这一步本身就可能失败（像素越界、
 * 牛顿法不收敛）。把去畸变放在入口，后面的求解就只处理无畸变的
 * (x/z, y/z)，重投影校验再走回 `Camera::project` 加上畸变——
 * 这样「求解用干净坐标、校验用真实投影」，两边都对。
 */

#include "mapping/triangulation.h"

#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <sstream>

namespace sfc_slam::mapping {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadiansToDegrees = 180.0 / kPi;
/// 齐次坐标 w 低于此值视为无穷远解。
constexpr double kMinimumHomogeneousW = 1e-8;
/// 视线长度低于此值（点几乎落在相机光心上）时视差无定义。
constexpr double kMinimumRayLength = 1e-9;

/// 一个视角的求解形态：归一化观测 + 世界→相机的投影矩阵。
struct NormalizedView {
  /// 归一化平面坐标 (x/z, y/z)。
  Eigen::Vector2d coordinate = Eigen::Vector2d::Zero();
  /// 3x4 投影矩阵，作用在世界坐标上（已含内参之外的归一化）。
  Eigen::Matrix<double, 3, 4> projection = Eigen::Matrix<double, 3, 4>::Zero();
  /// 世界→相机的旋转。
  Eigen::Matrix3d worldToCamera = Eigen::Matrix3d::Identity();
  /// 相机光心在世界坐标系下的位置。
  Eigen::Vector3d cameraCenter = Eigen::Vector3d::Zero();
};

/// 把像素观测转成归一化坐标与投影矩阵；反投影失败返回 nullopt。
std::optional<NormalizedView> makeNormalizedView(const ViewObservation& view) {
  if (view.camera == nullptr) {
    return std::nullopt;
  }
  const auto bearing = view.camera->unproject(view.pixel);
  if (!bearing.has_value()) {
    return std::nullopt;
  }

  NormalizedView normalized;
  // unproject 返回 z 分量为 1 的射线，归一化坐标就是它的 x/y。
  normalized.coordinate = Eigen::Vector2d(bearing->x(), bearing->y());
  normalized.worldToCamera = utils::rotationOf(view.pose).transpose();
  normalized.cameraCenter = utils::translationOf(view.pose);
  normalized.projection.leftCols<3>() = normalized.worldToCamera;
  // 相机坐标 = Rᵀ(X_w − t) = RᵀX_w − Rᵀt，所以平移列取 −Rᵀt。
  normalized.projection.col(3) = -normalized.worldToCamera * normalized.cameraCenter;
  return normalized;
}

/// 线性三角化（DLT）：解 4x4 齐次方程，取最小奇异向量。
std::optional<Eigen::Vector3d> solveDlt(const NormalizedView& first,
                                       const NormalizedView& second) {
  Eigen::Matrix4d design = Eigen::Matrix4d::Zero();
  design.row(0) = first.coordinate.x() * first.projection.row(2) - first.projection.row(0);
  design.row(1) = first.coordinate.y() * first.projection.row(2) - first.projection.row(1);
  design.row(2) = second.coordinate.x() * second.projection.row(2) - second.projection.row(0);
  design.row(3) = second.coordinate.y() * second.projection.row(2) - second.projection.row(1);

  const Eigen::JacobiSVD<Eigen::Matrix4d> svd(design, Eigen::ComputeFullV);
  const Eigen::Vector4d homogeneous = svd.matrixV().col(3);
  // V 的列是单位向量，所以 |w| 直接就是「有多接近无穷远」的度量。
  if (!(std::abs(homogeneous.w()) > kMinimumHomogeneousW)) {
    return std::nullopt;
  }
  return Eigen::Vector3d(homogeneous.head<3>() / homogeneous.w());
}

/// 某视角下该点的深度（光轴方向，非欧氏距离）。
double depthInCamera(const NormalizedView& view, const Eigen::Vector3d& pointWorld) {
  return (view.worldToCamera * (pointWorld - view.cameraCenter)).z();
}

/// 深度是否落在配置区间内。负深度（点在相机后方）一律拒绝。
bool isDepthInRange(double depth, const TriangulationConfig& config) {
  return depth > config.minDepthMeters && depth < config.maxDepthMeters;
}

/// 用最终 3D 点重投影回该视角的像素误差；投影失败返回 nullopt。
std::optional<double> reprojectionErrorPixels(const ViewObservation& view,
                                              const Eigen::Vector3d& pointWorld) {
  if (view.camera == nullptr) {
    return std::nullopt;
  }
  const Eigen::Vector3d pointCamera =
      utils::rotationOf(view.pose).transpose() * (pointWorld - utils::translationOf(view.pose));
  const auto pixel = view.camera->project(pointCamera);
  if (!pixel.has_value()) {
    return std::nullopt;
  }
  return (*pixel - view.pixel).norm();
}

/// 实测深度与解出深度的容差：绝对下限与相对比例取较大者。
double depthTolerance(const TriangulationConfig& config, double measuredDepth) {
  return std::max(config.minDepthDiscrepancyMeters,
                  config.maxDepthDiscrepancyRatio * std::abs(measuredDepth));
}

/// 该视角有实测深度时，比对解出深度；无深度信息视为通过（返回 0）。
std::optional<double> depthDiscrepancy(const ViewObservation& view, const NormalizedView& normalized,
                                       const Eigen::Vector3d& pointWorld,
                                       const TriangulationConfig& config) {
  if (!view.measuredDepthMeters.has_value()) {
    return 0.0;
  }
  const double measured = *view.measuredDepthMeters;
  const double solved = depthInCamera(normalized, pointWorld);
  const double discrepancy = std::abs(solved - measured);
  if (!(discrepancy <= depthTolerance(config, measured))) {
    return std::nullopt;
  }
  return discrepancy;
}

}  // namespace

std::string describeRejection(TriangulationRejection rejection) {
  switch (rejection) {
    case TriangulationRejection::kUnprojectionFailed:
      return "反投影失败（像素越界或去畸变不收敛）";
    case TriangulationRejection::kTooSmallParallax:
      return "视差过小，深度不可信";
    case TriangulationRejection::kDepthOutOfRange:
      return "解出的深度落在有效区间外";
    case TriangulationRejection::kReprojectionErrorTooLarge:
      return "重投影误差超过上限";
    case TriangulationRejection::kMeasuredDepthMismatch:
      return "解出的深度与实测深度不符";
    case TriangulationRejection::kPointAtInfinity:
      return "解在无穷远处，没有有限交点";
  }
  return "未知原因";
}

std::string validateTriangulationConfig(const TriangulationConfig& config) {
  if (!std::isfinite(config.minParallaxDegrees) || config.minParallaxDegrees < 0.0 ||
      config.minParallaxDegrees >= 180.0) {
    return "minParallaxDegrees 必须落在 [0, 180) 度";
  }
  if (!std::isfinite(config.minDepthMeters) || config.minDepthMeters < 0.0) {
    return "minDepthMeters 必须是非负数";
  }
  if (!std::isfinite(config.maxDepthMeters) || !(config.maxDepthMeters > config.minDepthMeters)) {
    return "maxDepthMeters 必须大于 minDepthMeters";
  }
  if (!std::isfinite(config.maxReprojectionErrorPixels) ||
      !(config.maxReprojectionErrorPixels > 0.0)) {
    return "maxReprojectionErrorPixels 必须是正数";
  }
  if (!std::isfinite(config.minDepthDiscrepancyMeters) || config.minDepthDiscrepancyMeters < 0.0) {
    return "minDepthDiscrepancyMeters 必须是非负数";
  }
  if (!std::isfinite(config.maxDepthDiscrepancyRatio) || config.maxDepthDiscrepancyRatio < 0.0) {
    return "maxDepthDiscrepancyRatio 必须是非负数";
  }
  return {};
}

double parallaxDegrees(const ViewObservation& first, const ViewObservation& second,
                       const Eigen::Vector3d& pointWorld) {
  const Eigen::Vector3d firstRay = pointWorld - utils::translationOf(first.pose);
  const Eigen::Vector3d secondRay = pointWorld - utils::translationOf(second.pose);
  if (!(firstRay.norm() > kMinimumRayLength) || !(secondRay.norm() > kMinimumRayLength)) {
    return 0.0;
  }
  const Eigen::Vector3d firstUnit = firstRay.normalized();
  const Eigen::Vector3d secondUnit = secondRay.normalized();
  // atan2(|a×b|, a·b) 在 [0, π] 全程稳定；acos(a·b) 在接近 0 和 π 时会把
  // 舍入误差放大成好几度，而视差下限恰好就工作在「接近 0」这一段。
  return std::atan2(firstUnit.cross(secondUnit).norm(), firstUnit.dot(secondUnit)) *
         kRadiansToDegrees;
}

TriangulationOutcome triangulatePoint(const ViewObservation& first,
                                      const ViewObservation& second,
                                      const TriangulationConfig& config) {
  const auto firstView = makeNormalizedView(first);
  const auto secondView = makeNormalizedView(second);
  if (!firstView.has_value() || !secondView.has_value()) {
    return TriangulationRejection::kUnprojectionFailed;
  }

  const auto point = solveDlt(*firstView, *secondView);
  if (!point.has_value()) {
    return TriangulationRejection::kPointAtInfinity;
  }

  // 先查视差再查深度：视差过小时解本身没有可信度，这个阶段报「深度越界」
  // 只会误导——真正的病因是两帧几乎在同一条射线上。
  const double parallax = parallaxDegrees(first, second, *point);
  if (!(parallax >= config.minParallaxDegrees)) {
    return TriangulationRejection::kTooSmallParallax;
  }

  if (!isDepthInRange(depthInCamera(*firstView, *point), config) ||
      !isDepthInRange(depthInCamera(*secondView, *point), config)) {
    return TriangulationRejection::kDepthOutOfRange;
  }

  const auto firstError = reprojectionErrorPixels(first, *point);
  const auto secondError = reprojectionErrorPixels(second, *point);
  if (!firstError.has_value() || !secondError.has_value()) {
    return TriangulationRejection::kReprojectionErrorTooLarge;
  }
  const double worstError = std::max(*firstError, *secondError);
  if (!(worstError <= config.maxReprojectionErrorPixels)) {
    return TriangulationRejection::kReprojectionErrorTooLarge;
  }

  // 深度比对放最后：它依赖解已经很可信，前面几关都过不了时，
  // 报「深度与实测不符」会把「视差不够」这个真病因盖掉。
  const auto firstDiscrepancy = depthDiscrepancy(first, *firstView, *point, config);
  const auto secondDiscrepancy = depthDiscrepancy(second, *secondView, *point, config);
  if (!firstDiscrepancy.has_value() || !secondDiscrepancy.has_value()) {
    return TriangulationRejection::kMeasuredDepthMismatch;
  }

  TriangulationResult result;
  result.positionWorld = *point;
  result.parallaxDegrees = parallax;
  result.reprojectionErrorPixels = worstError;
  result.depthDiscrepancyMeters = std::max(*firstDiscrepancy, *secondDiscrepancy);
  return result;
}

}  // namespace sfc_slam::mapping
