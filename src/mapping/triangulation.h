#pragma once

/**
 * @file triangulation.h
 * @brief 由两帧观测三角化 3D 点，并做深度/重投影/视差校验。
 *
 * ## 为什么单独成文件
 * 三角化是「匹配 → 3D 点」的唯一入口，LocalMapping / Initializer 之外的
 * 所有新点都从这里产生。校验规则（视差下限、深度上下限、重投影误差上限）
 * 一旦分散到调用方，同一个点在不同调用路径下会有不同的准入标准，地图里
 * 就会出现「有的点校验过、有的没校验过」，后续 BA 拿到的初值质量不可预期。
 *
 * ## 坐标系与方向
 * 全项目统一位姿为 `T_world_camera`（`X_w = T * X_c`），调用方传进来的
 * 观测像素都是原始像素（含畸变），三角化内部通过 `Camera::unproject`
 * 去掉畸变，再换算到归一化平面求解。
 *
 * ## 三角化的数值问题
 * 视差过小时两个视角的射线几乎平行，交点对像素噪声极度敏感——1px 的
 * 误差能让深度漂到几十米。所以视差下限不是可选的优化，而是正确性要求：
 * 宁可少建点，也不能建出一堆深度离谱的脏点，那些点会让 BA 把位姿拽歪。
 */

#include <Eigen/Core>
#include <cstddef>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "camera/camera.h"
#include "utils/se3.h"

namespace sfc_slam::mapping {

/// 三角化失败的原因。逐条分开是为了在日志里能定位是匹配问题还是几何问题。
enum class TriangulationRejection {
  /// 某视角反投影失败（像素越界、去畸变不收敛）。
  kUnprojectionFailed,
  /// 视差低于下限，交点的深度不可信。
  kTooSmallParallax,
  /// 解出的深度落在配置区间外（含负深度：点在相机后方）。
  kDepthOutOfRange,
  /// 用解出的 3D 点重投影回两帧，误差超过上限。
  kReprojectionErrorTooLarge,
  /// 解出的深度与实测深度差太多（仅在该视角有深度信息时检查）。
  kMeasuredDepthMismatch,
  /// 解在无穷远处（齐次坐标 w 接近 0），没有有限交点。
  kPointAtInfinity,
};

/**
 * @brief 三角化配置。
 *
 * 默认值与 `config/tum_rgbd.yaml` 的 LocalMapping 段对应，改一处必须同步另一处。
 */
struct TriangulationConfig {
  /// 视差下限（度）。低于此值判几何病态。
  double minParallaxDegrees = 1.0;
  /// 深度下限（米）。小于等于它的点视为无效：太近的点往往是深度边缘的伪影。
  double minDepthMeters = 0.1;
  /// 深度上限（米）。RGB-D 的有效量程，超出即不可信。
  double maxDepthMeters = 10.0;
  /// 重投影误差上限（像素）。
  double maxReprojectionErrorPixels = 4.0;
  /// 与实测深度比对的绝对容差下限（米）。
  ///
  /// 只有「有深度信息」的视角才参与比对。浅处的相对误差会被放大，
  /// 所以容差取 `max(本值, maxDepthDiscrepancyRatio × 实测深度)`。
  double minDepthDiscrepancyMeters = 0.05;
  /// 与实测深度比对的相对容差（无量纲）。
  double maxDepthDiscrepancyRatio = 0.1;
};

/// 一个视角的观测：位姿 + 相机 + 像素。
struct ViewObservation {
  /// `T_world_camera`。
  utils::Mat4 pose = utils::identityTransform();
  /// 相机模型，非拥有指针，生命周期由调用方保证。
  const camera::Camera* camera = nullptr;
  /// 原始像素坐标（含畸变）。
  Eigen::Vector2d pixel = Eigen::Vector2d::Zero();
  /// 该像素上的实测深度（米）；无深度信息时留空，跳过深度比对。
  std::optional<double> measuredDepthMeters;
};

/// 三角化成功的结果。
struct TriangulationResult {
  /// 世界坐标系下的 3D 点。
  Eigen::Vector3d positionWorld = Eigen::Vector3d::Zero();
  /// 两个视角对该点的视差（度），用于上层判断是否够「立体」。
  double parallaxDegrees = 0.0;
  /// 两个视角里较大的那个重投影误差（像素）。
  double reprojectionErrorPixels = 0.0;
  /// 与实测深度比对后留下的最大偏差（米）；无深度信息时为 0。
  double depthDiscrepancyMeters = 0.0;
};

/// 三角化结果：成功给点，失败给原因。
using TriangulationOutcome = std::variant<TriangulationResult, TriangulationRejection>;

/**
 * @brief 三角化单个 3D 点。
 *
 * 用线性三角化（DLT）求初值，再按配置逐项校验。不做非线性精化：
 * 初值本身要经过后续 LocalBA 优化，这里只需保证「进入地图的点不会太离谱」。
 *
 * @param first 第一个视角的观测。
 * @param second 第二个视角的观测。
 * @param config 校验阈值。
 * @return 成功返回 `TriangulationResult`，失败返回 `TriangulationRejection`。
 */
[[nodiscard]] TriangulationOutcome triangulatePoint(const ViewObservation& first,
                                                    const ViewObservation& second,
                                                    const TriangulationConfig& config = {});

/**
 * @brief 把失败原因转成可读中文，用于日志与测试断言。
 */
[[nodiscard]] std::string describeRejection(TriangulationRejection rejection);

/**
 * @brief 校验配置；非法时返回空字符串以外的原因描述。
 * @return 合法返回空字符串。
 */
[[nodiscard]] std::string validateTriangulationConfig(const TriangulationConfig& config);

/**
 * @brief 计算两个视角对某个 3D 点的视差（度）。
 *
 * 视差定义为两条射线的夹角，与点在哪个视角求解无关，
 * 所以单独暴露出来便于测试与上层判定。
 *
 * @param first 第一个视角。
 * @param second 第二个视角。
 * @param pointWorld 世界坐标系下的 3D 点。
 * @return 夹角（度）；点在任一视角后方时返回 0。
 */
[[nodiscard]] double parallaxDegrees(const ViewObservation& first, const ViewObservation& second,
                                    const Eigen::Vector3d& pointWorld);

}  // namespace sfc_slam::mapping
