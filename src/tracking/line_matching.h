#pragma once

/**
 * @file line_matching.h
 * @brief 把参考帧的世界线段与当前帧的图像线段配对。
 *
 * ## 为什么单独成模块
 *
 * 线段匹配与点匹配的判据完全不同：点靠描述子（ORB 的 256 bit 二进制串），
 * 线段没有描述子，只能靠**几何一致性**——投影后方向要接近、端点要重合。
 * 把两者塞进同一个函数会让「匹配失败」这件事没法归因：是描述子不像，
 * 还是几何不符？
 *
 * ## 漏斗计数是这一层的主要产出
 *
 * 本项目已经多次证明「加约束」常常是负收益（补挂观测、单观测点进 BA、
 * 全局 BA 门槛）。所以这一层不只返回匹配，还返回每一步丢了多少条：
 * `projected`（投影成功）→ `rejectedDirection`（方向差超限）→
 * `rejectedDistance`（端点太远）。如果 `projected` 本身就很小，问题在几何
 * 而不是判据；如果 `rejectedDistance` 占大头，说明位姿已经偏了、匹配在自证。
 */

#include <Eigen/Core>
#include <cstddef>
#include <vector>

#include "camera/camera.h"
#include "features/line_extractor.h"
#include "features/world_line.h"
#include "tracking/line_pose_refinement.h"
#include "utils/se3.h"

namespace sfc_slam::tracking {

/**
 * @brief 线匹配判据。
 *
 * 默认值来自 `tools/probe_lines.cpp` 在 fr2_desk 上的实测：相邻采样帧
 * 匹配率 58–65%、匹配距离 p50 = 1.15–1.50 cm（像素域约 6–8 px）。
 * 取 20 px 是给「位姿已有误差」留余量，同时也是 LSD 端点抖动的上界。
 */
struct LineMatchConfig {
  /// 端点平均距离上限（像素）。
  double maxEndpointDistancePixels = 20.0;
  /// 方向差上限（度）。线段方向的观测噪声远小于端点位置，所以卡得紧。
  double maxDirectionErrorDeg = 10.0;
};

/**
 * @brief 一条配对成功的线段。
 */
struct LineMatch {
  /// 在参考世界线段数组里的下标。
  std::size_t referenceIndex = 0;
  /// 在当前帧图像线段数组里的下标。
  std::size_t currentIndex = 0;
  /// 投影方向与观测方向的夹角（弧度）。
  double directionErrorRad = 0.0;
  /// 端点平均距离（像素）。
  double endpointDistancePixels = 0.0;
};

/**
 * @brief 匹配漏斗。计数加起来等于 `referenceLines.size()`。
 */
struct LineMatchResult {
  /// 配对成功的线段，按参考下标升序。
  std::vector<LineMatch> matches;
  /// 成功投影到图像内的参考线段数。
  std::size_t projected = 0;
  /// 因方向差超限被丢弃的条数。
  std::size_t rejectedDirection = 0;
  /// 因端点距离超限被丢弃的条数。
  std::size_t rejectedDistance = 0;
  /// 因投影失败（出界/背后）被丢弃的条数。
  std::size_t skippedProjection = 0;

  /// 投影成功率。
  [[nodiscard]] double projectionRatio() const;
  /// 在已投影的线段里，最终配对成功的比例。
  [[nodiscard]] double matchRatio() const;
};

/**
 * @brief 把参考世界线段与当前帧图像线段配对。
 *
 * @param camera 相机模型。
 * @param pose 当前位姿估计（T_world_camera）。
 * @param referenceLines 参考关键帧的世界线段。
 * @param currentSegments 当前帧的图像线段（`LineExtractor` 输出）。
 * @param config 判据。
 * @return 匹配结果与漏斗计数。
 *
 * 每条参考线只取一个最优当前线段（贪心），并保证一个当前线段不会被两条参考线
 * 重复占用——重复占用等于把同一条观测算两遍，会把权重偷偷加倍。
 */
[[nodiscard]] LineMatchResult matchLines(const camera::Camera& camera, const utils::Mat4& pose,
                                         const std::vector<features::WorldLine>& referenceLines,
                                         const std::vector<features::LineSegment>& currentSegments,
                                         const LineMatchConfig& config = {});

/**
 * @brief 把配对结果转成位姿精化要的对应。
 *
 * @param referenceLines 参考世界线段。
 * @param currentSegments 当前帧图像线段。
 * @param matches 配对结果。
 * @return 可直接喂给 `refinePoseWithLines` 的对应数组。
 *
 * 观测方向取**当前帧那条线段自己的**方向，不是投影方向——用投影方向当观测
 * 等于拿模型去验证模型，残差恒为 0，精化成了空操作。
 */
[[nodiscard]] std::vector<LineDirectionCorrespondence> buildLineCorrespondences(
    const std::vector<features::WorldLine>& referenceLines,
    const std::vector<features::LineSegment>& currentSegments,
    const std::vector<LineMatch>& matches);

}  // namespace sfc_slam::tracking
