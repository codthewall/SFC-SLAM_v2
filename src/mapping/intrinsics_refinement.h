/**
 * @file intrinsics_refinement.h
 * @brief 从已有的地图与观测里反推相机内参：把内参也当成待估量。
 *
 * ## 为什么 RGB-D 能估内参，而纯单目不能
 *
 * 纯单目只能得到投影射线，`f` 与场景深度同时放大缩小，重投影残差完全不变——
 * 焦距不可观测。RGB-D 的深度是米制绝对量，三维点在尺度上被钉住了，于是
 * 「同一个点在图像上偏移多少」直接对应焦距偏多少，`f` 变成可观测的。
 *
 * ## 为什么先只做「估计」而不直接改优化
 *
 * 本项目反复验证过「加自由度常吸收误差而非消除误差」：全局 BA 门槛从 4 降到 2
 * 让地图残差 RMS 从 5.79 降到 3.95 px，ATE 只动 0.4 mm。内参是比点位置更
 * 全局的自由度，一旦放开，任何系统性残差都能被它吃掉，ATE 反而可能变差。
 *
 * 所以这里的正确用法是：**先量**。用现有地图算出「数据希望的焦距」偏了多少，
 * 再决定要不要真的放开。偏 0.01% 说明标定是对的、没必要动；偏 1% 说明标定有
 * 真问题，值得放开。R-035 要求放开自由度的变体默认关、标记「不进验收」，
 * 本模块的估计结果就是判断该不该放开的那一步。
 *
 * ## 可观测性的边界
 *
 * 焦距与主点同时放开会在「纯平移 + 所有点同深度」时退化（`f` 与 `cx` 只以
 * `f·x/z + cx` 的组合出现）。本模块按「先只放焦距比例」实现，主点保持标定值；
 * 这是保守但不会引入新退化的选择。
 */
#pragma once

#include <cstddef>
#include <optional>

#include "camera/camera.h"
#include "map/map.h"

namespace sfc_slam::mapping {

/**
 * @brief 内参估计的配置。
 */
struct FocalRefinementConfig {
  /// Gauss-Newton 迭代上限。
  int iterations = 5;
  /// Huber 阈值（像素），与跟踪的重投影阈值同尺。
  double huberDeltaPixels = 4.0;
  /// 观测数下限：太少的样本估出来的焦距不可信，宁可不报。
  std::size_t minObservations = 500;
  /// 是否让 fx、fy 各自缩放（默认否：两个自由度更容易吃掉噪声）。
  bool refineAspect = false;
};

/**
 * @brief 内参估计的结果。
 */
struct FocalRefinement {
  /// 估计后的内参（主点保持不变）。
  camera::CameraIntrinsics intrinsics;
  /// fx 的缩放比例（估计值 / 标定值）。
  double focalScale = 1.0;
  /// fy 的缩放比例；未开 `refineAspect` 时与 `focalScale` 相同。
  double aspectScale = 1.0;
  /// 估计前的重投影 RMSE（像素）。
  double initialRmsePixels = 0.0;
  /// 估计后的重投影 RMSE（像素）。
  double finalRmsePixels = 0.0;
  /// 参与估计的观测数。
  std::size_t observations = 0;
  /// 实际迭代次数。
  std::size_t iterations = 0;
};

/**
 * @brief 从地图的现有观测里估计焦距缩放。
 *
 * 目标函数：`Σ w_k · huber( (s·f·n_k + c − u_k) )`，其中 `n_k` 是观测点在
 * 该帧相机系下的归一化坐标（`X/Z`），`u_k` 是实测像素，`w_k` 来自线段长度
 * 之外的默认权重 1。
 *
 * @param camera 标定内参（作为初值）
 * @param map 已有地图（读关键帧位姿、观测点位置与特征索引）
 * @param config 配置
 * @return 估计结果；观测不足或退化时返回 nullopt
 */
[[nodiscard]] std::optional<FocalRefinement> refineFocalLength(
    const camera::Camera& camera, const map::Map& map,
    const FocalRefinementConfig& config = {});

}  // namespace sfc_slam::mapping
