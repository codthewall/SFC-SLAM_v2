/**
 * @file line_pose_refinement.h
 * @brief 用线段的几何约束精化位姿：观测端点应落在参考线段的投影像上。
 *
 * ## 走过的两条弯路（都实测过，都写在这里免得重犯）
 *
 * ### 弯路一：点到端点投影线距离（最初版）
 *
 * 直接把参考帧世界端点投影到当前图像、算观测端点到这条投影线的距离。问题是
 * 端点来自参考帧的深度反投影，本项目深度通道整体偏 3.8%，2 m 处端点偏 7.6 cm
 * （投影回像素约 20 px）。实测：线代价从 39.8e3 降到 17.2e3（LM 正常），但点法
 * 内点每帧平均掉 458 个、采纳率 1/2923 帧。
 *
 * ### 弯路二：解释平面残差（第二版）
 *
 * 改成「n_world = b1 × b2」的平面法向，试图做成纯旋转约束。方向是对的，但犯了一个
 * 几何错误：**过直线与相机中心的平面，随相机中心移动而改变**。参考帧张开的平面和
 * 当前帧张开的平面不是同一张，只有在纯旋转时才重合。desk 场景关键帧间平移 6–11 cm，
 * 残差因此含一个与平移成正比、但被当成旋转误差去消掉的系统偏差。实测采纳率
 * 23/2923 帧，点法内点仍掉 331 个/帧。
 *
 * ### 现在的形式：点线距离（标准做法）
 *
 * 端点深度误差确实存在，但它对「观测点落在投影线上」的影响远小于对「端点位置」
 * 的影响：线段整体沿自身方向的滑动不改变投影线，只有垂直方向的分量才进入残差。
 * 实测方向噪声：p50 长度 45.2 px、端点抖动约 3 px ⇒ 单帧方向噪声 3.8°，落在
 * 投影线上的垂直偏移约 3 px——与点法的重投影阈值（4 px）同量级，不会主导正规方程。
 *
 * 残余的深度敏感度用 Huber 压制，并且只在点法已经给出的位姿附近做小幅修正。
 * 参考：Plücker 坐标线段 BA 的标准残差（Zhang et al., ICRA 2017）。
 */
#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <optional>
#include <vector>

#include "camera/camera.h"
#include "utils/se3.h"

namespace sfc_slam::tracking {

/**
 * @brief 一条线段的点线距离对应。
 *
 * 存世界端点（不是只存平面法向）：点线距离必须先把参考线投影到当前位姿的图像上，
 * 才有一条真正的「投影线」可以量距离。
 */
struct LineDirectionCorrespondence {
  /// 参考线段起点，世界系，米。
  Eigen::Vector3d startWorld = Eigen::Vector3d::Zero();
  /// 参考线段终点，世界系，米。
  Eigen::Vector3d endWorld = Eigen::Vector3d::Zero();
  /// 当前帧观测到的线段起点像素。
  Eigen::Vector2d startPixel = Eigen::Vector2d::Zero();
  /// 当前帧观测到的线段终点像素。
  Eigen::Vector2d endPixel = Eigen::Vector2d::Zero();
  /// 权重：长线段端点抖动相对更小，配对时按长度给，上限见 buildLineCorrespondences。
  double weight = 1.0;
};

/**
 * @brief 线方向精化的求解配置。
 */
struct LineRefinementConfig {
  int maxIterations = 10;              ///< LM 迭代上限
  double convergenceThreshold = 1e-8;  ///< 代价改进低于此值即判收敛
  double initialLambda = 1e-6;         ///< LM 初始阻尼
  double huberDeltaPixels = 3.0;       ///< Huber 阈值（像素），与点法的重投影阈值同尺
  std::size_t minLines = 4;            ///< 少于这么多条线直接放弃（纯旋转 3 自由度，4 条留冗余）
};

/**
 * @brief 线方向精化的结果。
 */
struct LineRefinementResult {
  utils::Mat4 pose = utils::Mat4::Identity();  ///< 精化后的 T_world_camera
  double initialCost = 0.0;                    ///< 初始 Huber 代价（像素²）
  double finalCost = 0.0;                      ///< 收敛时的 Huber 代价
  int iterations = 0;                          ///< 实际迭代次数
  bool converged = false;                      ///< 是否因代价改进不足而收敛
  std::size_t usedLines = 0;                   ///< 真正参与求解的线段数
};

/**
 * @brief 单条线段的点线距离残差（像素）。
 *
 * 残差定义：把参考线段两端投影到当前位姿的图像上得到一条投影线，取**观测端点**
 * 到这条投影线的垂直距离。观测端点有两个，所以残差是 2 维的（起、终各一个）——
 * 这一点与「解释平面」版本不同，那里为了凑 1 维残差取了平均，反而把端点信息
 * 压成了一条与平移耦合的量。
 *
 * @param camera 相机模型（取焦距把无量纲残差换成像素）
 * @param pose 待评估的 T_world_camera
 * @param correspondence 点线距离对应
 * @return 2 维残差 [起点; 终点]；投影退化（端点出图、深度非正）时返回 nullopt
 */
[[nodiscard]] std::optional<Eigen::Vector2d> lineDirectionResidual(
    const camera::Camera& camera, const utils::Mat4& pose,
    const LineDirectionCorrespondence& correspondence);

/**
 * @brief 2 维残差对位姿扰动 [ρ; φ] 的雅可比（2×6）。
 *
 * 与重投影边同构：残差对位姿的导数 = 投影线法向 · 端点雅可比。平移列不再恒为 0
 * （端点位置随位姿平移而变），这正是点线距离能同时约束 6 自由度的原因。
 *
 * @return 雅可比；投影退化时返回 nullopt
 */
[[nodiscard]] std::optional<Eigen::Matrix<double, 2, 6>> lineDirectionJacobian(
    const camera::Camera& camera, const utils::Mat4& pose,
    const LineDirectionCorrespondence& correspondence);

/**
 * @brief 用线段方向约束精化位姿（IRLS-Huber + Levenberg-Marquardt）。
 *
 * 只动位姿，不动线段端点：动端点等于把参考帧的深度噪声转成自由度，正是本文件
 * 开头反对的做法。
 *
 * @param camera 相机模型
 * @param initialPose 点法给出的初始位姿
 * @param correspondences 解释平面对应集合
 * @param config 求解配置
 * @return 精化结果；线段数不足或输入退化时返回 nullopt
 */
[[nodiscard]] std::optional<LineRefinementResult> refinePoseWithLines(
    const camera::Camera& camera, const utils::Mat4& initialPose,
    const std::vector<LineDirectionCorrespondence>& correspondences,
    const LineRefinementConfig& config = {});

}  // namespace sfc_slam::tracking
