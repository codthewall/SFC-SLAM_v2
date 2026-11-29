#pragma once

/**
 * @file motion_model.h
 * @brief 恒速运动模型：用最近若干帧位姿外推当前帧位姿初值。
 *
 * 为什么需要它：PnP RANSAC 的最小集求解对初值敏感，位姿初值差得多时
 * 内点比例会从 80% 掉到 20%，于是「明明能跟上的帧」被判成跟踪失败。
 * ORB-SLAM3 的做法也一样：先用恒速模型给个几像素以内的预测，再投影匹配。
 *
 * 运动假设与公式（务必按这个顺序读，写反方向会让预测一路发散）：
 * - 位姿约定沿用全项目的 `T_world_camera`（X_w = T * X_c）。
 * - 取窗口内最早与最晚两个采样，算出相机系的相对增量
 *   `D = T_first^{-1} * T_last`（即 `utils::se3Relative`）。
 * - 外推写成 `T(t) = T_first * D^α`，其中 `α = (t - t_first) / (t_last - t_first)`。
 *
 * 为什么是右乘 `D^α` 而不是「世界系速度左乘」：两种写法在 α == 1 时都回到
 * `T_last`，但只有左乘 `D^2` 才等价于匀速。把 `T(t) = V^α * T_last`
 * （V = T_last * T_first^{-1}）代入 α = 2 会得到 `T_last * T_first^{-1} * T_last`，
 * 多乘了一次末位姿，预测会随帧数指数偏离。这个错误在单帧上只差几厘米，
 * 在连续跟踪里表现为「几十帧后突然跟丢」。
 *
 * 关于窗口：`window` 是保留的采样个数，速度用窗口**首尾**两个采样估计，
 * 而不是只用最后两帧。取首尾等于对窗口内的位移做一次平均，抗单帧检测抖动；
 * 代价是在明显加速时外推会略微滞后——首版接受这个取舍。
 */

#include <cstddef>
#include <optional>
#include <vector>

#include "utils/se3.h"

namespace sfc_slam::tracking {

/**
 * @brief 运动模型参数。
 *
 * `window` 至少为 2：只有一个采样时无法定义速度，`predict()` 会返回空。
 */
struct MotionModelConfig {
  /// 保留的最近位姿采样个数，含当前帧。
  int window = 2;
};

/**
 * @brief 恒速运动模型。
 *
 * 线程安全性：不做内部加锁，按「每帧在跟踪线程里串行调用」使用。
 */
class MotionModel {
 public:
  /// @throws std::invalid_argument window 小于 2。
  explicit MotionModel(MotionModelConfig config = {});

  [[nodiscard]] const MotionModelConfig& config() const { return mConfig; }

  /// 丢弃全部历史。跟踪丢失后重新开始时必须调用，否则会拿旧轨迹外推。
  void reset();

  /**
   * @brief 记录一帧的位姿。
   *
   * 两种情况下会先清空历史再记录：位姿不是刚体变换、时间戳不晚于上一条采样。
   * 理由是这两种输入都会让「首尾间隔」失去物理意义，留着旧采样只会算出
   * 一个自洽但错误的预测；清空后退化成「无预测」，上层自然回退到参考帧位姿。
   *
   * @param timestamp 时间戳，单位秒。
   * @param pose T_world_camera 位姿。
   */
  void update(double timestamp, const utils::Mat4& pose);

  /**
   * @brief 外推某个时刻的位姿。
   * @param timestamp 目标时刻，单位秒；必须晚于窗口内最早的采样。
   * @return 预测位姿；采样不足或时间戳不合法时返回 std::nullopt。
   */
  [[nodiscard]] std::optional<utils::Mat4> predict(double timestamp) const;

  /// 当前保留的采样个数，用于日志与测试。
  [[nodiscard]] std::size_t sampleCount() const { return mSamples.size(); }

 private:
  /// 一条历史采样。
  struct Sample {
    double timestamp = 0.0;
    utils::Mat4 pose = utils::identityTransform();
  };

  MotionModelConfig mConfig;
  std::vector<Sample> mSamples;
};

}  // namespace sfc_slam::tracking
