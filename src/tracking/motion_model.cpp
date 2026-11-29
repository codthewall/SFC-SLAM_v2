/**
 * @file motion_model.cpp
 * @brief 恒速运动模型的实现。
 */

#include "tracking/motion_model.h"

#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>

namespace sfc_slam::tracking {

MotionModel::MotionModel(MotionModelConfig config) : mConfig(config) {
  if (mConfig.window < 2) {
    throw std::invalid_argument("MotionModel: window 必须大于等于 2，当前 " +
                                std::to_string(mConfig.window));
  }
}

void MotionModel::reset() { mSamples.clear(); }

void MotionModel::update(double timestamp, const utils::Mat4& pose) {
  if (!std::isfinite(timestamp) || !utils::isRigidTransform(pose)) {
    // 非法采样本身无法参与外推，而它一旦进了窗口就会把首尾间隔算错，
    // 所以直接作废整段历史：退化成「无预测」比预测错更安全。
    reset();
    return;
  }
  if (!mSamples.empty() && !(timestamp > mSamples.back().timestamp)) {
    // 时间戳重复或倒退：旧采样与新采样之间的间隔没有物理意义。
    reset();
  }

  Sample sample;
  sample.timestamp = timestamp;
  sample.pose = pose;
  mSamples.push_back(sample);

  const std::size_t limit = static_cast<std::size_t>(mConfig.window);
  while (mSamples.size() > limit) {
    mSamples.erase(mSamples.begin());
  }
}

std::optional<utils::Mat4> MotionModel::predict(double timestamp) const {
  if (!std::isfinite(timestamp) || mSamples.size() < 2) {
    return std::nullopt;
  }

  const Sample& first = mSamples.front();
  const Sample& last = mSamples.back();
  const double span = last.timestamp - first.timestamp;
  if (!(span > 0.0)) {
    return std::nullopt;
  }

  const double alpha = (timestamp - first.timestamp) / span;
  // alpha <= 0 意味着目标时刻不晚于窗口起点：这不是外推，是要求模型倒放。
  if (!(alpha > 0.0) || !std::isfinite(alpha)) {
    return std::nullopt;
  }

  const utils::Mat4 step = utils::se3Relative(first.pose, last.pose);
  const utils::Se3Vector delta = utils::se3Log(step);
  return first.pose * utils::se3Exp(delta * alpha);
}

}  // namespace sfc_slam::tracking
