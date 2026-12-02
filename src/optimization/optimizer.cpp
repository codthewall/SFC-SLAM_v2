/**
 * @file optimizer.cpp
 * @brief 优化器公共部分：配置校验与错误文本。
 */

#include "optimization/optimizer.h"

#include <sstream>

namespace sfc_slam::optimization {

std::string OptimizationError::describe() const {
  return message;
}

std::string validateConfig(const OptimizerConfig& config) {
  if (config.maxIterations < 1) {
    return "maxIterations 必须 >= 1";
  }
  if (config.convergenceThreshold < 0.0) {
    return "convergenceThreshold 必须 >= 0";
  }
  if (config.lambdaInitial < 1e-15) {
    return "lambdaInitial 必须 >= 1e-15";
  }
  if (config.huberDelta < 0.0) {
    // 0 是合法的，表示「关掉鲁棒核」。
    return "huberDelta 必须 >= 0（0 表示不使用鲁棒核）";
  }
  if (config.depthSigmaMeters < 0.0) {
    // 0 是合法的，表示「不装配深度边」。
    return "depthSigmaMeters 必须 >= 0（0 表示不使用深度边）";
  }
  if (config.depthSigmaRelativeMeters < 0.0) {
    // 0 是合法的，表示「σ 与距离无关」，与加这一项之前完全一致。
    return "depthSigmaRelativeMeters 必须 >= 0（0 表示不考虑距离对深度噪声的影响）";
  }
  if (config.depthSigmaQuadraticMeters < 0.0) {
    // 0 是合法的，表示「σ 里没有 z² 项」，与加这一项之前完全一致。
    return "depthSigmaQuadraticMeters 必须 >= 0（0 表示 σ 里没有 z² 项）";
  }
  if (config.depthHuberDeltaMeters < 0.0) {
    return "depthHuberDeltaMeters 必须 >= 0（0 表示深度边不使用鲁棒核）";
  }
  return {};
}

}  // namespace sfc_slam::optimization
