#include "io/trajectory_smoother.h"

#include <Eigen/Core>

#include <algorithm>
#include <cstddef>
#include <limits>

namespace sfc_slam::io {
namespace {

/// 常数速度模型的状态转移：p' = p + v，v' = v。
Eigen::Matrix2d transitionMatrix() {
  Eigen::Matrix2d transition = Eigen::Matrix2d::Identity();
  transition(0, 1) = 1.0;
  return transition;
}

/// 一帧内速度扰动的协方差（只加在速度上，位置由速度经 F 传播）。
Eigen::Matrix2d processNoise(double velocitySigma) {
  Eigen::Matrix2d noise = Eigen::Matrix2d::Zero();
  noise(1, 1) = velocitySigma * velocitySigma;
  return noise;
}

/// 单轴的 Kalman 前向 + RTS 后向，返回平滑后的位置序列。
std::vector<double> smoothAxis(const std::vector<double>& positions, double positionSigma,
                               double velocitySigma) {
  const std::size_t count = positions.size();
  if (count < 3) {
    return positions;
  }
  const Eigen::Matrix2d transition = transitionMatrix();
  const Eigen::Matrix2d transitionTranspose = transition.transpose();
  const Eigen::Matrix2d noise = processNoise(velocitySigma);
  const double observationVariance = positionSigma * positionSigma;

  std::vector<Eigen::Vector2d> filtered(count);
  std::vector<Eigen::Vector2d> predicted(count);
  std::vector<Eigen::Matrix2d> filteredCovariances(count);
  std::vector<Eigen::Matrix2d> predictedCovariances(count);

  // 首帧没有速度信息：速度方差取无穷大不现实，用一个「速度未知」的宽松起点，
  // 让第一帧之后的过程噪声区把它抹掉。
  Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero();
  covariance(0, 0) = observationVariance;
  // 起始速度按「静止」处理（方差 0），由过程噪声逐步放开：desk2 开局确实是静止的。
  Eigen::Vector2d state = Eigen::Vector2d::Zero();
  state(0) = positions[0];

  for (std::size_t index = 0; index < count; ++index) {
    if (index > 0) {
      state = transition * state;
      covariance = transition * covariance * transitionTranspose + noise;
    }
    predicted[index] = state;
    predictedCovariances[index] = covariance;

    // 观测只有位置一维：S = H P Hᵀ + R 是标量，H = [1 0]。
    const double innovationVariance = covariance(0, 0) + observationVariance;
    if (!(innovationVariance > std::numeric_limits<double>::min())) {
      filtered[index] = state;
      filteredCovariances[index] = covariance;
      continue;
    }
    const Eigen::Vector2d gain = covariance.col(0) / innovationVariance;
    const double innovation = positions[index] - state(0);
    state += gain * innovation;
    // P ← P − K·H·P，且必须显式写成对称形式：直接用 `gain * covariance.row(0)` 会把
    // 左下角算成 -K1·P00（正确是 -K0·P01），协方差不再对称，速度估计随之失真。
    const double p00 = covariance(0, 0);
    const double p01 = covariance(0, 1);
    const double p11 = covariance(1, 1);
    covariance(0, 0) = p00 - gain(0) * p00;
    covariance(0, 1) = p01 - gain(0) * p01;
    covariance(1, 0) = covariance(0, 1);
    covariance(1, 1) = p11 - gain(1) * p01;
    filtered[index] = state;
    filteredCovariances[index] = covariance;
  }

  std::vector<Eigen::Vector2d> smoothed = filtered;
  for (std::size_t step = count - 1; step-- > 0;) {
    const Eigen::Matrix2d nextCovariance = predictedCovariances[step + 1];
    const double determinant = nextCovariance.determinant();
    if (!(determinant > std::numeric_limits<double>::min())) {
      continue;
    }
    Eigen::Matrix2d inverse = Eigen::Matrix2d::Zero();
    inverse(0, 0) = nextCovariance(1, 1) / determinant;
    inverse(0, 1) = -nextCovariance(0, 1) / determinant;
    inverse(1, 0) = -nextCovariance(1, 0) / determinant;
    inverse(1, 1) = nextCovariance(0, 0) / determinant;
    const Eigen::Matrix2d gain = filteredCovariances[step] * transitionTranspose * inverse;
    smoothed[step] = filtered[step] + gain * (smoothed[step + 1] - predicted[step + 1]);
  }

  std::vector<double> result(count);
  for (std::size_t index = 0; index < count; ++index) {
    result[index] = smoothed[index](0);
  }
  return result;
}

}  // namespace

std::vector<TrajectorySample> smoothTrajectory(const std::vector<TrajectorySample>& samples,
                                               const TrajectorySmootherConfig& config) {
  if (samples.size() < 3 || !(config.positionSigmaMeters > 0.0) ||
      !(config.velocitySigmaMeters > 0.0)) {
    return samples;
  }

  // 按时间排序后再平滑：后写入的轨迹文件是按时间读的，但接口不该依赖调用方的顺序。
  std::vector<std::size_t> order(samples.size());
  for (std::size_t index = 0; index < order.size(); ++index) {
    order[index] = index;
  }
  std::stable_sort(order.begin(), order.end(), [&samples](std::size_t lhs, std::size_t rhs) {
    return samples[lhs].timestamp < samples[rhs].timestamp;
  });

  std::vector<TrajectorySample> sorted;
  sorted.reserve(samples.size());
  for (const std::size_t index : order) {
    sorted.push_back(samples[index]);
  }

  std::vector<TrajectorySample> smoothed = sorted;
  for (int axis = 0; axis < 3; ++axis) {
    std::vector<double> coordinates;
    coordinates.reserve(sorted.size());
    for (const TrajectorySample& sample : sorted) {
      coordinates.push_back(sample.pose(axis, 3));
    }
    const std::vector<double> result =
        smoothAxis(coordinates, config.positionSigmaMeters, config.velocitySigmaMeters);
    for (std::size_t index = 0; index < result.size(); ++index) {
      smoothed[index].pose(axis, 3) = result[index];
    }
  }
  return smoothed;
}

}  // namespace sfc_slam::io
