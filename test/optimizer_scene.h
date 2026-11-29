#pragma once

/**
 * @file optimizer_scene.h
 * @brief 优化器测试的合成场景构造：确定性随机、位姿扰动、点云与观测。
 *
 * 为什么单独抽头文件：`test_optimizer.cpp`（位姿精化）与
 * `test_optimizer_ba.cpp`（局部 BA）必须用同一套撒点与扰动方式，
 * 否则「同样 40 个点、同样 0.04m 扰动」在两个文件里含义不同，
 * 阈值就没法互相参照。R-012 的单文件 400 行上限也要求按职责拆开。
 *
 * 所有噪声都用「确定性伪随机」而不是 std::random_device：
 * 单测必须每次跑出同一个结果，否则偶发的阈值越界会被当成代码回归来查。
 */

#include <Eigen/Core>

#include <cstdint>
#include <optional>
#include <vector>

#include "camera/camera.h"
#include "optimization/optimizer.h"
#include "synthetic_geometry.h"
#include "utils/se3.h"

namespace sfc_slam::test {

/**
 * @brief 线性同余伪随机数，固定在 [-1, 1)。
 *
 * 用自己实现的 LCG 而不是 std::mt19937 + std::normal_distribution：
 * 后者的实现在不同标准库版本之间会变，同一份测试在 MSVC 升级后可能
 * 从「刚好通过」变成「刚好越界」，那时会浪费一整天排查并不存在的回归。
 */
class DeterministicRandom {
 public:
  explicit DeterministicRandom(std::uint32_t seed) : mState(seed == 0 ? 1 : seed) {}

  /// 均匀分布在 [-1, 1)。
  double symmetric() {
    mState = mState * 1664525u + 1013904223u;
    const double normalized = static_cast<double>(mState >> 8) / 16777216.0;
    return normalized * 2.0 - 1.0;
  }

 private:
  std::uint32_t mState;
};

/// 给位姿加一个小的随机扰动（平移米 + 旋转弧度），模拟「初值不准」。
///
/// 扰动写成左乘 `se3Exp(delta) * pose`：增量作用在**世界系**上。
/// 若写成右乘，同样的 delta 在不同朝向下会产生完全不同的像素位移，
/// 「0.04m 扰动」这句注释就不成立了。
inline utils::Mat4 perturbPose(const utils::Mat4& pose, double translationSigma,
                               double rotationSigma, DeterministicRandom& random) {
  const utils::Se3Vector delta{translationSigma * random.symmetric(),
                               translationSigma * random.symmetric(),
                               translationSigma * random.symmetric(),
                               rotationSigma * random.symmetric(),
                               rotationSigma * random.symmetric(),
                               rotationSigma * random.symmetric()};
  return utils::se3Exp(delta) * pose;
}

/// 单帧场景：世界点 + 各自的像素观测。
struct Scene {
  utils::Mat4 pose;
  std::vector<Eigen::Vector3d> points;
  std::vector<Eigen::Vector2d> pixels;
};

/// 构造一组在相机前方、投影落在图内的世界点，同时返回各自的像素观测。
inline Scene makeScene(const camera::Camera& camera, const utils::Mat4& pose, int pointCount) {
  Scene scene;
  scene.pose = pose;
  scene.points.reserve(static_cast<std::size_t>(pointCount));
  scene.pixels.reserve(static_cast<std::size_t>(pointCount));
  DeterministicRandom random(20261129u);

  // 在相机前方 1.5~3.5 米、横向 ±0.9 米的箱体里撒点，
  // 保证投影落在图像内、且横向分布足够宽（分布退化成一条线时位姿不可约束）。
  for (int index = 0; index < pointCount; ++index) {
    const Eigen::Vector3d pointCamera(0.9 * random.symmetric(), 0.7 * random.symmetric(),
                                      2.5 + 1.0 * random.symmetric());
    const Eigen::Vector3d pointWorld = toWorld(pose, pointCamera);
    const std::optional<Eigen::Vector2d> pixel = projectPixel(camera, pose, pointWorld);
    if (!pixel.has_value()) {
      continue;
    }
    const camera::CameraIntrinsics& intrinsics = camera.intrinsics();
    if (pixel->x() < 20.0 || pixel->x() > intrinsics.width - 20.0 || pixel->y() < 20.0 ||
        pixel->y() > intrinsics.height - 20.0) {
      continue;
    }
    scene.points.push_back(pointWorld);
    scene.pixels.push_back(*pixel);
  }
  return scene;
}

/// 场景像素加噪声（像素单位），模拟检测误差。
inline std::vector<Eigen::Vector2d> addPixelNoise(const std::vector<Eigen::Vector2d>& pixels,
                                                  double sigmaPixels, std::uint32_t seed) {
  DeterministicRandom random(seed);
  std::vector<Eigen::Vector2d> noisy;
  noisy.reserve(pixels.size());
  for (const Eigen::Vector2d& pixel : pixels) {
    noisy.emplace_back(pixel.x() + sigmaPixels * random.symmetric(),
                       pixel.y() + sigmaPixels * random.symmetric());
  }
  return noisy;
}

/// 计算全部观测的重投影均方根误差（像素），用来验证「误差确实在下降」。
inline double reprojectionRms(const camera::Camera& camera, const std::vector<utils::Mat4>& poses,
                              const std::vector<Eigen::Vector3d>& points,
                              const std::vector<optimization::BaObservation>& observations) {
  double squaredSum = 0.0;
  std::size_t used = 0;
  for (const optimization::BaObservation& observation : observations) {
    const std::optional<Eigen::Vector2d> projected =
        projectPixel(camera, poses[observation.frameIndex], points[observation.pointIndex]);
    if (!projected.has_value()) {
      continue;
    }
    squaredSum += (projected->x() - observation.pixel.x()) * (projected->x() - observation.pixel.x()) +
                  (projected->y() - observation.pixel.y()) * (projected->y() - observation.pixel.y());
    ++used;
  }
  if (used == 0) {
    return 0.0;
  }
  return std::sqrt(squaredSum / static_cast<double>(used));
}

/// 一个含多帧的合成 BA 场景：各帧真值位姿 + 点云 + 跨帧观测。
struct BaScene {
  std::vector<utils::Mat4> truth;
  std::vector<Eigen::Vector3d> points;
  std::vector<optimization::BaObservation> observations;
};

inline BaScene makeBaScene(const camera::Camera& camera) {
  BaScene scene;
  // 三帧沿 x 轴平移，带少量旋转 —— 三维结构在不同视角下有不同投影，
  // 若三帧共视且位姿完全相同，BA 就没有可优化的方向。
  scene.truth.push_back(makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.0, 0.0, 0.0)));
  scene.truth.push_back(makePose(0.02, -0.03, 0.10, Eigen::Vector3d(0.25, 0.0, 0.05)));
  scene.truth.push_back(makePose(-0.02, 0.04, 0.20, Eigen::Vector3d(0.50, 0.05, 0.10)));

  DeterministicRandom random(4242u);
  constexpr int kPointCount = 40;
  for (int index = 0; index < kPointCount; ++index) {
    const Eigen::Vector3d pointCamera(1.2 * random.symmetric(), 0.9 * random.symmetric(),
                                      3.0 + 1.2 * random.symmetric());
    // 点定义在第一帧相机系，换算到世界坐标后供三帧共同观测。
    scene.points.push_back(toWorld(scene.truth[0], pointCamera));
  }

  for (std::size_t frameIndex = 0; frameIndex < scene.truth.size(); ++frameIndex) {
    for (std::size_t pointIndex = 0; pointIndex < scene.points.size(); ++pointIndex) {
      const std::optional<Eigen::Vector2d> pixel =
          projectPixel(camera, scene.truth[frameIndex], scene.points[pointIndex]);
      if (!pixel.has_value()) {
        continue;
      }
      const camera::CameraIntrinsics& intrinsics = camera.intrinsics();
      if (pixel->x() < 5.0 || pixel->x() > intrinsics.width - 5.0 || pixel->y() < 5.0 ||
          pixel->y() > intrinsics.height - 5.0) {
        continue;
      }
      scene.observations.push_back(optimization::BaObservation{frameIndex, pointIndex, *pixel});
    }
  }
  return scene;
}

}  // namespace sfc_slam::test
