/**
 * @file triangulation_fixture.h
 * @brief `test_triangulation*.cpp` 共用的标准场景与结果取值助手。
 *
 * ## 为什么阈值能压到 1e-6 米
 * 合成数据没有像素噪声，也没有深度噪声：像素由真值点精确投影得到，解出的点
 * 必然回到原处。这种情况下误差只可能来自「公式写错」。把阈值放在 1e-6，
 * 一旦有人把世界→相机的方向写反（`R X_w + t` 而不是 `Rᵀ(X_w − t)`），
 * 误差会是米级，测试立刻炸——这正是这组用例的价值，不是「精度有多高」。
 */

#pragma once

#include <gtest/gtest.h>

#include <optional>
#include <variant>

#include <Eigen/Core>

#include "camera/camera.h"
#include "mapping/triangulation.h"
#include "synthetic_geometry.h"
#include "utils/se3.h"

namespace sfc_slam::test {

/// 无噪声合成数据上的位置还原误差上限（米）。
inline constexpr double kPositionToleranceMeters = 1e-6;
/// 视差的角度容差（度）。
inline constexpr double kParallaxToleranceDegrees = 1e-6;

/**
 * @brief 一套标准场景：A 在原点朝 +z，B 沿 +x 平移 0.5 米，点在 (0, 0, 3)。
 *
 * 基线 0.5 米、深度 3 米给出约 9.46° 视差：远高于 1° 下限（不触发视差拒绝），
 * 又远低于退化区（不触发数值病态），是检验「正常情况能过」的中性选择。
 */
struct TriangulationRig {
  camera::PinholeRgbdCamera camera = makeCamera();
  utils::Mat4 poseFirst = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  utils::Mat4 poseSecond = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.5, 0.0, 0.0));
  Eigen::Vector3d pointWorld = Eigen::Vector3d(0.0, 0.0, 3.0);
};

/// 把真值点投影到给定位姿，组装一个视角观测；投影失败返回空。
inline std::optional<mapping::ViewObservation> viewOf(const camera::Camera& camera,
                                                      const utils::Mat4& pose,
                                                      const Eigen::Vector3d& pointWorld) {
  const std::optional<Eigen::Vector2d> pixel = projectPixel(camera, pose, pointWorld);
  if (!pixel.has_value()) {
    return std::nullopt;
  }
  mapping::ViewObservation view;
  view.pose = pose;
  view.camera = &camera;
  view.pixel = *pixel;
  return view;
}

/// 契约：rig 必须能构造出两个有效视角，否则后面的断言都在测空气。
inline mapping::ViewObservation requireView(const camera::Camera& camera, const utils::Mat4& pose,
                                            const Eigen::Vector3d& pointWorld) {
  const std::optional<mapping::ViewObservation> view = viewOf(camera, pose, pointWorld);
  EXPECT_TRUE(view.has_value()) << "真值点在给定位姿下投影失败，测试场景本身有问题";
  return view.value_or(mapping::ViewObservation{});
}

/// 成功时取出结果，失败时给出拒绝理由，让 ASSERT 的输出直接说明问题。
inline std::optional<mapping::TriangulationResult> resultOf(
    const mapping::TriangulationOutcome& outcome) {
  if (std::holds_alternative<mapping::TriangulationResult>(outcome)) {
    return std::get<mapping::TriangulationResult>(outcome);
  }
  return std::nullopt;
}

inline std::optional<mapping::TriangulationRejection> rejectionOf(
    const mapping::TriangulationOutcome& outcome) {
  if (std::holds_alternative<mapping::TriangulationRejection>(outcome)) {
    return std::get<mapping::TriangulationRejection>(outcome);
  }
  return std::nullopt;
}

/// 断言被指定理由拒绝，且拒绝码真的对得上（而不是碰巧被别的关卡拦下）。
inline void expectRejected(const mapping::TriangulationOutcome& outcome,
                           mapping::TriangulationRejection expected) {
  const std::optional<mapping::TriangulationRejection> rejection = rejectionOf(outcome);
  ASSERT_TRUE(rejection.has_value()) << "期望被拒绝，实际三角化成功";
  EXPECT_EQ(*rejection, expected) << "拒绝理由不符：" << mapping::describeRejection(*rejection);
}

}  // namespace sfc_slam::test
