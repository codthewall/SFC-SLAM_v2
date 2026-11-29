/**
 * @file test_motion_model.cpp
 * @brief P6.2 恒速运动模型：外推正确性与采样管理。
 *
 * 这里最要紧的一条是「α = 2 时预测恰好等于两倍位移」。把外推写成世界系左乘
 * `T_last * T_first^{-1} * T_last` 时，α = 1 仍然正确，只有 α = 2 才暴露：
 * 它会多乘一次末位姿，预测随帧数指数偏离。单帧测试看不出来，连续跟踪里
 * 表现为「几十帧后突然跟丢」，所以必须在这里钉死。
 */

#include <gtest/gtest.h>

#include <Eigen/Core>

#include <cstddef>
#include <optional>
#include <stdexcept>

#include "synthetic_geometry.h"
#include "tracking/motion_model.h"
#include "utils/se3.h"

namespace sfc_slam::test {
namespace {

using tracking::MotionModel;
using tracking::MotionModelConfig;

/// 沿 x 轴匀速平移的位姿序列：第 n 步位移 n * step 米。
utils::Mat4 translationAt(double step, double seconds) {
  return makePose(0.0, 0.0, 0.0, Eigen::Vector3d(step * seconds / 1.0, 0.0, 0.0));
}

// ---------------------------------------------------------------------------
// 外推
// ---------------------------------------------------------------------------

TEST(MotionModel, ExtrapolatesConstantTranslation) {
  MotionModel model;
  model.update(0.0, translationAt(0.1, 0.0));
  model.update(1.0, translationAt(0.1, 1.0));

  // 目标时刻是窗口末端的下一个间隔：α = 2，预测位移应为 0.2 米。
  const std::optional<utils::Mat4> predicted = model.predict(2.0);
  ASSERT_TRUE(predicted.has_value()) << "两个采样就应当能外推";
  const utils::Mat4 expected = translationAt(0.1, 2.0);
  EXPECT_LT(translationError(expected, *predicted), 1e-12);
  EXPECT_LT(rotationError(expected, *predicted), 1e-12);
}

TEST(MotionModel, ExtrapolatesConstantRotation) {
  MotionModel model;
  model.update(0.0, makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero()));
  model.update(1.0, makePose(0.0, 0.0, 0.1, Eigen::Vector3d::Zero()));

  const std::optional<utils::Mat4> predicted = model.predict(2.0);
  ASSERT_TRUE(predicted.has_value());
  // 绕 z 轴每步 0.1 弧度，外推一步后应为 0.2 弧度。
  const utils::Mat4 expected = makePose(0.0, 0.0, 0.2, Eigen::Vector3d::Zero());
  EXPECT_LT(rotationError(expected, *predicted), 1e-12);
  EXPECT_LT(translationError(expected, *predicted), 1e-12);
}

TEST(MotionModel, InterpolatesInsideWindow) {
  MotionModel model;
  model.update(0.0, translationAt(0.1, 0.0));
  model.update(1.0, translationAt(0.1, 1.0));

  // α = 0.5：预测应正好落在两个采样中间。
  const std::optional<utils::Mat4> predicted = model.predict(0.5);
  ASSERT_TRUE(predicted.has_value());
  EXPECT_LT(translationError(translationAt(0.1, 0.5), *predicted), 1e-12);
}

TEST(MotionModel, UsesWindowEndpointsNotJustLastTwo) {
  MotionModelConfig config;
  config.window = 3;
  MotionModel model(config);
  model.update(0.0, translationAt(0.1, 0.0));
  model.update(1.0, translationAt(0.1, 1.0));
  model.update(2.0, translationAt(0.1, 2.0));
  ASSERT_EQ(model.sampleCount(), std::size_t{3});

  // 首尾跨度 2 秒，目标在 3 秒处：α = 1.5，预测位移 0.3 米。
  const std::optional<utils::Mat4> predicted = model.predict(3.0);
  ASSERT_TRUE(predicted.has_value());
  EXPECT_LT(translationError(translationAt(0.1, 3.0), *predicted), 1e-12);
}

TEST(MotionModel, WindowKeepsOnlyLatestSamples) {
  MotionModelConfig config;
  config.window = 2;
  MotionModel model(config);
  for (int step = 0; step < 10; ++step) {
    model.update(static_cast<double>(step), translationAt(0.1, static_cast<double>(step)));
  }
  EXPECT_EQ(model.sampleCount(), std::size_t{2});

  // 只剩最后两个采样（t=8, t=9），因此 t=10 处的外推仍是 0.1 米间隔。
  const std::optional<utils::Mat4> predicted = model.predict(10.0);
  ASSERT_TRUE(predicted.has_value());
  EXPECT_LT(translationError(translationAt(0.1, 10.0), *predicted), 1e-12);
}

// ---------------------------------------------------------------------------
// 采样不足与非法输入
// ---------------------------------------------------------------------------

TEST(MotionModel, PredictNeedsTwoSamples) {
  MotionModel model;
  EXPECT_FALSE(model.predict(0.0).has_value()) << "空模型不该给出预测";

  model.update(0.0, utils::identityTransform());
  EXPECT_FALSE(model.predict(1.0).has_value()) << "单个采样无法定义速度";
}

TEST(MotionModel, PredictRejectsNonFutureTimestamp) {
  MotionModel model;
  model.update(0.0, translationAt(0.1, 0.0));
  model.update(1.0, translationAt(0.1, 1.0));

  // α = 0 与 α < 0 都不是外推：模型不该倒放。
  EXPECT_FALSE(model.predict(0.0).has_value());
  EXPECT_FALSE(model.predict(-1.0).has_value());
}

TEST(MotionModel, ResetDropsHistory) {
  MotionModel model;
  model.update(0.0, utils::identityTransform());
  model.update(1.0, translationAt(0.1, 1.0));
  ASSERT_EQ(model.sampleCount(), std::size_t{2});

  model.reset();
  EXPECT_EQ(model.sampleCount(), std::size_t{0});
  EXPECT_FALSE(model.predict(2.0).has_value());
}

TEST(MotionModel, NonRigidPoseClearsHistory) {
  MotionModel model;
  model.update(0.0, utils::identityTransform());
  model.update(1.0, translationAt(0.1, 1.0));

  utils::Mat4 scaled = utils::identityTransform();
  scaled.topLeftCorner<3, 3>() *= 2.0;
  model.update(2.0, scaled);

  // 非法位姿作废整段历史，退化成「无预测」而不是算出错误速度。
  EXPECT_EQ(model.sampleCount(), std::size_t{0});
}

TEST(MotionModel, TimestampRegressionClearsHistory) {
  MotionModel model;
  model.update(0.0, utils::identityTransform());
  model.update(1.0, translationAt(0.1, 1.0));

  model.update(0.5, translationAt(0.1, 0.5));
  // 时间戳倒退会让首尾间隔失去物理意义，因此保留的只有新采样本身。
  EXPECT_EQ(model.sampleCount(), std::size_t{1});
  EXPECT_FALSE(model.predict(1.5).has_value());
}

TEST(MotionModel, RejectsWindowSmallerThanTwo) {
  MotionModelConfig config;
  config.window = 1;
  EXPECT_THROW(MotionModel{config}, std::invalid_argument);
}

TEST(MotionModel, DefaultConfigKeepsTwoSamples) {
  const MotionModel model;
  EXPECT_EQ(model.config().window, 2);
}

}  // namespace
}  // namespace sfc_slam::test
