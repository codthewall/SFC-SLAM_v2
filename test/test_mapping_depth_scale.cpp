/**
 * @file test_mapping_depth_scale.cpp
 * @brief `mapping::estimateDepthScale` 的单元测试：合成平面 + 已知尺度。
 *
 * 合成方式与工具一致：世界系平面 `n·X = e`，相机中心 `t`，相机系测得距离
 * `o = e - n·t`；深度整体缩放 k 后 `o^meas = k·o`。回归 `o^meas = c + v·t` 得到
 * `k = |v|`、`n = -v/|v|`。
 */

#include <cmath>
#include <cstddef>
#include <vector>

#include <Eigen/Core>
#include <gtest/gtest.h>

#include "mapping/depth_scale.h"

namespace sfc_slam::mapping {
namespace {

/**
 * @brief 造一块平面上的 `count` 个观测。
 *
 * 相机中心沿 `direction` 移动，同时按 `bend * step * (1 - step)` 弯出去：真实手持轨迹
 * 不会是一条直线，而四参数模型（截距 + 三个斜率）在相机中心共线时是**欠定**的——
 * `o` 只随一个方向变化，k 与「法向在运动方向上的投影」分不开，正规方程奇异。
 */
std::vector<DepthScaleSample> makePlaneSamples(const Eigen::Vector3d& normal,
                                               double planeDistance, double scale,
                                               std::size_t count, const Eigen::Vector3d& start,
                                               const Eigen::Vector3d& direction,
                                               double noiseMeters = 0.0,
                                               const Eigen::Vector3d& bend =
                                                   Eigen::Vector3d(0.0, 0.0, 0.0)) {
  const Eigen::Vector3d axis = normal.normalized();
  std::vector<DepthScaleSample> samples;
  samples.reserve(count);
  for (std::size_t index = 0; index < count; ++index) {
    const double step = static_cast<double>(index) / static_cast<double>(count - 1);
    const Eigen::Vector3d center = start + direction * step + bend * (step * (1.0 - step));
    DepthScaleSample sample;
    sample.timestamp = 0.03 * static_cast<double>(index);
    const double wobble = noiseMeters > 0.0 ? ((index % 2 == 0 ? 1.0 : -1.0) * noiseMeters) : 0.0;
    sample.offsetMeters = scale * (planeDistance - axis.dot(center)) + wobble;
    sample.centerWorld = center;
    // 量测法向：真实流程里来自平面提取，这里给精确值，尺度由位移定。
    sample.normalWorld = axis;
    samples.push_back(sample);
  }
  return samples;
}

TEST(DepthScale, RecoversKnownScaleFromOnePlane) {
  const std::vector<DepthScaleSample> samples =
      makePlaneSamples(Eigen::Vector3d::UnitZ(), 1.8, 1.05, 60, Eigen::Vector3d(0.0, 0.0, 0.4),
                       Eigen::Vector3d(0.05, 0.02, 1.2), 0.0, Eigen::Vector3d(0.4, 0.3, 0.0));
  const std::vector<DepthScaleFit> fits = estimateDepthScale(samples);
  ASSERT_EQ(fits.size(), 1U);
  EXPECT_NEAR(fits.front().scale, 1.05, 1e-6);
  EXPECT_NEAR(fits.front().explainedR2, 1.0, 1e-9);
  EXPECT_EQ(fits.front().used, 60U);
  EXPECT_GT(fits.front().normal.z(), 0.99);
}

TEST(DepthScale, SeparatesTwoPlanesThatShareOneScale) {
  // 尺度是传感器属性、对所有平面相同；两块平面各有自己的常数，靠法向分开。
  std::vector<DepthScaleSample> samples =
      makePlaneSamples(Eigen::Vector3d::UnitZ(), 1.6, 1.05, 60, Eigen::Vector3d(0.0, 0.0, 0.3),
                       Eigen::Vector3d(0.04, 0.0, 1.3), 0.0, Eigen::Vector3d(0.35, 0.2, 0.0));
  const std::vector<DepthScaleSample> wall =
      makePlaneSamples(Eigen::Vector3d::UnitX(), 1.2, 1.05, 60, Eigen::Vector3d(0.2, 0.0, 0.0),
                       Eigen::Vector3d(1.1, 0.03, 0.0), 0.0, Eigen::Vector3d(0.0, 0.4, 0.25));
  samples.insert(samples.end(), wall.begin(), wall.end());

  const std::vector<DepthScaleFit> fits = estimateDepthScale(samples);
  ASSERT_EQ(fits.size(), 2U);

  bool floorSeen = false;
  bool wallSeen = false;
  for (const DepthScaleFit& fit : fits) {
    EXPECT_NEAR(fit.scale, 1.05, 2e-3);
    if (fit.normal.z() > 0.99) {
      floorSeen = true;
      EXPECT_GE(fit.used, 55U);
    } else if (fit.normal.x() > 0.99) {
      wallSeen = true;
      EXPECT_GE(fit.used, 55U);
    }
  }
  EXPECT_TRUE(floorSeen);
  EXPECT_TRUE(wallSeen);
}

TEST(DepthScale, ReturnsNothingWhenSamplesAreTooFew) {
  const std::vector<DepthScaleSample> samples =
      makePlaneSamples(Eigen::Vector3d::UnitZ(), 1.6, 1.02, 12, Eigen::Vector3d::Zero(),
                       Eigen::Vector3d(0.0, 0.0, 1.0));
  EXPECT_TRUE(estimateDepthScale(samples).empty());
}

TEST(DepthScale, ToleratesMillimetreNoise) {
  const std::vector<DepthScaleSample> samples =
      makePlaneSamples(Eigen::Vector3d::UnitZ(), 2.0, 1.04, 80, Eigen::Vector3d::Zero(),
                       Eigen::Vector3d(0.03, 0.01, 1.4), 0.002, Eigen::Vector3d(0.5, 0.4, 0.0));
  const std::vector<DepthScaleFit> fits = estimateDepthScale(samples);
  ASSERT_EQ(fits.size(), 1U);
  EXPECT_NEAR(fits.front().scale, 1.04, 2e-3);
  EXPECT_LT(fits.front().rmsMeters, 0.004);
  EXPECT_GT(fits.front().scaleError, 0.0);
  EXPECT_LT(fits.front().scaleError, 1e-3);
}

TEST(DepthScale, DropsParallelPlaneAtAnotherDistance) {
  // 同一法向、不同距离的两块平面，横向隔开（真实桌面序列里桌面与远处地面就是这种关系）：
  // 两族都能估出来，主导的一块内点更多。
  std::vector<DepthScaleSample> samples =
      makePlaneSamples(Eigen::Vector3d::UnitZ(), 1.5, 1.05, 40, Eigen::Vector3d(0.0, 0.0, 0.2),
                       Eigen::Vector3d(0.02, 0.0, 1.0), 0.0, Eigen::Vector3d(0.3, 0.25, 0.0));
  const std::vector<DepthScaleSample> far =
      makePlaneSamples(Eigen::Vector3d::UnitZ(), 3.2, 1.05, 20, Eigen::Vector3d(2.6, 0.0, 0.2),
                       Eigen::Vector3d(0.02, 0.0, 1.0), 0.0, Eigen::Vector3d(0.0, 0.2, 0.0));
  samples.insert(samples.end(), far.begin(), far.end());

  const std::vector<DepthScaleFit> fits = estimateDepthScale(samples);
  // 法向相同 ⇒ 归到同一族；族内按常数（平面距离）只保留主导的那块，另一块作为离群剔掉。
  ASSERT_EQ(fits.size(), 1U);
  EXPECT_NEAR(fits.front().scale, 1.05, 2e-3);
  EXPECT_EQ(fits.front().used, 40U);
}

TEST(DepthScale, IgnoresTiltedNormalAssumption) {
  // 关键回归：法向不是输入而是拟合出来的。相机沿 x 走，平面法向与 x 成 30°。
  const Eigen::Vector3d normal =
      Eigen::Vector3d(std::sin(0.5235987755982988), 0.0, std::cos(0.5235987755982988));
  const std::vector<DepthScaleSample> samples =
      makePlaneSamples(normal, 2.0, 1.03, 70, Eigen::Vector3d(-0.6, 0.1, 0.0),
                       Eigen::Vector3d(1.2, -0.05, 0.3), 0.003, Eigen::Vector3d(0.5, 0.4, 0.2));
  DepthScaleConfig config;
  config.minSpanMeters = 0.5;
  const std::vector<DepthScaleFit> fits = estimateDepthScale(samples, config);
  ASSERT_EQ(fits.size(), 1U);
  // 合成路径在法向上的跨度只有 0.86 m，低于真实数据的 1 m 门槛（`minSpanMeters`），
  // 这里显式放宽——本用例验的是「法向能自己找回来」，不是跨度门槛。
  EXPECT_GT(fits.front().spanMeters, 0.5);
  EXPECT_NEAR(fits.front().scale, 1.03, 5e-3);
  EXPECT_NEAR(fits.front().normal.dot(normal), 1.0, 1e-2);
}

}  // namespace
}  // namespace sfc_slam::mapping
