/**
 * @file test_local_mapper_config.cpp
 * @brief 局部建图的配置面：构造期校验、配置原样返回、默认值与样例 YAML 对齐。
 *
 * 单独成文件的理由：这一份全都不碰地图——非法配置必须在 `LocalMapper` 构造时
 * 就抛，而不是等第一次建图才炸。跑起来毫秒级，改配置默认值或加校验条件时
 * 只跑这一份就够。
 */

#include <gtest/gtest.h>

#include <stdexcept>

#include "mapping/local_mapper.h"

namespace sfc_slam {
namespace {

TEST(LocalMapperConfig, RejectsInvalidConfigs) {
  const auto expectRejected = [](mapping::LocalMapperConfig config) {
    EXPECT_THROW(mapping::LocalMapper{config}, std::invalid_argument);
  };

  mapping::LocalMapperConfig noPartners;
  noPartners.maxCovisibleKeyFrames = 0;
  expectRejected(noPartners);

  mapping::LocalMapperConfig zeroRadius;
  zeroRadius.searchRadiusPixels = 0.0;
  expectRejected(zeroRadius);

  mapping::LocalMapperConfig negativeHamming;
  negativeHamming.maxHammingDistance = -1;
  expectRejected(negativeHamming);

  mapping::LocalMapperConfig zeroRatio;
  zeroRatio.nnRatio = 0.0;
  expectRejected(zeroRatio);

  mapping::LocalMapperConfig largeRatio;
  largeRatio.nnRatio = 1.5;
  expectRejected(largeRatio);

  // 三角化参数非法时也要在构造期就拦住，而不是等第一次建图才炸。
  mapping::LocalMapperConfig negativeParallax;
  negativeParallax.triangulation.minParallaxDegrees = -1.0;
  expectRejected(negativeParallax);

  mapping::LocalMapperConfig invertedDepthRange;
  invertedDepthRange.triangulation.minDepthMeters = 5.0;
  invertedDepthRange.triangulation.maxDepthMeters = 1.0;
  expectRejected(invertedDepthRange);

  mapping::LocalMapperConfig zeroReprojection;
  zeroReprojection.triangulation.maxReprojectionErrorPixels = 0.0;
  expectRejected(zeroReprojection);

  // 深度取样参数非法同样在构造期拦住：负半径会让窗口下标越界，负跳变门限
  // 会让每个样本都被判成「边缘混像素」而静默丢掉整帧建点。
  mapping::LocalMapperConfig negativeSampleRadius;
  negativeSampleRadius.depthSampleRadiusPixels = -1;
  expectRejected(negativeSampleRadius);

  mapping::LocalMapperConfig negativeDiscontinuity;
  negativeDiscontinuity.depthSampleDiscontinuityMeters = -0.01;
  expectRejected(negativeDiscontinuity);

  EXPECT_NO_THROW(mapping::LocalMapper{});
}

TEST(LocalMapperConfig, DepthSampleDefaultsAreOff) {
  // R-034：新增参数默认取「不改行为」的一侧，取样半径 0 = 单像素最近格。
  const mapping::LocalMapperConfig config;
  EXPECT_EQ(config.depthSampleRadiusPixels, 0);
  EXPECT_DOUBLE_EQ(config.depthSampleDiscontinuityMeters, 0.0);
}

TEST(LocalMapperConfig, ConfigIsReturnedVerbatim) {
  mapping::LocalMapperConfig config;
  config.maxCovisibleKeyFrames = 3;
  config.searchRadiusPixels = 12.5;
  config.maxHammingDistance = 40;
  config.nnRatio = 0.6;
  config.triangulation.minParallaxDegrees = 2.5;

  const mapping::LocalMapper mapper(config);
  EXPECT_EQ(mapper.config().maxCovisibleKeyFrames, 3U);
  EXPECT_DOUBLE_EQ(mapper.config().searchRadiusPixels, 12.5);
  EXPECT_EQ(mapper.config().maxHammingDistance, 40);
  EXPECT_DOUBLE_EQ(mapper.config().nnRatio, 0.6);
  EXPECT_DOUBLE_EQ(mapper.config().triangulation.minParallaxDegrees, 2.5);
}

TEST(LocalMapperConfig, DefaultsMatchSampleYaml) {
  // 与 config/tum_rgbd.yaml 的 LocalMapping 段对齐：改默认值时必须同步改配置，
  // 否则「跑配置」和「跑默认」会给出不同的地图。
  const mapping::LocalMapperConfig config;
  EXPECT_DOUBLE_EQ(config.triangulation.minParallaxDegrees, 1.0);
  EXPECT_DOUBLE_EQ(config.triangulation.maxReprojectionErrorPixels, 4.0);
  EXPECT_EQ(config.maxCovisibleKeyFrames, 10U);
  EXPECT_DOUBLE_EQ(config.searchRadiusPixels, 30.0);
}

}  // namespace
}  // namespace sfc_slam
