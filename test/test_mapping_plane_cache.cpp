/**
 * @file test_mapping_plane_cache.cpp
 * @brief 平面量测缓存的验收：同一帧只算一次、否定结果也缓存、能清空。
 */

#include <gtest/gtest.h>

#include <opencv2/core.hpp>

#include <cstddef>
#include <optional>

#include "camera/camera.h"
#include "features/feature_extractor.h"
#include "map/key_frame.h"
#include "mapping/plane_cache.h"
#include "mapping/plane_extractor.h"
#include "synthetic_geometry.h"
#include "utils/se3.h"

namespace sfc_slam::test {
namespace {

/// 正对相机的平面深度图（法向 -z，沿光轴 1.5 m）。
cv::Mat frontalDepth() {
  cv::Mat depth(480, 640, CV_32F, cv::Scalar(0.0F));
  for (int v = 0; v < 480; ++v) {
    auto* row = depth.ptr<float>(v);
    for (int u = 0; u < 640; ++u) {
      row[u] = 1.5F;
    }
  }
  return depth;
}

/// 用给定的深度图搭一个关键帧（特征为空：平面缓存只看深度与相机）。
map::KeyFrame makeFrame(std::uint64_t id, const camera::Camera& camera, cv::Mat depth) {
  return map::KeyFrame(id, 0.0, utils::Mat4::Identity(), features::Features{}, std::move(depth),
                       &camera);
}

}  // namespace

/// 同一帧查询两次：结果一致，且只占一个缓存条目。
TEST(PlaneCache, ReturnsTheSameObservationForOneFrame) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  map::KeyFrame frame = makeFrame(1, camera, frontalDepth());

  mapping::PlaneCache cache;
  const std::optional<mapping::PlaneObservation> first = cache.lookup(frame);
  const std::optional<mapping::PlaneObservation> second = cache.lookup(frame);

  ASSERT_TRUE(first.has_value()) << "正对相机的平面没被提取出来";
  ASSERT_TRUE(second.has_value());
  EXPECT_NEAR(first->normalCamera.z(), -1.0, 1e-3);
  EXPECT_DOUBLE_EQ(first->offsetMeters, second->offsetMeters);
  EXPECT_EQ(first->inlierCount, second->inlierCount);
  EXPECT_EQ(cache.size(), 1U);
}

/// 没有深度图的帧返回空，并缓存这个否定结果（不会反复重算）。
TEST(PlaneCache, CachesTheAbsenceOfDepth) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  map::KeyFrame frame = makeFrame(2, camera, cv::Mat());

  mapping::PlaneCache cache;
  EXPECT_FALSE(cache.lookup(frame).has_value());
  EXPECT_FALSE(cache.lookup(frame).has_value());
  EXPECT_EQ(cache.size(), 1U);
}

/// clear() 之后条目归零，下一次查询重新计算（深度图被改写时必须这样）。
TEST(PlaneCache, ClearDropsEveryEntry) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  map::KeyFrame frame = makeFrame(3, camera, frontalDepth());

  mapping::PlaneCache cache;
  ASSERT_TRUE(cache.lookup(frame).has_value());
  ASSERT_EQ(cache.size(), 1U);
  cache.clear();
  EXPECT_EQ(cache.size(), 0U);
  EXPECT_TRUE(cache.lookup(frame).has_value()) << "清空后应当重新计算而不是记住旧值";
}

}  // namespace sfc_slam::test
