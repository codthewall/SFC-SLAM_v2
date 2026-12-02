#pragma once

/**
 * @file test_intrinsics_fixture.h
 * @brief 焦距估计测试用的合成标定场景。
 *
 * ## 为什么要「两个内参」
 *
 * 焦距估计要回答的问题是「观测像素暗示的焦距，与建地图时用的焦距差多少」。
 * 这必须用两套内参才构造得出来：一套建地图（标定值），一套把三维点投成观测
 * 像素（真值）。用同一套内参只能测出「残差为零时估计器不乱动」，测不到
 * 「残差非零时估计器朝正确方向走」。
 *
 * ## 点位为什么散在多个深度上
 *
 * 焦距只以 `f·X/Z` 的形式出现在像素里：所有点同深度时「f 与 1/Z」可以互相
 * 抵消，正规方程在这个方向上是奇异的。点位按多档深度铺开保证焦距可观测。
 *
 * ## 为什么 rig 里存指针到调用方的地图
 *
 * `map::Map` 明确禁止复制与移动（地图对象是所有权中心）。fixture 只把相机
 * 和场景点带出来，地图由调用方持有并把引用传回去。
 */

#include <memory>
#include <vector>

#include <Eigen/Core>

#include "camera/camera.h"
#include "camera/pinhole_rgbd_camera.h"
#include "features/feature_extractor.h"
#include "map/map.h"
#include "utils/se3.h"

namespace sfc_slam::test {

/// 构造一组内参（主点固定 319.5/239.5，与 TUM 640×480 一致）。
inline camera::CameraIntrinsics intrinsicsFor(double focal) {
  camera::CameraIntrinsics intrinsics;
  intrinsics.fx = focal;
  intrinsics.fy = focal;
  intrinsics.cx = 319.5;
  intrinsics.cy = 239.5;
  intrinsics.width = 640;
  intrinsics.height = 480;
  return intrinsics;
}

/// 一个世界点，以及它在标定相机下的特征像素。
struct CalibratedPoint {
  Eigen::Vector3d world = Eigen::Vector3d::Zero();
  Eigen::Vector2d calibratedPixel = Eigen::Vector2d::Zero();
  Eigen::Vector2d observedPixel = Eigen::Vector2d::Zero();
};

/**
 * @brief 按多档深度铺一批世界点，并分别算出两套内参下的像素。
 *
 * @param calibratedCamera 建地图用的相机。
 * @param observedCamera 生成观测像素用的相机（焦距不同即模拟标定偏差）。
 * @param count 期望点数；实际可能略少（投影失败的丢弃）。
 * @return 每个点的世界坐标与两套像素。
 *
 * 点位取「前方 1.5–4.0 m × 横向 ±1.1 m × 纵向 ±0.8 m」的规则网格，
 * 保证焦距可观测（多档深度）且有均匀的像素分布（不集中在中心）。
 */
inline std::vector<CalibratedPoint> makeCalibratedPoints(const camera::Camera& calibratedCamera,
                                                         const camera::Camera& observedCamera,
                                                         std::size_t count) {
  std::vector<CalibratedPoint> points;
  points.reserve(count);
  const utils::Mat4 identity = utils::identityTransform();
  const camera::CameraIntrinsics& intrinsics = calibratedCamera.intrinsics();
  constexpr int kColumns = 10;
  constexpr int kRows = 8;
  constexpr int kDepthLayers = 3;
  const double depthLayers[kDepthLayers] = {1.5, 2.5, 4.0};

  for (int layer = 0; layer < kDepthLayers && points.size() < count; ++layer) {
    const double z = depthLayers[layer];
    for (int row = 0; row < kRows && points.size() < count; ++row) {
      for (int column = 0; column < kColumns && points.size() < count; ++column) {
        const double x = (static_cast<double>(column) / (kColumns - 1) - 0.5) * 2.2 * (z / 2.5);
        const double y = (static_cast<double>(row) / (kRows - 1) - 0.5) * 1.6 * (z / 2.5);
        const Eigen::Vector3d world(x, y, z);
        const std::optional<camera::Pixel> calibrated =
            calibratedCamera.project(world);
        if (!calibrated.has_value() || !calibratedCamera.isInsideImage(*calibrated)) {
          continue;
        }
        const std::optional<camera::Pixel> observed = observedCamera.project(world);
        if (!observed.has_value() || !observedCamera.isInsideImage(*observed)) {
          continue;
        }
        // 观测像素必须落进同一张图里，否则记录下来的不是「同一幅图上的不同位置」。
        if (calibrated->x() < 12.0 || calibrated->y() < 12.0 ||
            calibrated->x() > intrinsics.width - 12.0 ||
            calibrated->y() > intrinsics.height - 12.0) {
          continue;
        }
        CalibratedPoint point;
        point.world = world;
        point.calibratedPixel = *calibrated;
        point.observedPixel = *observed;
        points.push_back(point);
      }
    }
  }
  (void)identity;
  return points;
}

}  // namespace sfc_slam::test
