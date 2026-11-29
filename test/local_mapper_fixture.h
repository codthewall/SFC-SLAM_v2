/**
 * @file local_mapper_fixture.h
 * @brief `test_local_mapper*.cpp` 共用的标准场景、参数与「场景 + 地图 + 句柄」宿主。
 *
 * ## 为什么阈值同样是 1e-6
 * 场景里的深度是解析算出来的、像素是真值点的精确投影，三角化解必然回到原点。
 * 一旦有人把种子点写成 `Rᵀ X_c` 或把配对帧的位姿用反，误差就是米级。
 * 这个阈值测的不是精度，而是方向对不对。
 *
 * ## 为什么断言「每个候选都成功」而不是「成功率够高」
 * 合成数据没有噪声，任何偶发的失败都意味着实现里有隐藏的顺序依赖或者
 * 阈值写得不对。用等号钉死，第一次跑就能把这些暴露出来。
 */

#pragma once

#include <gtest/gtest.h>

#include <cstddef>

#include <Eigen/Core>

#include "camera/camera.h"
#include "mapping/local_mapper.h"
#include "mapping_fixture.h"
#include "map/map.h"
#include "synthetic_geometry.h"

namespace sfc_slam::test {

/// 无噪声合成数据上的位置还原误差上限（米）。
inline constexpr double kPositionToleranceMeters = 1e-6;
/// 参考帧与当前帧的基线：0.3 米配合 1.5~4.0 米深度给出 4°~11° 视差。
inline constexpr double kBaselineMeters = 0.3;
/// 场景请求的点数。
inline constexpr int kScenePointCount = 80;
/// 两帧共享观测（即「已建点」）的点数。
inline constexpr std::size_t kMappedPointCount = 20;
/// 场景至少要造出这么多点，否则断言失去意义。
inline constexpr std::size_t kMinimumScenePoints = 40;

/**
 * @brief 一套标准局部建图场景：参考帧在原点，当前帧沿 +x 平移 0.3 米。
 *
 * 当前帧扮演「新插入的关键帧」，参考帧是它唯一的共视邻居——这正是
 * `TrackingSession` 判定插入关键帧之后立刻要跑的那一步。
 *
 * 注意：场景（含深度图）必须先在这里改好，再拿去 `buildMappingMap`。
 * 关键帧构造时会拷走深度图，改完场景再建帧是两套数据，测试就测不到了。
 */
struct LocalMappingRig {
  camera::PinholeRgbdCamera camera = makeCamera();
  utils::Mat4 referencePose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  utils::Mat4 currentPose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(kBaselineMeters, 0.0, 0.0));
  MappingScene scene = makeMappingScene(camera, referencePose, currentPose, kScenePointCount);
};

/**
 * @brief 只走「两视角三角化」路径的配置。
 *
 * 局部建图的用例大多在验三角化这条路径的阈值与失败计数；合成场景自带精确深度，
 * 不关掉深度直建的话，候选在进三角化之前就被建成点了，这些断言就测不到东西。
 */
inline mapping::LocalMapperConfig triangulationOnlyConfig() {
  mapping::LocalMapperConfig config;
  config.useMeasuredDepth = false;
  return config;
}

/**
 * @brief 场景 + 地图 + 两个关键帧句柄。
 *
 * `map::Map` 禁止复制与移动，所以地图必须由这个宿主原地持有；
 * 成员声明顺序保证 `map` 先于 `handle` 构造。
 */
struct LocalMappingHarness {
  LocalMappingRig rig;
  map::Map map;
  MappingMapRig handle;

  explicit LocalMappingHarness(std::size_t mappedPointCount = kMappedPointCount)
      : handle(buildMappingMap(map, rig.scene, rig.camera, mappedPointCount)) {}

  /// 场景必须真的造出足够的点，否则后面的等号断言都在测空气。
  void requireUsableScene() const {
    ASSERT_GE(rig.scene.points.size(), kMinimumScenePoints)
        << "合成场景只造出 " << rig.scene.points.size() << " 个点，检查投影剔除条件是否过严";
    ASSERT_GT(rig.scene.points.size(), kMappedPointCount) << "已建点数不能吃掉整个场景";
    ASSERT_NE(handle.current, nullptr);
    ASSERT_NE(handle.reference, nullptr);
  }

  /// 对新关键帧跑一次三角化。非 const：三角化会往地图里写点。
  mapping::TriangulationSummary triangulate(const mapping::LocalMapper& mapper) {
    return mapper.triangulateNewPoints(map, *handle.current);
  }
};

}  // namespace sfc_slam::test
