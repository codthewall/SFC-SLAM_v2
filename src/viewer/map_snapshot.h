#pragma once

/**
 * @file map_snapshot.h
 * @brief 3D 面板要画的东西：地图点云、关键帧位姿、轨迹、当前帧位姿。
 *
 * ## 为什么点云与关键帧用 shared_ptr 包住
 * 地图点一万到十万量级，每帧整份复制（12 B × 4 万 = 480 KB）在 19 fps 下就是
 * 9 MB/s 的无意义 memcpy。而地图**只在插帧/三角化时**才变，所以：
 * - 点云与关键帧数组随地图版本重建，重建后所有帧共享同一份（只增不改）；
 * - 轨迹每帧都会长一格，但它最多 633 条（TUM fr1_desk2 的量级），直接复制。
 *
 * ## 为什么快照是不可变的
 * worker 线程写入、UI 线程读取，中间没有任何锁——靠的是「发布即冻结」：
 * 每次变化都 `make_shared` 出一个新对象，旧对象被引用到的地方继续读旧版本。
 */

#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include <Eigen/Core>

#include "system/system_dense_map.h"
#include "utils/se3.h"

namespace sfc_slam::viewer {

struct MapSnapshot {
  /// 稠密场景点云：直接转发核心库 `System::denseMap()` 的冻结快照。
  ///
  /// 为什么不再由 viewer 自己攒：稠密重建要「关键帧 + 位姿 + 深度 + 内外参 + 位姿
  /// 修正事件」五样同时在手，viewer 只有前四样（拿不到位姿修正事件），BA 之后点云
  /// 与视锥必然错位。这里只持有 `shared_ptr`，一份都不复制。
  std::shared_ptr<const system::DenseMapSnapshot> dense;
  /// 世界坐标下的地图点位置（只增不改，随地图版本重建）。
  std::shared_ptr<const std::vector<Eigen::Vector3f>> mapPoints;
  /// 世界到相机的关键帧位姿（同 mapPoints，随地图版本重建）。
  std::shared_ptr<const std::vector<utils::Mat4>> keyFramePoses;
  /// 每个地图点的颜色（0–1 的线性 RGB），与 mapPoints 同序；为空表示没采到颜色。
  std::shared_ptr<const std::vector<Eigen::Vector3f>> mapPointColors;
  /// 已走过的相机中心轨迹，每帧追加一格。
  std::vector<Eigen::Vector3f> trajectory;
  /// 当前帧位姿；丢失/未初始化时为空，画布据此决定要不要画视锥。
  std::optional<utils::Mat4> currentPose;
  /// 最近一次生效的地图版本号，仅用于判断「这一帧地图有没有变」。
  std::uint64_t mapRevision = 0;

  [[nodiscard]] bool hasMap() const {
    return mapPoints != nullptr && !mapPoints->empty();
  }
};

}  // namespace sfc_slam::viewer
