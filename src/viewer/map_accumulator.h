#pragma once

/**
 * @file map_accumulator.h
 * @brief 把逐帧的增量观测累积成一份可画的 3D 快照（含每个点的颜色）。
 *
 * 为什么累积在 viewer 侧而不是核心库里：观测层只报**增量**（`newMapPoints` /
 * `newKeyFrames`），因为它不想让 SLAM 线程每帧复制整张地图；而 3D 面板要的是
 * 全量。谁要全量谁自己攒——这条线让核心库不必为 UI 的需要付代价。
 *
 * 稠密点云例外：它需要「关键帧 + 位姿 + 深度 + 内外参 + 位姿修正事件」五样同时
 * 在手，viewer 拿不到位姿修正事件，所以稠密重建归核心库（`System::denseMap()`），
 * 本类只按引用透传那份冻结快照。
 *
 * 颜色同理：核心库的 `MapPoint` 不存颜色（存了要跟着地图一起复制、一起序列化），
 * 但「地图点长什么样」对调试很关键——纯色点云分不清墙和桌子。所以颜色在 viewer
 * 侧一次性采出并随点冻结：新点出现的那一帧，用当前位姿把它投到当前图像上取像素。
 * 这一步只需要内参和一张彩色图，都是现成的。
 *
 * 只在 worker 线程调用（`publishFrame` 里），因此内部无锁。
 */

#include <cstdint>
#include <memory>

#include <QImage>

#include "system/system_observation.h"
#include "viewer/map_snapshot.h"

namespace sfc_slam::viewer {

/**
 * @brief 采样一个地图点颜色所需的一切。
 *
 * 不传 `camera::Camera` 是为了不让 viewer 依赖像素模型的实现：这里只要
 * 「正视相机模型 + 四个内参」，一行投影就够，也没必要为此去 include 相机的虚接口。
 */
struct ColorSource {
  /// 当前帧彩色图；为空表示这一帧没有图，所有新点用兜底色。
  const QImage* image = nullptr;
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;

  [[nodiscard]] bool usable() const {
    return image != nullptr && !image->isNull() && fx > 0.0 && fy > 0.0;
  }
};

class MapAccumulator final {
 public:
  /// 打开新数据集/重建 System 时清空：旧地图的编号在新地图里不代表同一个点。
  void reset();

  /**
   * 吃一帧观测，返回当前应显示的快照（可能是上一份，若这一帧没有新东西）。
   *
   * @param observation 本帧观测（增量）。
   * @param colorSource 稀疏地图点取色用的当前彩色图与内参。
   * @param dense       核心库冻结的稠密快照；空表示这一帧还没建出稠密图。
   *                    这里只按引用计数透传，不复制顶点、也不做任何融合——
   *                    稠密重建归核心库（见 `system/system_dense_map.h`），
   *                    viewer 只负责画。
   */
  [[nodiscard]] std::shared_ptr<const MapSnapshot> ingest(
      const system::FrameObservation& observation, const ColorSource& colorSource,
      const std::shared_ptr<const system::DenseMapSnapshot>& dense);

 private:
  /// 把一个世界点投到当前图像上取颜色；投不进去时给一个中性色而不是纯白/纯黑。
  [[nodiscard]] Eigen::Vector3f sampleColor(const Eigen::Vector3f& positionWorld,
                                            const utils::Mat4& poseWorldToCamera,
                                            const ColorSource& colorSource) const;

  std::shared_ptr<const MapSnapshot> mCurrent;
  /// 上次重建点云时的地图版本号。
  std::uint64_t mMapRevision = 0;
  /// 上次追加轨迹时用过的帧号，避免同一帧被重复追加。
  std::size_t mLastFrameIndex = 0;
  bool mHasTrajectoryAnchor = false;
};

}  // namespace sfc_slam::viewer
