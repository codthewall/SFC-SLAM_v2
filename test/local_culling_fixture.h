#pragma once

/**
 * @file local_culling_fixture.h
 * @brief 剔除测试用的地图搭建工具。
 *
 * 剔除关心的是「谁观测了谁」，与几何无关，所以直接复用 local_ba_fixture.h 的时间轴场景
 * （保证每个点落在每帧画面内、像素互不重叠、特征下标与点下标一一对应），
 * 再按测试给的观测计划逐条 addObservation。这样每个用例只需描述观测矩阵，不必重造几何。
 *
 * 注意：eraseKeyFrame / eraseMapPoint 之后对象立即析构，本文件返回的指针只在剔除前有效。
 * 需要跨剔除比对时一律用编号。
 */

#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include <Eigen/Core>

#include "local_ba_fixture.h"
#include "map/key_frame.h"
#include "map/map.h"
#include "map/map_point.h"
#include "mapping/local_culling.h"

namespace sfc_slam {
namespace test {

/// 一张按观测计划搭好的图：帧与点都按创建顺序排列，下标与场景下标一致。
struct CullingHandles {
  std::vector<map::KeyFrame*> frames;
  std::vector<map::MapPoint*> points;
};

/**
 * @brief 按观测计划搭图。
 * @param map 目标地图。
 * @param rig 时间轴场景（提供位姿、特征、点真值）。
 * @param observations observations[帧下标] = 该帧观测到的点下标集合。
 * @return 帧与点的可写指针，下标与场景下标一致。
 *
 * 点全部创建（即使无人观测），这样 point 下标与 rig.points 下标始终对齐，
 * 测试就可以直接说「第 3 个点被摘了」而不用反查编号。
 */
inline CullingHandles buildCullingMap(map::Map& map, const TimelineRig& rig,
                                     const std::vector<std::vector<std::size_t>>& observations) {
  CullingHandles handles;
  for (std::size_t frame = 0; frame < rig.truthPoses.size(); ++frame) {
    handles.frames.push_back(
        map.addKeyFrame(0.1 * static_cast<double>(frame) + 0.1, rig.truthPoses[frame],
                        rig.frameFeatures[frame], cv::Mat(), &rig.camera));
  }
  for (const Eigen::Vector3d& point : rig.points) {
    handles.points.push_back(map.addMapPoint(point));
  }
  for (std::size_t frame = 0; frame < observations.size() && frame < handles.frames.size(); ++frame) {
    for (const std::size_t pointIndex : observations[frame]) {
      if (pointIndex >= handles.points.size()) {
        continue;
      }
      map.addObservation(handles.frames[frame], handles.points[pointIndex], pointIndex);
    }
  }
  return handles;
}

/**
 * @brief 每个帧都观测每个点的观测计划（全连通，便于构造冗余帧）。
 * @param frameCount 帧数。
 * @param pointCount 点数。
 * @return observations 矩阵。
 */
inline std::vector<std::vector<std::size_t>> fullyObservedPlan(std::size_t frameCount, std::size_t pointCount) {
  std::vector<std::size_t> everyPoint;
  everyPoint.reserve(pointCount);
  for (std::size_t index = 0; index < pointCount; ++index) {
    everyPoint.push_back(index);
  }
  return std::vector<std::vector<std::size_t>>(frameCount, everyPoint);
}

/**
 * @brief 某个点被多少个未判坏的关键帧观测。
 * @param mapPoint 待查的地图点。
 * @return 观测者数量（已排除坏帧）。
 */
inline std::size_t liveObserverCount(const map::MapPoint& mapPoint) {
  std::size_t count = 0;
  for (const map::KeyFrame* observer : mapPoint.observingKeyFrames()) {
    if (observer != nullptr && !observer->isBad()) {
      ++count;
    }
  }
  return count;
}

/**
 * @brief 两个关键帧共享多少个地图点（用于校验共视图权重）。
 * @param first 第一个关键帧。
 * @param second 第二个关键帧。
 * @return 共享点数。
 */
inline std::size_t sharedPointCount(const map::KeyFrame& first, const map::KeyFrame& second) {
  std::size_t count = 0;
  for (const map::MapPoint* mapPoint : first.observedMapPoints()) {
    if (mapPoint != nullptr && second.observes(mapPoint)) {
      ++count;
    }
  }
  return count;
}

/// 取地图里所有关键帧编号，按升序。
inline std::vector<std::uint64_t> keyFrameIds(const map::Map& map) {
  std::vector<std::uint64_t> ids;
  for (const map::KeyFrame* keyFrame : map.keyFrames()) {
    ids.push_back(keyFrame->id());
  }
  return ids;
}

/// 取地图里所有地图点编号，按升序。
inline std::vector<std::uint64_t> mapPointIds(const map::Map& map) {
  std::vector<std::uint64_t> ids;
  for (const map::MapPoint* mapPoint : map.mapPoints()) {
    ids.push_back(mapPoint->id());
  }
  return ids;
}

/// 剔除成功的统计，失败时返回 nullptr。
inline const mapping::CullingSummary* cullingSummaryOf(const mapping::CullingOutcome& outcome) {
  return std::get_if<mapping::CullingSummary>(&outcome);
}

/// 剔除失败的错误，成功时返回 nullptr。
inline const mapping::CullingError* cullingErrorOf(const mapping::CullingOutcome& outcome) {
  return std::get_if<mapping::CullingError>(&outcome);
}

// 上面两个助手返回的是指向 outcome 内部的指针，传临时对象必挂：临时在表达式结束时销毁，
// 断言随后读的是已释放内存（实测表现为 size() 随机为 0，或 reserve 抛 "vector too long"）。
// 删除右值重载，让「cullingSummaryOf(cullMapPoints(...))」在编译期就崩掉，逼调用方先绑变量。
inline const mapping::CullingSummary* cullingSummaryOf(mapping::CullingOutcome&& outcome) = delete;
inline const mapping::CullingError* cullingErrorOf(mapping::CullingOutcome&& outcome) = delete;

}  // namespace test
}  // namespace sfc_slam
