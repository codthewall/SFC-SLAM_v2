#pragma once

/**
 * @file local_fuse.h
 * @brief 把已有关联到新关键帧（局部融合）。
 *
 * 为什么需要这一步：三角化只会给「从未建过点的特征」建点，而新关键帧刚插入时
 * 一个观测都没有——它看到的地图点全都已经存在于旧关键帧上，三角化会全部跳过
 * （伙伴帧的对应特征已被占用）。若不把已有的点挂到新帧上，新帧就是一张空图：
 * 一旦它成为跟踪的参考帧，下一帧必然找不到任何对应点，三帧后判丢失。
 *
 * 与三角化的分工：三角化回答「这个新特征对应的 3D 点在哪」，融合回答「这个已
 * 有的 3D 点在新帧的哪个特征上」。两件事都需要过投影与搜索，但前者要解几何、
 * 后者只需要投一下再取最近邻。
 *
 * 为什么按位置取最近邻而不是描述子比对：`MapPoint` 目前不存描述子（存了也会
 * 因为多次观测而有一簇），因此融合只能靠「投影像素附近有哪个尚未被占用的特征」。
 * 半径取小（默认 4 像素），代价是可能漏挂；漏挂只是让这个点少一个观测，而错挂
 * 会让地图点与错误像素绑定、后续 BA 把位置拉歪——所以宁可漏。
 */

#include <cstddef>
#include <string>

#include "camera/camera.h"
#include "map/key_frame.h"
#include "map/map.h"

namespace sfc_slam::mapping {

/// 局部融合参数。
struct LocalFuseConfig {
  /// 参与融合的共视邻居上限。
  std::size_t maxCovisibleKeyFrames = 10;
  /// 投影点到特征的最大像素距离；越小越保守。
  double searchRadiusPixels = 4.0;
  /// 投影深度下限，用于排除落在相机后方的点。
  double minDepthMeters = 0.1;
};

/// 一次融合的统计，供日志与测试断言。
struct LocalFuseSummary {
  /// 参与检查的地图点数量（已排除本帧已观测的点）。
  std::size_t examinedPoints = 0;
  /// 成功新增的观测数量。
  std::size_t addedObservations = 0;
  /// 因投影失败（落在相机后方或图像外）跳过的数量。
  std::size_t skippedProjection = 0;
  /// 因半径内没有空余特征跳过的数量。
  std::size_t skippedNoFeature = 0;
};

/**
 * @brief 把已有地图点关联到新关键帧。
 *
 * 只做「新增观测」：已经观测过的点、被标记为 bad 的点、以及已被占用（已有地图点）
 * 的特征全部跳过。调用方应在三角化之前调用——先融合能让三角化看到的伙伴帧占用
 * 掩码更完整，避免给同一个 3D 点重复建点。
 *
 * @param map 地图（观测的唯一写入口）。
 * @param keyFrame 刚插入的关键帧。
 * @param seedFrame 种子帧，通常是插入前的参考关键帧，可为空。
 * @param config 融合参数。
 * @return 本次融合的统计。相机缺失时返回全零统计。
 *
 * @note 为什么需要 `seedFrame`：候选点取自「共视邻居观测到的点」，而**刚插入的
 * 关键帧还没有任何观测，共视图里也没有任何边**——只靠共视邻居会拿到空集合，
 * 融合恒为 0。首版曾漏掉这一点，症状是新帧成为参考帧后下一帧 0 个 3D-2D 对应，
 * 三帧后判丢失。种子帧是「插入前的参考帧」，它观测的点正是新帧应该继承的那批。
 */
[[nodiscard]] LocalFuseSummary fuseNewKeyFrame(map::Map& map, const map::KeyFrame& keyFrame,
                                               const map::KeyFrame* seedFrame = nullptr,
                                               const LocalFuseConfig& config = {});

/**
 * @brief 校验融合参数。
 * @param config 待校验参数。
 * @return 合法时返回空串，否则返回中文原因。
 */
[[nodiscard]] std::string validateLocalFuseConfig(const LocalFuseConfig& config);

}  // namespace sfc_slam::mapping
