/**
 * @file system_mapping.cpp
 * @brief 关键帧级建图：插入关键帧后跑一次「融合 → 三角化 → 局部 BA → 剔除」。
 *
 * ## 为什么融合必须排第一
 * 新关键帧刚进来时它对地图的观测还是空的，而它看到的点绝大多数已经存在于邻居
 * 关键帧上。不先把这些点挂上来，三角化会因为这些特征在伙伴帧里「已被占用」而
 * 全部跳过，新帧就是一张空图——一旦它成为参考帧，下一帧必然跟丢。
 *
 * ## 为什么是「三角化 → 局部 BA → 剔除」这个顺序
 * 新关键帧刚插进来时它对地图的贡献还是空的，先三角化才有优化对象；BA 之后点位
 * 与位姿一致，剔除依据的观测计数才有意义。任何一步提前都会让后一步基于过时数据
 * 判定——症状是精度悄悄变差，不会崩溃，所以顺序本身需要在集成测试里钉住。
 *
 * ## 为什么优化失败不回滚三角化
 * 新增点已经进入地图且观测自洽；丢掉它们只会在下一帧重复三角化同一批特征，
 * 反而更慢。优化失败按「本轮没优化」处理，保留几何结果并告警。
 */

#include <spdlog/spdlog.h>

#include <variant>
#include <vector>

#include "map/key_frame.h"
#include "map/map.h"
#include "mapping/local_ba.h"
#include "mapping/local_culling.h"
#include "mapping/local_fuse.h"
#include "mapping/local_mapper.h"
#include "optimization/optimizer.h"
#include "system/system.h"
#include "system/stage_timings.h"
#include "system/system_impl.h"
#include "utils/se3.h"

namespace sfc_slam::system {

bool System::Impl::insertKeyFrame(const io::Frame& frame, const features::Features& features,
                                  const utils::Mat4& pose) {
  // 先留存旧的参考帧：融合要靠它拿候选点（新帧此刻在共视图里还是孤点），
  // 而 `currentKeyFrame` 马上就被覆盖了。
  const map::KeyFrame* previousReference = currentKeyFrame;
  map::KeyFrame* created =
      map.addKeyFrame(frame.timestamp, pose, features, frame.depthMeters, camera.get());
  if (created == nullptr) {
    spdlog::warn("System: 时间戳 {:.3f} 的关键帧创建失败", frame.timestamp);
    return false;
  }
  currentKeyFrame = created;
  framesSinceLastKeyFrame = 0;
  runLocalMapping(*created, previousReference);
  return true;
}

void System::Impl::runLocalMapping(map::KeyFrame& keyFrame, const map::KeyFrame* seedFrame) {
  // 顺序：融合 → 三角化 → 局部 BA → 剔除，四步都不能换（理由见文件头）。
  ++timings.keyFrames;
  const mapping::LocalFuseSummary fused = [&] {
    const ScopedStageTimer stage(timings.fuseMillis);
    return mapping::fuseNewKeyFrame(map, keyFrame, seedFrame, configs.localFuse);
  }();

  const mapping::TriangulationSummary triangulated = [&] {
    const ScopedStageTimer stage(timings.triangulateMillis);
    return localMapper.triangulateNewPoints(map, keyFrame);
  }();

  if (!triangulated.created.empty()) {
    const mapping::LocalBaOutcome adjusted = [&] {
      const ScopedStageTimer stage(timings.baMillis);
      return mapping::adjustLocalMap(map, keyFrame, *optimizer, configs.localBa);
    }();
    if (const auto* error = std::get_if<optimization::OptimizationError>(&adjusted)) {
      spdlog::warn("System: 关键帧 {} 的局部优化失败，保留三角化结果：{}", keyFrame.id(),
                   error->describe());
    }
  }

  const mapping::CullingOutcome culled = [&] {
    const ScopedStageTimer stage(timings.cullMillis);
    return mapping::cullLocalMap(map, keyFrame, configs.culling);
  }();
  if (const auto* error = std::get_if<mapping::CullingError>(&culled)) {
    spdlog::warn("System: 关键帧 {} 的剔除失败：{}", keyFrame.id(), error->describe());
    return;
  }
  const mapping::CullingSummary& summary = std::get<mapping::CullingSummary>(culled);
  spdlog::debug("System: 关键帧 {} 局部建图完成，融合 {} 观测，新增点 {}（深度直建 {}），"
                "摘点 {}，摘帧 {}",
                keyFrame.id(), fused.addedObservations, triangulated.created.size(),
                triangulated.createdFromDepth, summary.removedMapPointIds.size(),
                summary.removedKeyFrameIds.size());
}

}  // namespace sfc_slam::system
