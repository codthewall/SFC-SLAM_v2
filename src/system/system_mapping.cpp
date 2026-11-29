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

#include <cstdint>
#include <optional>
#include <unordered_map>
#include <variant>
#include <vector>

#include "map/key_frame.h"
#include "map/map.h"
#include "mapping/local_ba.h"
#include "mapping/local_culling.h"
#include "mapping/local_fuse.h"
#include "mapping/local_mapper.h"
#include "mapping/loop_closure.h"
#include "optimization/pose_graph.h"
#include "optimization/optimizer.h"
#include "system/system.h"
#include "system/stage_timings.h"
#include "system/system_impl.h"
#include "utils/se3.h"

namespace sfc_slam::system {

namespace {
/// 闭环边在单位信息矩阵上的权重：闭环是独立测量，比递推的里程计边更可信。
constexpr double kLoopEdgeWeight = 4.0;
}  // namespace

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
  runLoopClosure(keyFrame);
  spdlog::debug("System: 关键帧 {} 局部建图完成，融合 {} 观测，新增点 {}（深度直建 {}），"
                "摘点 {}，摘帧 {}",
                keyFrame.id(), fused.addedObservations, triangulated.created.size(),
                triangulated.createdFromDepth, summary.removedMapPointIds.size(),
                summary.removedKeyFrameIds.size());
}


void System::Impl::runLoopClosure(const map::KeyFrame& keyFrame) {
  // 索引与检索分开：索引必须在每一帧关键帧上做，否则候选池永远是空的；
  // 检索与求解只在本帧真的认回旧地图时才跑。
  if (!configs.loopClosureEnabled) {
    return;
  }
  const ScopedStageTimer stage(timings.loopMillis);
  const std::optional<mapping::LoopConstraint> constraint = loopDetector.detect(map, keyFrame);
  if (!constraint.has_value()) {
    return;
  }

  const std::vector<const map::KeyFrame*> keyFrames = map.keyFrames();
  if (keyFrames.size() < 3) {
    return;
  }
  std::vector<std::uint64_t> ids;
  std::vector<utils::Mat4> poses;
  std::unordered_map<std::uint64_t, std::size_t> indexOfId;
  ids.reserve(keyFrames.size());
  poses.reserve(keyFrames.size());
  for (std::size_t index = 0; index < keyFrames.size(); ++index) {
    ids.push_back(keyFrames[index]->id());
    poses.push_back(keyFrames[index]->pose());
    indexOfId.emplace(keyFrames[index]->id(), index);
  }

  const auto candidatePosition = indexOfId.find(constraint->candidateId);
  const auto currentPosition = indexOfId.find(constraint->currentId);
  if (candidatePosition == indexOfId.end() || currentPosition == indexOfId.end()) {
    spdlog::warn("System: 闭环约束引用了已剔除的关键帧（{} -> {}），本轮放弃",
                 constraint->candidateId, constraint->currentId);
    return;
  }

  // 里程计边取当前估计的相对位姿，闭环边取 PnP 量测；闭环边权重更高。
  std::vector<optimization::PoseGraphEdge> edges;
  edges.reserve(poses.size());
  for (std::size_t index = 1; index < poses.size(); ++index) {
    edges.push_back(optimization::PoseGraphEdge{index - 1, index,
                                                utils::se3Relative(poses[index - 1], poses[index]),
                                                1.0});
  }
  edges.push_back(optimization::PoseGraphEdge{candidatePosition->second, currentPosition->second,
                                              constraint->candidateToCurrent, kLoopEdgeWeight});

  const optimization::PoseGraphOutcome outcome =
      optimization::optimizePoseGraph(poses, edges, 0, configs.poseGraph);
  if (const auto* error = std::get_if<optimization::OptimizationError>(&outcome)) {
    spdlog::warn("System: 位姿图求解失败，保留原地图：{}", error->describe());
    return;
  }
  const optimization::PoseGraphResult& solved = std::get<optimization::PoseGraphResult>(outcome);
  const mapping::LoopCorrectionSummary correction =
      mapping::applyLoopCorrection(map, ids, solved.poses);
  spdlog::info("System: 闭环 {} -> {} 已回写，移动 {} 关键帧 / {} 地图点，最大修正 {:.3f} m "
               "({:.2f}°)，chi2 {:.2f} -> {:.2f}",
               constraint->candidateId, constraint->currentId, correction.movedKeyFrames,
               correction.movedMapPoints, correction.maxTranslationShift,
               correction.maxRotationShiftRadians * 180.0 / 3.141592653589793, solved.initialChi2,
               solved.finalChi2);
}
}  // namespace sfc_slam::system
