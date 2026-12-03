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
#include "mapping/global_ba.h"
#include "optimization/g2o_optimizer.h"
#include "mapping/local_ba.h"
#include "mapping/local_culling.h"
#include "mapping/local_fuse.h"
#include "mapping/local_mapper.h"
#include "mapping/loop_closure.h"
#include "optimization/pose_graph.h"
#include "optimization/optimizer.h"
#include "system/system.h"
#include "system/stage_timings.h"
#include "system/trajectory_correction.h"
#include "system/system_impl.h"
#include "utils/se3.h"

namespace sfc_slam::system {

namespace {
/// 闭环边在单位信息矩阵上的权重：闭环是独立测量，比递推的里程计边更可信。
constexpr double kLoopEdgeWeight = 4.0;

/// 闭环边的旋转权重：闭环 PnP 的转角噪声实测 0.3–2.5°，比它要修的漂移还大，
/// 所以只信它的平移、对旋转给一个明显更低的权重。
constexpr double kLoopEdgeRotationWeight = 0.4;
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
  // 线段通道：把本帧图像线段按本帧位姿与深度反投影成世界系三维线段，随关键帧
  // 一起存下来，供后续帧做「线方向约束」。端点缺深度的线段整条丢弃（不在线上
  // 插值找深度——那等于凭空造测量，见 features/world_line.h 的说明）。
  // 通道关闭时 currentLines 恒为空，这里是一次对空 vector 的拷贝。
  if (lineExtractor != nullptr) {
    created->setWorldLines(
        features::liftLinesToWorld(currentLines.segments, frame.depthMeters, *camera, pose));
  }
  // 逐帧误差分析要靠这条日志把「哪些轨迹行是关键帧」对上；237 行 / 2940 帧，代价可忽略。
  spdlog::info("System: 新增关键帧 {} @ {:.3f} 秒（地图共 {} 帧）", created->id(), frame.timestamp,
               map.keyFrames().size());
  // 稠密重建只吃关键帧：这里只做两次深拷贝入队，采样与体素融合都在后台线程。
  submitDenseKeyFrame(*created, frame);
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

  if (configs.localBaEnabled && !triangulated.created.empty()) {
    if (asyncBa != nullptr) {
      // 先把上一轮算完的解写回，再装配这一轮的快照：否则快照会踩着未写回的地图，
      // 而 applyLocalBaSolution 会把它当「已过期」整份丢掉。
      const mapping::LocalBaApplyReport applied = asyncBa->applyReady();
      if (applied.accepted) {
        // 写回改了窗口内的位姿，稠密点云必须按新位姿重放，否则点云与新视锥错位。
        refreshDensePoses(applied.summary.window);
      }
      const mapping::LocalBaSnapshotOutcome captured =
          mapping::captureLocalBaSnapshot(map, keyFrame, configs.localBa, &planeCache);
      if (const auto* error = std::get_if<optimization::OptimizationError>(&captured)) {
        spdlog::warn("System: 关键帧 {} 的局部优化未提交（连续帧），保留三角化结果：{}",
                     keyFrame.id(), error->describe());
      } else {
        const ScopedStageTimer stage(timings.baMillis);
        if (!asyncBa->submit(
                mapping::LocalBaSnapshot(std::get<mapping::LocalBaSnapshot>(captured)),
                keyFrame.id())) {
          spdlog::warn("System: 关键帧 {} 的局部优化未能入队（后台已停止）", keyFrame.id());
        }
      }
    } else {
      const mapping::LocalBaOutcome adjusted = [&] {
        const ScopedStageTimer stage(timings.baMillis);
        return mapping::adjustLocalMap(map, keyFrame, *optimizer, configs.localBa, &planeCache);
      }();
      if (const auto* error = std::get_if<optimization::OptimizationError>(&adjusted)) {
        spdlog::warn("System: 关键帧 {} 的局部优化失败，保留三角化结果：{}", keyFrame.id(),
                     error->describe());
      } else {
        refreshDensePoses(std::get<mapping::LocalBaSummary>(adjusted).window);
      }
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
  if (denseMap != nullptr && !summary.removedKeyFrameIds.empty()) {
    // 被摘掉的关键帧，其贡献已经融进体素、减不掉，只能整份重算。
    pruneDenseKeyFrames();
  }
  runLoopClosure(keyFrame);
  spdlog::debug("System: 关键帧 {} 局部建图完成，融合 {} 观测，新增点 {}（深度直建 {}，"
                "补挂 {} 条 / {} 点），"
                "摘点 {}，摘帧 {}，本帧观测 {}，共视邻居 {}",
                keyFrame.id(), fused.addedObservations, triangulated.created.size(),
                triangulated.createdFromDepth, triangulated.depthPartnerObservations,
                triangulated.depthPointsWithPartner, summary.removedMapPointIds.size(),
                summary.removedKeyFrameIds.size(), keyFrame.observationCount(),
                map.bestCovisibilityKeyFrames(&keyFrame, 8).size());
}


void System::Impl::runLoopClosure(map::KeyFrame& keyFrame) {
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

  // 诊断用：把闭环量测与里程计量测摆在一起看。两者都相对同一对关键帧，
  // 差值就是「闭环认为漂了多少、里程计认为漂了多少」，是判断误闭环的唯一直接证据。
  {
    const utils::Mat4 odometryRelative = utils::se3Relative(
        poses[candidatePosition->second], poses[currentPosition->second]);
    const double loopYaw = std::acos(std::clamp(
        0.5 * (constraint->candidateToCurrent.block<3, 3>(0, 0).trace() - 1.0), -1.0, 1.0));
    const double odometryYaw = std::acos(std::clamp(
        0.5 * (odometryRelative.block<3, 3>(0, 0).trace() - 1.0), -1.0, 1.0));
    spdlog::debug("LoopCheck: 闭环 {} -> {} 内点 {}，PnP 位移 {:.3f} m / 转角 {:.2f}°，"
                  "里程计位移 {:.3f} m / 转角 {:.2f}°，漂移 {:.3f} m",
                  constraint->candidateId, constraint->currentId, constraint->inliers,
                  constraint->candidateToCurrent.block<3, 1>(0, 3).norm(), loopYaw * 57.29578,
                  odometryRelative.block<3, 1>(0, 3).norm(), odometryYaw * 57.29578,
                  constraint->driftMeters);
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
                                              constraint->candidateToCurrent, kLoopEdgeWeight,
                                              kLoopEdgeRotationWeight});

  const optimization::PoseGraphOutcome outcome =
      optimization::optimizePoseGraph(poses, edges, 0, configs.poseGraph);
  if (const auto* error = std::get_if<optimization::OptimizationError>(&outcome)) {
    spdlog::warn("System: 位姿图求解失败，保留原地图：{}", error->describe());
    return;
  }
  const optimization::PoseGraphResult& solved = std::get<optimization::PoseGraphResult>(outcome);
  const mapping::LoopCorrectionSummary correction =
      mapping::applyLoopCorrection(map, ids, solved.poses);
  // 位姿图把整段地图刚性搬过一遍：稠密点云必须按新位姿重放，否则画面里点云与
  // 当前视锥会整体错位（D5 §5.2 缺口②）。
  {
    std::vector<map::KeyFrame*> moved;
    moved.reserve(ids.size());
    for (const std::uint64_t id : ids) {
      map::KeyFrame* frame = map.keyFrame(id);
      if (frame != nullptr) {
        moved.push_back(frame);
      }
    }
    refreshDensePoses(moved);
  }
  spdlog::info("System: 闭环 {} -> {} 已回写，移动 {} 关键帧 / {} 地图点，最大修正 {:.3f} m "
               "({:.2f}°)，chi2 {:.2f} -> {:.2f}",
               constraint->candidateId, constraint->currentId, correction.movedKeyFrames,
               correction.movedMapPoints, correction.maxTranslationShift,
               correction.maxRotationShiftRadians * 180.0 / 3.141592653589793, solved.initialChi2,
               solved.finalChi2);

  // 闭环回写只做「刚性搬迁」：每个点按它最早观测者的修正量整体挪过去，几何关系
  // 一点没重新拟合，所以残差会短暂变大（点坐标与观测不再一致）。紧接着在两端各
  // 跑一次局部 BA，让点位置重新落到观测上——这是计划里「闭环后先局部闭环 BA」
  // 的另一半，缺了它闭环等于把误差从位姿搬进点里。
  refineLoopWindows(keyFrame, constraint->candidateId);
}

void System::Impl::refineLoopWindows(map::KeyFrame& keyFrame, std::uint64_t candidateId) {
  for (map::KeyFrame* target : {&keyFrame, map.keyFrame(candidateId)}) {
    if (target == nullptr || target->isBad()) {
      continue;
    }
    const mapping::LocalBaOutcome refined =
        mapping::adjustLocalMap(map, *target, *optimizer, configs.localBa, &planeCache);
    if (const auto* error = std::get_if<optimization::OptimizationError>(&refined)) {
      spdlog::warn("System: 闭环窗口 {} 的局部 BA 跳过：{}", target->id(), error->message);
      continue;
    }
    const mapping::LocalBaSummary& summary = std::get<mapping::LocalBaSummary>(refined);
    refreshDensePoses(summary.window);
    spdlog::info("System: 闭环窗口 {} 局部 BA 完成，{} 帧 / {} 点 / {} 观测，chi2 {:.2f} -> {:.2f}",
                 target->id(), summary.window.size(), summary.windowPoints.size(),
                 summary.observationCount, summary.initialChi2, summary.finalChi2);
  }
}

void System::Impl::runGlobalBundleAdjustment() {
  if (!configs.globalBaEnabled) {
    spdlog::info("GlobalBA: 已按配置关闭，轨迹保持精化前的状态");
    return;
  }
  if (camera == nullptr || optimizer == nullptr) {
    spdlog::info("GlobalBA: 缺少相机模型或优化后端，跳过");
    return;
  }
  // 用 globalBa.solver 单独构造求解器：全局 BA 的迭代次数、收敛阈值与鲁棒核阈值
  // 都和逐帧跟踪那套不是一回事（见 fillGlobalBaConfigs），共用同一个实例会让
  // 这些参数变成死配置。
  const optimization::G2oOptimizer solver(configs.globalBa.solver);
  const mapping::GlobalBaOutcome outcome =
      mapping::refineGlobally(map, *camera, solver, configs.globalBa);
  if (const auto* error = std::get_if<optimization::OptimizationError>(&outcome)) {
    spdlog::warn("GlobalBA: 跳过（{}）：{}", error->describe(), error->message);
    return;
  }
  const mapping::GlobalBaReport& report = std::get<mapping::GlobalBaReport>(outcome);
  if (!report.applied) {
    spdlog::info("GlobalBA: {}", report.message);
    return;
  }
  // 轨迹是逐帧的、修正量是关键帧级的，必须插值后再施加（理由见 trajectory_correction.h）。
  applyKeyFrameCorrections(report.corrections, trajectory);
  spdlog::info(
      "GlobalBA: 已精化 {} 帧 / {} 点 / {} 条观测，迭代 {} 次，chi2 {:.3f} -> {:.3f}；"
      "关键帧位移均值 {:.4f} m、最大 {:.4f} m，轨迹 {} 行已按插值修正",
      report.frames, report.points, report.observations, report.iterations, report.initialChi2,
      report.finalChi2, report.meanFrameShiftMeters, report.maxFrameShiftMeters, trajectory.size());

  // 残差审计：全局 BA 的卡方除以观测数长期停在 500 附近（≈22 px/条），与 4 px 的
  // 内点阈值差一个量级，说明观测表里混着错配。把分布摊开，才能判断下一步该修
  // 「匹配」还是「深度/地图点」。
  const mapping::ResidualSummary& before = report.before;
  const mapping::ResidualSummary& after = report.after;
  spdlog::info(
      "GlobalBA 残差审计: 优化前 RMS {:.2f} px（中位 {:.2f}，p90 {:.2f}，最大 {:.2f}）"
      "→ 优化后 RMS {:.2f} px（中位 {:.2f}，p90 {:.2f}，最大 {:.2f}）",
      before.rmsPixels, before.medianPixels, before.p90Pixels, before.maxPixels, after.rmsPixels,
      after.medianPixels, after.p90Pixels, after.maxPixels);
  spdlog::info(
      "GlobalBA 残差分档: ≤2px {} / ≤4px {} / ≤8px {} / >8px {}（共 {} 条）；"
      "有深度 {} 条，深度残差 RMS {:.3f} m（中位 {:.3f}，最大 {:.3f}）",
      after.withinTwoPixels, after.withinFourPixels, after.withinEightPixels,
      after.beyondOutlierPixels, after.count, after.depthCount, after.depthRmsMeters,
      after.depthMedianMeters, after.depthMaxMeters);
  spdlog::info(
      "GlobalBA 深度分档: ≤2cm {} / ≤5cm {} / ≤10cm {} / ≤50cm {} / >50cm {}（σ 假定 5 mm）",
      after.depthWithinTwoCm, after.depthWithinFiveCm, after.depthWithinTenCm,
      after.depthWithinFiftyCm, after.depthBeyondFiftyCm);
  std::size_t framesOverFour = 0;
  std::size_t framesOverEight = 0;
  for (const mapping::FrameResidual& row : report.worstFrames) {
    if (row.rmsPixels > 4.0) {
      ++framesOverFour;
    }
    if (row.rmsPixels > 8.0) {
      ++framesOverEight;
    }
  }
  spdlog::info("GlobalBA 残差分帧: {} 帧里 RMS>4px 的 {} 帧、>8px 的 {} 帧；最差的 6 帧如下",
               report.worstFrames.size(), framesOverFour, framesOverEight);
  const std::size_t listed = std::min<std::size_t>(6, report.worstFrames.size());
  for (std::size_t index = 0; index < listed; ++index) {
    const mapping::FrameResidual& row = report.worstFrames[index];
    spdlog::info("GlobalBA 最差帧[{}]: 关键帧 {} 时间戳 {:.3f} 观测 {} 条，RMS {:.2f} px，最大 {:.2f} px，深度 RMS {:.3f} m",
                 index, row.keyFrameId, row.timestamp, row.observations, row.rmsPixels,
                 row.maxPixels, row.depthRmsMeters);
  }
}

}  // namespace sfc_slam::system
