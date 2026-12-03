/**
 * @file system_frame.cpp
 * @brief 每帧都会走的那条流水线：打开帧源 → 首帧初始化 → 逐帧跟踪 → 判定插帧。
 *
 * 与 `system.cpp` 的分界是调用频率：这里的四个函数每处理一帧就被调用一次（或
 * 每帧都可能在判定里被调用），而构造/关闭一次运行只跑一次。与
 * `system_mapping.cpp` 的分界是时间尺度：那边只在插帧时才跑，几十帧一次。
 *
 * ## 为什么初始化与跟踪分成两个函数而不是一个带状态机的函数
 * 两者的前置条件完全不同：初始化要求「还没有参考关键帧」并且必须建立世界原点，
 * 失败只是「这一帧还不能开始」，会话状态不变；跟踪要求「已有参考关键帧」，失败
 * 会累加连续失败数并可能把会话推进到 LOST。合在一起就要在每个分支里重新判断
 * 「我现在是不是还没初始化」，而那个判断一旦写错，首帧失败会被记成跟踪丢失。
 */

#include <spdlog/spdlog.h>

#include <cstddef>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "camera/camera.h"
#include "io/frame.h"
#include "io/frame_source.h"
#include "io/prefetch_frame_source.h"
#include "io/pose_oracle.h"
#include "map/key_frame.h"
#include "map/map.h"
#include "mapping/depth_fold.h"
#include "system/system.h"
#include "system/stage_timings.h"
#include "system/system_impl.h"
#include "system/trajectory_sink.h"
#include "tracking/initializer.h"
#include "tracking/keyframe_decision.h"
#include "tracking/motion_model.h"
#include "tracking/tracker.h"
#include "tracking/tracking_session.h"
#include "utils/se3.h"

namespace sfc_slam::system {

namespace {

/**
 * @brief 把数据源打开失败的错误列表拼成多行文本。
 *
 * 逐条列出而不是只报第一条：数据集缺 rgb.txt / depth.txt / 关联文件缺失是三种
 * 完全不同的修法，只看到第一条时容易改错地方。
 */
std::string joinSourceErrors(const io::FrameSourceErrors& errors) {
  std::string text;
  for (const io::FrameSourceError& error : errors) {
    if (!text.empty()) {
      text += '\n';
    }
    text += error.describe();
  }
  return text;
}

}  // namespace

bool System::Impl::ensureFrameSource() {
  if (frameSource != nullptr) {
    return true;
  }
  if (sourceOpenAttempted) {
    return false;
  }
  sourceOpenAttempted = true;
  // 必须用非 const 的局部变量承接：`std::get` 对 const variant 返回 const 引用，
  // 而 `unique_ptr<派生>` → `unique_ptr<基类>` 的移动赋值需要非 const 右值。
  auto opened = io::TumRgbdSource::open(configs.source);
  if (const auto* errors = std::get_if<io::FrameSourceErrors>(&opened)) {
    spdlog::error("System: 数据源打开失败，本次运行没有帧可处理：\n{}", joinSourceErrors(*errors));
    return false;
  }
  frameSource = std::move(std::get<std::unique_ptr<io::TumRgbdSource>>(opened));
  spdlog::info("System: 数据源 {}，共 {} 帧", frameSource->name(), frameSource->size());
  // 预读只把解码挪到后台线程，不改变帧的取值、顺序或时间戳；如果它改变了任何一条
  // 轨迹数字，那就是实现错误，不是调参问题。
  if (configs.prefetchFrames > 0) {
    frameSource = std::make_unique<io::PrefetchFrameSource>(
        std::move(frameSource), static_cast<std::size_t>(configs.prefetchFrames));
  } else {
    spdlog::info("System: 预读已关闭（DataSource.prefetchFrames = 0），逐帧同步解码");
  }
  return true;
}

FrameReport System::Impl::initializeFrame(const io::Frame& frame,
                                          const features::Features& features) {
  FrameReport report;
  tracking::InitializationInput input;
  input.timestamp = frame.timestamp;
  input.depthMeters = frame.depthMeters;
  input.features = features;
  input.pose = utils::identityTransform();

  const tracking::InitializationOutcome outcome = initializer.initialize(map, input, *camera);
  if (const auto* error = std::get_if<tracking::InitializationError>(&outcome)) {
    ++framesFailed;
    report.status = FrameStatus::kInitializationFailed;
    report.message = error->describe();
    return report;
  }

  const tracking::InitializationResult& result = std::get<tracking::InitializationResult>(outcome);
  currentKeyFrame = result.keyFrame;
  initialized = true;
  // 首帧位姿就是世界原点：观测层的「本帧有位姿」在这一支也必须成立，否则 UI 会
  // 把第一帧画成「没有位姿」，而它恰恰是整段轨迹的起点。
  if (observer != nullptr && currentKeyFrame != nullptr) {
    lastPose = utils::identityTransform();
    referenceKeyFrameId = currentKeyFrame->id();
  }
  // oracle 注入的基准：本系统的世界原点就是首帧相机，而真值有自己的世界系，
  // 两者差一个刚体变换。这里记下首帧真值，之后每帧真值左乘它的逆，轨迹才落在
  // 与正常运行相同的坐标系里；不这么做，注入臂与对照臂的轨迹会差一个整体平移，
  // 连「单帧误差」都会被这个常量污染。
  if (!oraclePoses.empty()) {
    oracleOrigin = io::interpolatePose(oraclePoses, frame.timestamp);
  }
  // 首帧即世界原点，运动模型从这里开始积累速度；先 reset 再 update 是为了让
  // 「重新初始化」的情况也丢掉旧轨迹，否则外推会沿着上一段运动走。
  motionModel.reset();
  motionModel.update(frame.timestamp, utils::identityTransform());
  trajectory.push_back(TrajectoryEntry{frame.timestamp, utils::identityTransform()});
  ++framesTracked;

  report.status = FrameStatus::kInitialized;
  report.message = "首帧初始化：" + std::to_string(result.mapPoints.size()) + " 个地图点";
  spdlog::info("System: 时间戳 {:.3f} 初始化完成，{} 个地图点", frame.timestamp,
               result.mapPoints.size());
  return report;
}

std::optional<utils::Mat4> System::Impl::oracleInitialPose(double timestamp) {
  if (oraclePoses.empty()) {
    return std::nullopt;
  }
  const std::optional<utils::Mat4> absolute = io::interpolatePose(oraclePoses, timestamp);
  if (!absolute.has_value()) {
    return std::nullopt;
  }
  // 初始化帧没走到这里（它不跟踪）时兜底：把第一次问到的真值当基准，宁可整体
  // 偏一帧，也不要让整条轨迹带着真值世界系的常量偏移。
  if (!oracleOrigin.has_value()) {
    oracleOrigin = *absolute;
  }
  return oracleOrigin->inverse() * (*absolute);
}

FrameReport System::Impl::trackFrame(const io::Frame& frame, const features::Features& features) {
  FrameReport report;
  if (currentKeyFrame == nullptr) {
    ++framesFailed;
    report.status = FrameStatus::kTrackFailed;
    report.message = "跟踪失败：没有可用的参考关键帧";
    return report;
  }

  // 跟踪前先把后台算完的局部解写回：否则这一窗口的后 10 帧都在拿未优化的点做匹配，
  // 等于把 BA 的收益推迟到下一次插帧才吃到。
  if (asyncBa != nullptr) {
    asyncBa->applyReady();
  }
  // 观测层：参考关键帧在**插帧之前**取。`afterTracking` 里的 decider 可能插入新
  // 关键帧并替换 `currentKeyFrame`，之后再去读，匹配线的参考端就换成了另一个视角。
  // 只有在装了观察者时才记账，未装时这一段与接观测层之前的机器码等价。
  if (observer != nullptr) {
    referenceKeyFrameId = currentKeyFrame->id();
  }
  const std::optional<utils::Mat4> predicted = motionModel.predict(frame.timestamp);
  tracking::TrackInput input;
  input.timestamp = frame.timestamp;
  input.features = features;
  // oracle 诊断：初值直接取真值，量的是「单帧观测能把位姿拉准到多少」，而不是
  // 「整条轨迹能走多准」——累积漂移与单帧观测偏置由此分开（见 System::loadOraclePoses）。
  if (const std::optional<utils::Mat4> oracle = oracleInitialPose(frame.timestamp);
      oracle.has_value()) {
    input.initialPose = *oracle;
    input.initialPoseIsPrediction = false;
  } else {
    // 预测失败（历史不足、时间戳回退）时退回参考帧位姿：宁可初值偏差大一点，
    // 也不要用一个外推自洽但错误的位姿去引导匹配。
    input.initialPose = predicted.value_or(currentKeyFrame->pose());
    // 只有恒速模型真的给出了预测，才允许把它当 BA 的软先验；兜底位姿不是预测。
    input.initialPoseIsPrediction = predicted.has_value();
  }
  input.reference = currentKeyFrame;
  input.camera = camera.get();
  // 局部地图 = 参考帧 + 共视邻居：只投影参考帧自己的点，会让可用地图点在换参考帧
  // 时断崖式缩水（946 → 253），内点数随之单调下跌直到 LOST。
  input.map = &map;
  // 共视邻居的数量：局部地图越大越抗转头，但每帧匹配开销线性增长（见 Tracking.localMapKeyFrames）。
  input.localMapKeyFrames = static_cast<std::size_t>(settings.tracking.localMapKeyFrames);
  // 把当前帧的米制深度图借给跟踪器：投影匹配只能约束两个自由度，实测深度是
  // 第三道门（见 tracking/depth_gate.h）。
  input.depthMeters = &frame.depthMeters;
  // 上一帧配到的点：分配阶段在「距离只差几位」的候选之间优先选它们（tie-break）。
  // 带宽为 0 时跟踪器整段跳过读它，因此无条件挂上不改变旧配置的行为。
  input.previousMatchedPointIds = &matchedPointIds;
  // 线通道的两个输入：参考关键帧的世界系线段 + 本帧的图像线段。任一侧为空时
  // 跟踪器整条跳过，行为与没有这条通道时逐位相同。
  if (lineExtractor != nullptr && currentKeyFrame != nullptr) {
    input.referenceLines = &currentKeyFrame->worldLines();
    input.currentSegments = &currentLines.segments;
  }

  const tracking::SessionResult outcome = [&] {
    const ScopedStageTimer stage(timings.trackMillis);
    return session.process(input);
  }();
  if (outcome.enteredLost) {
    motionModel.reset();
    ++framesFailed;
    report.status = FrameStatus::kLost;
    report.message = "跟踪丢失：连续 " + std::to_string(outcome.consecutiveFailures) +
                     " 帧失败，正在逐帧尝试重定位";
    return report;
  }
  if (const auto* sessionError = std::get_if<tracking::SessionError>(&outcome.outcome)) {
    ++framesFailed;
    report.status = FrameStatus::kLost;
    report.message = sessionError->describe();
    return report;
  }
  if (const auto* trackError = std::get_if<tracking::TrackingError>(&outcome.outcome)) {
    ++framesFailed;
    report.status = FrameStatus::kTrackFailed;
    report.message = trackError->describe();
    return report;
  }
  return afterTracking(frame, features, std::get<tracking::TrackResult>(outcome.outcome));
}

FrameReport System::Impl::afterTracking(const io::Frame& frame, const features::Features& features,
                                        const tracking::TrackResult& result) {
  FrameReport report;
  report.inlierCount = result.inlierCount;
  ++framesTracked;
  // track 的子段账：这是诊断量，只累加、不参与任何判据（R-035）。
  timings.trackMatchMillis += result.timings.matchMillis;
  timings.trackMapMillis += result.timings.mapMillis;
  timings.trackSolveMillis += result.timings.solveMillis;
  timings.trackRefineMillis += result.timings.refineMillis;
  // 重定位认回：把参考关键帧切到认回的那一帧，并丢掉旧速度。
  //
  // 两件事缺一不可。参考帧不换：下一帧还在拿「丢失前的最后一帧」做投影，视野早已
  // 不相交，会立刻再丢一次。速度不清：重定位等于「从别处接上」，之前的位移方向
  // 与现在无关，留着它当零速假设只会把预测推到几十像素之外。
  if (result.relocalized) {
    if (map::KeyFrame* recovered = map.keyFrame(result.relocalizedKeyFrameId)) {
      currentKeyFrame = recovered;
    }
    motionModel.reset();
    spdlog::info("System: 时间戳 {:.3f} 重定位恢复，参考关键帧切换为 {}", frame.timestamp,
                 result.relocalizedKeyFrameId);
  }
  motionModel.update(frame.timestamp, result.pose);
  trajectory.push_back(TrajectoryEntry{frame.timestamp, result.pose});
  // 观测层的现场快照：位姿与逐条对应都在这里落账。
  //
  // `lastTrackResult` 是整份拷贝（每次几百条 `TrackedCorrespondence`，约 30 KB），
  // 所以只在装了观察者时才做——不开可视化的运行不该为它付一次内存拷贝。
  if (observer != nullptr) {
    lastPose = result.pose;
    lastRelocalized = result.relocalized;
    lastTrackResult = result;
  }
  // 本帧配到的点集成为下一帧的「上一帧」：tie-break 的历史只认最近一次成功跟踪。
  // 重定位帧这里是空集（`TrackResult::matchedPointIds` 不填），等于把历史清掉——
  // 认回的参考帧换了一整片几何，旧点集没有可比性。
  matchedPointIds = result.matchedPointIds;
  // 深度回灌（默认关）：把跟踪已确认对应上的实测深度折进点位置。
  //
  // 放在关键帧判定**之前**：回灌改的是点位置，判定读的是内点数与视差，
  // 两件事互不影响；但放前面能让本帧之后的所有消费方（插入、BA、剔除）看到
  // 已经更新过的位置，避免「判定用的是旧位置、建图用的是新位置」这种半更新状态。
  foldTrackingDepths(features, result);

  tracking::KeyFrameDecisionInput input;
  input.framesSinceLastKeyFrame = framesSinceLastKeyFrame;
  // 首版单线程：本帧处理完才可能开始建图，因此进入这里时建图一定空闲。
  input.localMappingIdle = true;
  input.trackedMapPoints = result.inlierCount;
  // c2 的分母必须是「本帧真正能用的参考点」，不是参考关键帧建图时累计的观测总数。
  //
  // 用 observationCount() 时分母恒在 900–950（关键帧观测的是当时整片视野的点），
  // 内点几十个 => 比值恒 0.1–0.4，恒低于 maxTrackedRatio(0.9)，于是「跟踪变弱」
  // 这个条件永远成立，c2 形同虚设，插帧节奏完全由 maxFramesBetweenKeyFrames 决定。
  // 用 candidateCount（局部地图规模）同样不对：它随共视邻居数量浮动到 700–1500，
  // 实测把关键帧从 115 顶到 314、ATE 从 0.071 崩到 0.496。
  // referenceVisibleCount 只数「参考帧自己的点里这一帧能投影出图的部分」，才是比值
  // 该有的分母。
  input.referenceMapPoints = result.referenceVisibleCount;
  input.inlierCount = result.inlierCount;
  input.correspondenceCount = result.correspondenceCount;
  input.medianParallaxDeg = result.medianParallaxDeg;
  // 滞回状态：把上一帧的闸门结论回填进来。带宽为 0 时 decide() 不读它，
  // 所以这里无条件赋值不会改变旧配置的行为。
  input.parallaxGateOpen = parallaxGateOpen;
  input.trackingWeak = trackingWeak;
  input.inlierQualityOk = inlierQualityOk;

  // 线通道的逐帧统计：只看 ATE 分不清「没触发」和「触发了没收益」，
  // 所以把配对、门槛、采纳三层都记下来。
  if (result.lineMatches > 0 || result.lineSkippedProjection > 0) {
    ++lineStats.frames;
    lineStats.matched += result.lineMatches;
    lineStats.skippedProjection += result.lineSkippedProjection;
    lineStats.rejectedDirection += result.lineRejectedDirection;
    lineStats.rejectedDistance += result.lineRejectedDistance;
    if (result.lineMatches >= configs.tracker.lineRefinementMinLines) {
      ++lineStats.worthRefining;
      lineStats.initialCost += result.lineInitialCost;
      lineStats.finalCost += result.lineFinalCost;
      lineStats.inlierDelta += static_cast<long long>(result.lineRefinedInliers) -
                              static_cast<long long>(result.inlierCount);
    }
    if (result.lineRefined) {
      ++lineStats.refined;
    }
  }

  const tracking::KeyFrameDecision decision = decider.decide(input);
  // 无论这一帧插不插帧，三个滞回状态都要带回去给下一帧——滞回本来就该跨帧生效。
  parallaxGateOpen = decision.parallaxGateOpen;
  trackingWeak = decision.trackingWeak;
  inlierQualityOk = decision.inlierQualityOk;
  // 漏斗计数：参考帧地图点到「可用对应」之间有三道门，恒等式
  // 候选 = 跳过投影 + 跳过匹配 + 比值拒 + 冲突丢 + 对应。三者修法不同（第一道查
  // 位姿与几何，第二道查半径与阈值，第三道查匹配歧义与特征密度），只看到最终
  // 内点数时无法区分该动哪个参数。
  spdlog::debug(
      "System: 时间戳 {:.3f} 关键帧判定 {}（帧数 {}，特征 {}，候选 {}，参考点 {}，跳过投影 {}，"
      "跳过匹配 {}，比值拒 {}，深度拒 {}，冲突丢 {}，对应 {}，内点 {}）",
      frame.timestamp, decision.describe(), framesSinceLastKeyFrame,
      features.keyPoints.size(), result.candidateCount, input.referenceMapPoints,
      result.skippedProjection,
      result.skippedMatch, result.rejectedByRatio, result.rejectedByDepth, result.droppedConflict,
      result.correspondenceCount, result.inlierCount);
  if (!decision.insert) {
    ++framesSinceLastKeyFrame;
    report.status = FrameStatus::kTracked;
    report.message = decision.describe();
    return report;
  }
  if (!insertKeyFrame(frame, features, result.pose)) {
    ++framesSinceLastKeyFrame;
    report.status = FrameStatus::kTracked;
    report.message = "关键帧创建失败，本帧按普通帧记账";
    return report;
  }
  report.status = FrameStatus::kKeyFrameInserted;
  report.message = decision.describe();
  return report;
}

void System::Impl::foldTrackingDepths(const features::Features& features,
                                      const tracking::TrackResult& result) {
  if (!configs.depthFold.enabled || result.correspondences.empty()) {
    return;
  }
  // 相机模型取参考关键帧自带的那一份：本帧只是普通帧，没有自己的相机对象。
  // 重定位帧同样处理——位姿是别处认回来的，深度量测本身仍然可比（同一台相机）。
  const camera::Camera* cameraPtr = currentKeyFrame != nullptr ? currentKeyFrame->camera() : nullptr;
  if (cameraPtr == nullptr) {
    return;
  }
  std::vector<mapping::DepthFoldSample> samples;
  samples.reserve(result.correspondences.size());
  for (const tracking::TrackedCorrespondence& correspondence : result.correspondences) {
    if (correspondence.featureIndex >= features.keyPoints.size()) {
      continue;
    }
    const features::KeyPoint& keyPoint = features.keyPoints[correspondence.featureIndex];
    mapping::DepthFoldSample sample;
    sample.pointId = correspondence.pointId;
    sample.bearing = keyPoint.bearing;
    sample.pixel = correspondence.pixel;
    sample.depthMeters = correspondence.measuredDepthMeters;
    samples.push_back(sample);
  }
  const mapping::DepthFoldSummary fold =
      mapping::foldTrackingDepths(map, *cameraPtr, result.pose, samples, configs.depthFold);
  depthFoldStats.samples += fold.samples;
  depthFoldStats.folded += fold.folded;
  depthFoldStats.skippedNoPoint += fold.skippedNoPoint;
  depthFoldStats.skippedNoDepth += fold.skippedNoDepth;
  depthFoldStats.skippedReprojection += fold.skippedReprojection;
  depthFoldStats.skippedDelta += fold.skippedDelta;
  depthFoldStats.skippedObservationCount += fold.skippedObservationCount;
}

}  // namespace sfc_slam::system