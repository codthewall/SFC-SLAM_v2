#pragma once

/**
 * @file system_impl.h
 * @brief `System` 的全部可变状态与内部步骤声明（pimpl 的「里子」）。
 *
 * ## 为什么单独一个头
 * 实现按职责拆成了三个翻译单元：`system.cpp` 只管对外接口与生命周期，
 * `system_frame.cpp` 管每帧一次的流水线，`system_mapping.cpp` 管只在插帧时
 * 才跑的关键帧级建图。三者操作的是同一份状态（当前参考关键帧、帧计数、
 * 轨迹缓冲），必须共享同一个 `Impl` 定义；放在任一 .cpp 里都会被另外两个
 * 复制一份，迟早分叉。
 *
 * ## 为什么成员不写进 system.h
 * 成员横跨十个模块，写进公开头会让每个包含 `system.h` 的翻译单元都拖进整条
 * 依赖链（尤其 g2o 与 OpenCV）。这个头只给 `src/system/` 内部用，不在安装
 * 导出范围内。
 */

#include <cstddef>
#include <memory>
#include <optional>
#include <vector>

#include "camera/camera.h"
#include "features/feature_extractor.h"
#include "features/line_extractor.h"
#include "io/settings.h"
#include "io/trajectory_writer.h"
#include "map/map.h"
#include "mapping/local_mapper.h"
#include "mapping/depth_fold.h"
#include "mapping/loop_detector.h"
#include "mapping/plane_cache.h"
#include "mapping/async_local_ba.h"
#include "optimization/optimizer.h"
#include "system/module_configs.h"
#include "system/stage_timings.h"
#include "system/system.h"
#include "system/system_observation.h"
#include "tracking/initializer.h"
#include "tracking/keyframe_decision.h"
#include "tracking/motion_model.h"
#include "tracking/tracking_session.h"

namespace sfc_slam::map {
class KeyFrame;
}

namespace sfc_slam::system {

/**
 * @brief 系统全部可变状态的实现细节。
 *
 * `System` 本体只有一个 `unique_ptr<Impl>` 和一个 `mShutdown` 标志，因此
 * 公开头不必知道地图、优化器、会话这些东西长什么样。
 */
struct System::Impl {
  Impl(io::Settings settingsIn, SystemDependencies dependencies);

  /// 声明顺序即初始化顺序：`configs` 必须排在所有模块之前。
  io::Settings settings;
  ModuleConfigs configs;
  std::shared_ptr<const camera::Camera> camera;
  std::shared_ptr<const features::FeatureExtractor> extractor;
  /**
   * @brief 线段提取器（LINE-1）；线段通道关闭时为空指针。
   *
   * 单独一条通道：LSD 每帧约 29 ms，是点法提取（16 ms）的 1.8 倍，因此默认不
   * 构造——关掉时连对象都不存在，没有任何运行期开销（连 `enabled` 判断都省了）。
   */
  std::unique_ptr<features::LineExtractor> lineExtractor;
  /**
   * @brief 上一帧的线段（当前帧作为「当前线段」送进跟踪器用，插帧后转存进关键帧）。
   *
   * 必须在 Impl 上而不是 trackFrame 的局部变量里：跟踪时用的是**当前帧**线段，
   * 而插帧发生在 `afterTracking` 之后，两个函数之间只能靠成员传递。
   */
  features::LineFeatures currentLines;
  /**
   * @brief 线通道的累计统计（只在通道启用时被累加，关闭时恒为 0）。
   *
   * 为什么必须单独统计：线精化的结果只在「内点数不下降」时才采纳，采纳率是
   * 判断这条通道到底有没有起作用的第一手证据。只看 ATE 是分辨不出来的——
   * 全部没触发和触发了但没收益，在 ATE 上是同一个数字。
   */
  struct LineChannelStats {
    std::size_t frames = 0;            ///< 走线通道的帧数（通道启用且两侧输入非空）
    std::size_t matched = 0;           ///< 配对成功的线段总数
    std::size_t worthRefining = 0;     ///< 配对数达到 minLines、真的跑了精化的帧数
    std::size_t refined = 0;           ///< 精化结果被采纳的帧数
    std::size_t skippedProjection = 0; ///< 投影出图的参考线段总数
    std::size_t rejectedDirection = 0; ///< 方向门否决总数
    std::size_t rejectedDistance = 0;  ///< 端点距离门否决总数
    /// 精化前后线方向代价之和（像素²）：前者应大于后者，否则 LM 根本没在降。
    double initialCost = 0.0;
    double finalCost = 0.0;
    /// 精化带来的点法内点数变化之和：负值说明线精化在损害点法一致性。
    long long inlierDelta = 0;
  } lineStats;
  /**
   * 深度回灌的累计漏斗（见 `mapping/depth_fold.h`）。
   *
   * 和线通道同理：只看 ATE 分不清「一次都没折」和「折了但没收益」，所以把
   * 输入样本、折入、以及三类跳过分开累计，收尾时打一行。
   */
  mapping::DepthFoldSummary depthFoldStats;
  std::unique_ptr<io::FrameSource> frameSource;
  std::shared_ptr<const optimization::Optimizer> optimizer;
  map::Map map;
  tracking::Initializer initializer;
  tracking::MotionModel motionModel;
  tracking::KeyFrameDecider decider;
  mapping::LocalMapper localMapper;
  /// 后台局部 BA；configs.asyncLocalBaEnabled 为假时一直是空指针。
  std::unique_ptr<mapping::AsyncLocalBa> asyncBa;
  /// 闭环检测器：插帧时索引，建图收尾时检索。
  mapping::LoopDetector loopDetector;
  /**
   * @brief 关键帧主导平面量测的缓存（重力方向投票用）。
   *
   * 局部 BA 会借历史关键帧投票，同一帧在一次建图里会被查很多次；平面只依赖深度图，
   * 与位姿无关，因此按帧缓存。它跨模块共享，必须活到建图结束（放在 Impl 上而不是
   * 每帧现建）。深度图若被改写需调用 `clear()`——当前流程没有就地改写深度的路径。
   */
  mapping::PlaneCache planeCache;
  tracking::TrackingSession session;
  std::vector<TrajectoryEntry> trajectory;
  map::KeyFrame* currentKeyFrame = nullptr;
  bool initialized = false;
  bool sourceOpenAttempted = false;
  int framesSinceLastKeyFrame = 0;
  /**
   * 上一帧视差闸门的开合状态（滞回用，见 KeyFrameDecisionConfig::
   * parallaxHysteresisDeg）。带宽为 0 时它不参与判定，值也无意义。
   *
   * 初值 true：第一帧还没有历史，按「开着」处理——与不启用滞回时的行为一致
   * （那时只按当前视差比较，没有历史可言）。
   */
  bool parallaxGateOpen = true;
  /**
   * 上一帧「跟踪变弱」的结论（c2 滞回用，见 KeyFrameDecisionConfig::
   * trackedRatioHysteresis）。带宽为 0 时不参与判定。
   *
   * 注意方向：c2 里「变弱」是插入的理由，所以初值 false 表示「上一帧不弱」。
   */
  bool trackingWeak = false;
  /**
   * 上一帧「内点质量达标」的结论（c3 滞回用）。带宽为 0 时不参与判定。
   * 初值 true：第一帧没有历史，按「质量没问题」处理。
   */
  bool inlierQualityOk = true;
  std::size_t framesProcessed = 0;
  std::size_t framesTracked = 0;
  std::size_t framesFailed = 0;
  /// 上一帧提取到的特征数：自适应提取用它判断纹理是否塌方（0 表示还没有上一帧）。
  std::size_t lastFeatureCount = 0;
  /**
   * @brief 上一帧成功配到的地图点编号（升序），喂给分配阶段的历史 tie-break。
   *
   * 跟踪器无内部可变状态（见 `tracking::Tracker` 类注释），跨帧记忆只能存在会话层；
   * 每帧跟踪成功后用 `TrackResult::matchedPointIds` 覆盖。跟踪失败时**不清空**：
   * 失败帧没有新历史，上一帧的历史对下一帧仍然成立，清空只会让 tie-break 在丢帧后
   * 失效一帧。
   */
  std::vector<std::uint64_t> matchedPointIds;
  /// oracle 位姿注入用的真值轨迹（升序）；为空表示关闭。
  std::vector<io::TrajectorySample> oraclePoses;
  /// 注入时用来把真值换算到「首帧相机 = 单位阵」的口径，与正常运行同一个世界系。
  std::optional<utils::Mat4> oracleOrigin;
  /// 分段耗时累加（P0-2 埋点），运行结束在 shutdown 里汇总输出一次。
  StageTimings timings;
  /**
   * @brief 稠密点云重建服务（VIEWER-DATA-REQUEST D5）；为空表示未开启。
   *
   * 只有 `System::setDenseMapConfig()` 被调用过才存在，因此跑批路径上连一次
   * 判空之外的开销都没有。
   */
  std::unique_ptr<DenseMapService> denseMap;

  /**
   * @brief 逐帧观测回调（可视化前端用）；为空表示没人要，装配整段跳过。
   *
   * 裸指针不持有所有权：观察者的生命周期由调用方保证，且必须长于 `System`
   * 或在使用期间被卸下（见 `System::setObserver` 的契约）。
   */
  SystemObserver* observer = nullptr;
  /// 观测层的水位线：只报「上次之后新增」的关键帧与地图点。
  ObservationWatermark observationWatermark;
  /**
   * @brief 本帧装配观测用的现场快照（只在 `observer` 非空时才填）。
   *
   * 为什么留成成员而不是从 `processFrame` 一路传参：`FrameReport` 是公开结构、
   * 只该装结论，不该装几百个特征；而 `trackFrame` 与 `afterTracking` 之间的
   * 数据本来就靠 Impl 成员传递（见 `currentLines` 的同款理由）。
   */
  features::Features lastFeatures;
  std::optional<tracking::TrackResult> lastTrackResult;
  std::optional<utils::Mat4> lastPose;
  /**
   * @brief 本帧参考关键帧的编号（0 表示没有）。
   *
   * 必须在 `trackFrame` 里抓：`afterTracking` 可能插入新关键帧并替换
   * `currentKeyFrame`，之后再去取就拿到的是「插帧后的参考帧」，投影出来的参考
   * 像素整体偏到另一个视角上。存编号而不是指针，是因为插帧后的剔骨可能把旧
   * 关键帧从地图里摘掉，届时指针会悬空。
   */
  std::uint64_t referenceKeyFrameId = 0;
  /// 本帧是否由重定位认回（`FrameObservation::relocalizing` 的来源）。
  bool lastRelocalized = false;

  /// 按需打开数据源；注入的帧源直接可用，因此这里只在自建时才碰磁盘。
  bool ensureFrameSource();
  /**
   * @brief 处理一帧的完整流水线（原 `System::trackRgbd` 的主体）。
   *
   * 挪进 Impl 的唯一理由：观测装配需要在「帧处理结束之后、返回之前」有一个
   * 单点收尾位置。`trackRgbd` 有五个 return 分支，逐个插桩必漏。
   */
  FrameReport processFrame(const io::Frame& frame);
  /// 装配并投递本帧观测；`observer` 为空时立即返回，不做任何遍历。
  void publishObservation(const io::Frame& frame, const FrameReport& report, double frameMillis);
  /// 用首帧建立初始地图。
  FrameReport initializeFrame(const io::Frame& frame, const features::Features& features);
  /// 跟踪一帧（含丢失判定）。
  FrameReport trackFrame(const io::Frame& frame, const features::Features& features);
  /// 跟踪成功之后的记账：运动模型、轨迹、关键帧判定。
  FrameReport afterTracking(const io::Frame& frame, const features::Features& features,
                            const tracking::TrackResult& result);
  /// 插入关键帧并立刻跑一次局部建图。
  bool insertKeyFrame(const io::Frame& frame, const features::Features& features,
                      const utils::Mat4& pose);
  /**
   * @brief 把刚插入的关键帧交给稠密重建（D5）；服务未开启时立即返回。
   *
   * 只搬内存、不做几何：采样与体素融合都在 `DenseMapService` 的后台线程里。
   */
  void submitDenseKeyFrame(const map::KeyFrame& keyFrame, const io::Frame& frame);
  /// 位姿被局部 BA / 闭环改成这一批之后，让稠密点云按新位姿重放。
  void refreshDensePoses(const std::vector<map::KeyFrame*>& frames);
  /// 同上，入参是局部 BA 报告的窗口（自由帧+固定帧）。
  void refreshDensePoses(const std::vector<mapping::LocalBaFrame>& window);
  /// 剔除之后把已被摘掉的关键帧从稠密缓存里去掉（点云随之重建）。
  void pruneDenseKeyFrames();
  /**
   * @brief 把跟踪器已确认的对应上的实测深度折进地图点位置。
   *
   * `configs.depthFold.enabled` 为假时立即返回（R-034）。开了也只是把深度按 1/n
   * 运行平均折进位置，不新增观测条数，不动 BA 的装配结构。
   */
  void foldTrackingDepths(const features::Features& features,
                          const tracking::TrackResult& result);
  /**
   * @brief 取该时刻的真值位姿，已换算到首帧相机坐标系。
   *
   * 只在 oracle 轨迹非空时返回非空值；时间戳落在真值覆盖范围外时返回空，调用方
   * 退回运动模型（不打断运行，只是这一帧不再是 oracle 帧）。
   *
   * @param timestamp 帧时间戳（秒）。
   * @return 首帧相机坐标系下的真值位姿。
   */
  std::optional<utils::Mat4> oracleInitialPose(double timestamp);
  /// 融合 → 三角化 → 局部 BA → 剔除 → 闭环。前四步顺序不可交换。
  void runLocalMapping(map::KeyFrame& keyFrame, const map::KeyFrame* seedFrame);

  /// 整段数据跑完后对全图做一次优化，并把修正量摊到已写出的轨迹上（见 global_ba.h）。
  void runGlobalBundleAdjustment();
  /// 闭环：索引描述子、检索并校验约束、位姿图求解、回写地图。
  void runLoopClosure(map::KeyFrame& keyFrame);

  /**
   * @brief 闭环回写后在两端各跑一次局部 BA，把点位置重新拟合回观测。
   * @param keyFrame 当前关键帧（闭环的 current 端）。
   * @param candidateId 被认回的早期关键帧编号；已剔除时跳过。
   */
  void refineLoopWindows(map::KeyFrame& keyFrame, std::uint64_t candidateId);
};

}  // namespace sfc_slam::system
