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
#include <vector>

#include "camera/camera.h"
#include "features/feature_extractor.h"
#include "io/settings.h"
#include "map/map.h"
#include "mapping/local_mapper.h"
#include "mapping/loop_detector.h"
#include "mapping/plane_cache.h"
#include "mapping/async_local_ba.h"
#include "optimization/optimizer.h"
#include "system/module_configs.h"
#include "system/stage_timings.h"
#include "system/system.h"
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
  std::size_t framesProcessed = 0;
  std::size_t framesTracked = 0;
  std::size_t framesFailed = 0;
  /// 上一帧提取到的特征数：自适应提取用它判断纹理是否塌方（0 表示还没有上一帧）。
  std::size_t lastFeatureCount = 0;
  /// 分段耗时累加（P0-2 埋点），运行结束在 shutdown 里汇总输出一次。
  StageTimings timings;

  /// 按需打开数据源；注入的帧源直接可用，因此这里只在自建时才碰磁盘。
  bool ensureFrameSource();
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
