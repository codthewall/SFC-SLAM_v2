#pragma once

/**
 * @file module_configs.h
 * @brief 把 `io::Settings` 投影成各模块的配置值对象。
 *
 * 单独一层的原因：同一个数值常常要喂给两三个模块（深度范围同时给初始化和三角化，
 * 共视上限同时给局部建图与局部 BA，最小观测数同时给 BA 与剔除）。散在编排代码里
 * 逐处赋值，改一个阈值就会漏掉一处，而症状是「某个模块的判定慢慢变得不合逻辑」，
 * 不会崩，很难查。
 *
 * 这一层只做数值搬运与一致性约束（例如「冗余门槛必须严格大于合格门槛」），不读
 * 文件、不建对象，因此可以脱离 System 单独测试。
 */

#include <memory>
#include <string>

#include <spdlog/common.h>

#include "camera/camera.h"
#include "features/feature_extractor.h"
#include "features/line_extractor.h"
#include "features/orb_extractor.h"
#include "io/frame_source.h"
#include "io/settings.h"
#include "mapping/local_ba.h"
#include "mapping/local_culling.h"
#include "mapping/local_fuse.h"
#include "mapping/local_mapper.h"
#include "mapping/global_ba.h"
#include "mapping/depth_fold.h"
#include "mapping/loop_detector.h"
#include "mapping/plane_extractor.h"
#include "optimization/optimizer.h"
#include "tracking/initializer.h"
#include "tracking/keyframe_decision.h"
#include "tracking/motion_model.h"
#include "tracking/tracker.h"
#include "tracking/tracking_session.h"

namespace sfc_slam::system {

/// 各模块的配置，从 `io::Settings` 一次性投影出来。
struct ModuleConfigs {
  /// 相机内参，构造 `PinholeRgbdCamera` 用。
  camera::CameraIntrinsics intrinsics;
  /// 首帧初始化参数。
  tracking::InitializerConfig initializer;
  /// 恒速运动模型参数。
  tracking::MotionModelConfig motionModel;
  /// PnP 跟踪参数。
  tracking::TrackerConfig tracker;
  /// 会话状态机参数。
  tracking::TrackingSessionConfig session;
  /// 关键帧插入判定参数。
  tracking::KeyFrameDecisionConfig keyFrameDecision;
  /// 三角化参数。
  mapping::LocalMapperConfig localMapper;
  /// 深度回灌参数（把跟踪已确认对应上的实测深度折进点位置）。
  mapping::DepthFoldConfig depthFold;
  /// 局部融合参数（把邻居已观测的点挂到新关键帧上）。
  mapping::LocalFuseConfig localFuse;
  /// 局部 BA 参数。
  mapping::LocalBaConfig localBa;
  /// 剔除参数。
  mapping::LocalCullingConfig culling;
  /// 闭环检测参数。
  mapping::LoopDetectorConfig loopDetector;
  /// 是否启用闭环回写。
  ///
  /// 默认关：633 帧全量实测（R-028 口径）——开启后 21 次回写把 ATE RMSE 从
  /// 0.104906 m 压到 0.103402 m（−1.4%），却把 RPE 平移 RMSE 从 0.014237 m
  /// 顶到 0.019601 m（+37.7%）。原因是位姿图把整图（97 帧 / 5.2 万点）按单一
  /// 闭环边重排，而地图点只能按「参考帧」的增量搬一次；重排后的地图与后续帧的
  /// 跟踪不再自洽，逐帧抖动被放大，而抖动按随机游走累积回 ATE，净收益为负。
  /// 修好它需要「回写后重新三角化 / 局部 BA」，见 docs/aegis/plans 里
  /// 2026-11-30 复分析计划的 P6。闭环代码与测试全部保留，改回 true 即可复现上表。
  bool loopClosureEnabled = false;
  /// 位姿图求解参数（复用优化器段的迭代/收敛/阻尼）。
  optimization::OptimizerConfig poseGraph;
  /// 全局 BA 参数：整段数据跑完后对全图（位姿 + 点）优化一次。
  ///
  /// 与局部 BA 的分工写在 mapping/global_ba.h 的文件头：局部 BA 负责窗口内自洽，
  /// 全局 BA 负责把各窗口之间的低频误差重新分配。它只带一次迭代开销（离线），
  /// 但会改写已经写出的轨迹，所以只在 shutdown 里调用一次。
  mapping::GlobalBaConfig globalBa;
  /// 是否在 shutdown 时执行全局 BA 精化。
  ///
  /// 默认开。关掉它的唯一理由是「要复现未精化的旧轨迹」——例如对比同一份代码
  /// 在精化前后的 ATE，或者怀疑全局 BA 把某段改坏了要一次 A/B。
  bool globalBaEnabled = true;
  /// 是否在每次插入关键帧后跑局部 BA（关掉即纯视觉里程计）。
  ///
  /// 消融开关，见 `OptimizationSettings::localBaEnabled`：分层误差账本靠它把后端
  /// 逐层拔掉，量出每一层各自的贡献。生产配置必须保持 true。
  bool localBaEnabled = true;
  /// 局部 BA 挪到后台线程（见 mapping/async_local_ba.h）。
  bool asyncLocalBaEnabled = true;
  /// 数据源参数。
  io::TumRgbdSourceConfig source;
  /// 预读队列长度（帧），0 表示关闭。见 `io::PrefetchFrameSource`。
  int prefetchFrames = 0;
};

/// 按配置投影出全部模块参数。
[[nodiscard]] ModuleConfigs makeModuleConfigs(const io::Settings& settings);

/**
 * @brief 主导平面提取的参数（重力先验投票与平面缓存共用一套）。
 *
 * 单独取出来的原因：`PlaneCache` 在 `System::Impl` 里构造，拿不到 `ModuleConfigs`；
 * 而缓存的结果强依赖提取参数，两处各配一份必然分叉。
 *
 * @param settings 已加载并校验过的配置。
 * @return 只投影与平面提取相关的字段，其余取默认值。
 */
[[nodiscard]] mapping::PlaneExtractorConfig makePlaneExtractorConfig(const io::Settings& settings);

/// 日志等级字符串 → spdlog 等级；无法识别时退回 info。
[[nodiscard]] spdlog::level::level_enum parseLogLevel(const std::string& text);

/**
 * @brief 取注入的提取器，未注入则按配置创建 ORB 提取器。
 * @param injected 外部注入的提取器，可为空。
 * @param camera 相机模型（ORB 提取器用于去畸变）。
 * @param config ORB 提取器参数。
 */
[[nodiscard]] std::shared_ptr<const features::FeatureExtractor> makeExtractor(
    const std::shared_ptr<const features::FeatureExtractor>& injected,
    const camera::Camera& camera, const features::OrbExtractorConfig& config);

/**
 * @brief 按配置创建线段提取器；线段通道关闭时返回空指针。
 *
 * 返回空指针而不是「一个 enabled=false 的提取器」：关掉的通道连对象都不该存在，
 * 调用方每次走到线通道分支时都省掉一次 `enabled` 判断，也不会误把空结果当成
 * 「这一帧没有线段」。
 *
 * @param settings 全量配置（只读取 `tracking` 段的线段字段）。
 * @param camera 相机模型（端点去畸变要用）。
 * @return 启用时返回提取器，关闭时返回 nullptr。
 */
[[nodiscard]] std::unique_ptr<features::LineExtractor> makeLineExtractor(
    const io::Settings& settings, const camera::Camera& camera);

/**
 * @brief 把 `settings.optimization` 投影成优化器/位姿图共用的求解参数。
 * @param settings 全量配置（只读取 `optimization` 段）。
 * @return 迭代次数、收敛阈值、初始阻尼与 Huber 阈值（像素单位）。
 */
[[nodiscard]] optimization::OptimizerConfig makeOptimizerConfig(const io::Settings& settings);

/**
 * @brief 取注入的优化后端，未注入则创建 g2o LM 后端。
 * @param injected 外部注入的后端，可为空。
 * @param settings 全量配置（只读取 `optimization` 段）。
 */
[[nodiscard]] std::shared_ptr<const optimization::Optimizer> makeOptimizer(
    const std::shared_ptr<const optimization::Optimizer>& injected, const io::Settings& settings);

}  // namespace sfc_slam::system
