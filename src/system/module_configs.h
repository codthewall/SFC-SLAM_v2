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
#include "features/orb_extractor.h"
#include "io/frame_source.h"
#include "io/settings.h"
#include "mapping/local_ba.h"
#include "mapping/local_culling.h"
#include "mapping/local_fuse.h"
#include "mapping/local_mapper.h"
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
  /// 局部融合参数（把邻居已观测的点挂到新关键帧上）。
  mapping::LocalFuseConfig localFuse;
  /// 局部 BA 参数。
  mapping::LocalBaConfig localBa;
  /// 剔除参数。
  mapping::LocalCullingConfig culling;
  /// 数据源参数。
  io::TumRgbdSourceConfig source;
};

/// 按配置投影出全部模块参数。
[[nodiscard]] ModuleConfigs makeModuleConfigs(const io::Settings& settings);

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
 * @brief 取注入的优化后端，未注入则创建 g2o LM 后端。
 * @param injected 外部注入的后端，可为空。
 * @param settings 全量配置（只读取 `optimization` 段）。
 */
[[nodiscard]] std::shared_ptr<const optimization::Optimizer> makeOptimizer(
    const std::shared_ptr<const optimization::Optimizer>& injected, const io::Settings& settings);

}  // namespace sfc_slam::system
