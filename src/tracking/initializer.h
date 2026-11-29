#pragma once

/**
 * @file initializer.h
 * @brief RGB-D 初始化：把首帧特征按深度反投影成初始地图点集合。
 *
 * 为什么单独成一个模块：初始化是「地图从无到有」的唯一入口，它决定了
 * 世界坐标系的定义（首帧位姿即世界原点），也决定了初始地图点的质量。
 * 把它做成一等模块而不是塞进 Tracker 的构造函数，才能单独验证
 * 「反投影出的坐标与真值一致」「深度缺失区域被跳过」这两条验收。
 *
 * 坐标系与数据约定（与 frame.h / camera.h 一致）：
 * - 位姿是 `T_world_camera`，右手系、米。
 * - 深度图是 CV_32FC1、单位米，**0 表示无有效深度**。
 * - `features::KeyPoint::bearing` 是去畸变后的归一化射线（z 分量为 1），
 *   因此相机系坐标 = `bearing * depth(Z)`。TUM RGB-D 的深度就是光轴方向的 Z，
 *   不是欧氏距离，这里直接用 z 缩放，不能再归一化一次。
 */

#include <cstddef>
#include <string>
#include <variant>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include "features/feature_extractor.h"
#include "map/map.h"
#include "utils/se3.h"

namespace sfc_slam::camera {
class Camera;
}

namespace sfc_slam::tracking {

/// 初始化失败的原因分类，便于上层决定是重试、跳过还是终止。
enum class InitializationErrorCode {
  kInvalidInput,
  kDepthSizeMismatch,
  kTooFewMapPoints,
};

/// 初始化失败时返回的错误（带原因，不抛异常）。
struct InitializationError {
  InitializationErrorCode code = InitializationErrorCode::kInvalidInput;
  std::string message;

  /// 拼成一句可读的错误文本。
  [[nodiscard]] std::string describe() const;
};

/**
 * @brief 初始化参数。
 *
 * `minMapPoints` 是「首帧能提供的可用深度点数」下限。给得太高会让近距/弱纹理
 * 场景直接初始化失败；给得太低则后续跟踪无论如何也凑不够内点。默认 100 与
 * TUM 场景下 1000 个 ORB 特征、约 60%~80% 有有效深度的实测比例相容。
 */
struct InitializerConfig {
  double depthMin = 0.1;
  double depthMax = 10.0;
  std::size_t minMapPoints = 100;
};

/// 初始化的一次性输入（打包成结构体以满足 R-014 的参数数量上限）。
struct InitializationInput {
  /// 帧时间戳，单位秒。
  double timestamp = 0.0;
  /// 米制深度图，CV_32FC1。
  cv::Mat depthMeters;
  /// 该帧的特征提取结果。
  features::Features features;
  /// 该帧位姿，`T_world_camera`。首帧通常传单位矩阵，即「以首帧为世界原点」。
  utils::Mat4 pose = utils::identityTransform();
};

/// 初始化成功后的产物。
struct InitializationResult {
  /// 新建的关键帧（由 Map 拥有，非拥有指针）。
  map::KeyFrame* keyFrame = nullptr;
  /// 新建的地图点，按特征索引升序（由 Map 拥有，非拥有指针）。
  std::vector<map::MapPoint*> mapPoints;
  /// 特征像素落在图像外的数量。
  std::size_t skippedOutsideImage = 0;
  /// 深度为 0（传感器无回波）的数量。
  std::size_t skippedZeroDepth = 0;
  /// 深度非 0 但落在 [depthMin, depthMax] 之外的数量。
  std::size_t skippedOutOfRangeDepth = 0;
};

using InitializationOutcome = std::variant<InitializationResult, InitializationError>;

/**
 * @brief RGB-D 初始化器。
 *
 * 失败时**不写地图**：先空跑一遍统计可用点，够数才真正创建关键帧与地图点，
 * 否则一个「图已然半成品」的状态会让上层既不能重试也不能继续。
 */
class Initializer {
 public:
  /// @throws std::invalid_argument 配置非法（深度范围反转等）。
  explicit Initializer(InitializerConfig config = {});

  [[nodiscard]] const InitializerConfig& config() const { return mConfig; }

  /**
   * @brief 用一帧完成初始化。
   * @param map 目标地图，成功时会向其中写入一个关键帧与若干地图点。
   * @param input 帧数据、特征与位姿。
   * @param camera 成像相机模型（提供内参与去畸变规则）。
   * @return 成功返回产物与跳过统计；失败返回带原因的错误，且地图保持不变。
   */
  [[nodiscard]] InitializationOutcome initialize(map::Map& map, const InitializationInput& input,
                                                 const camera::Camera& camera) const;

 private:
  InitializerConfig mConfig;
};

}  // namespace sfc_slam::tracking
