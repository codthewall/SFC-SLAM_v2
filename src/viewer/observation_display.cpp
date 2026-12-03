#include "viewer/observation_display.h"

#include <cmath>

namespace sfc_slam::viewer::observation_display {

/// 把观测里的特征点换成画布认识的形态。参考端坐标缺失（相机为空导致投影不出、
/// 或本帧没有匹配）时不画线：连到 NaN 只会让整帧的匹配线消失。
[[nodiscard]] std::vector<CanvasFeature> toCanvasFeatures(const system::FrameObservation& observation) {
  std::vector<CanvasFeature> features;
  features.reserve(observation.features.size());
  for (const system::FeatureObservation& source : observation.features) {
    CanvasFeature feature;
    feature.pixel = QPointF(source.u, source.v);
    feature.hasReference = source.hasMatch && std::isfinite(source.referenceU) &&
                           std::isfinite(source.referenceV);
    if (feature.hasReference) {
      feature.referencePixel = QPointF(source.referenceU, source.referenceV);
    }
    feature.isInlier = source.isInlier;
    features.push_back(feature);
  }
  return features;
}

/// 跟踪状态的显示文字。枚举到文案的映射只在一处，避免徽章与状态栏说法不一致。
[[nodiscard]] QString statusTextFor(system::FrameStatus status) {
  switch (status) {
    case system::FrameStatus::kIdle:
      return QStringLiteral("空闲");
    case system::FrameStatus::kInitialized:
      return QStringLiteral("已初始化");
    case system::FrameStatus::kTracked:
      return QStringLiteral("跟踪中");
    case system::FrameStatus::kKeyFrameInserted:
      return QStringLiteral("插入关键帧");
    case system::FrameStatus::kTrackFailed:
      return QStringLiteral("跟踪失败");
    case system::FrameStatus::kInitializationFailed:
      return QStringLiteral("初始化失败");
    case system::FrameStatus::kLost:
      return QStringLiteral("丢失");
  }
  return QStringLiteral("未知");
}

/// 这三种状态要染红（设计稿里徽章有正常绿与失败红两种）。
[[nodiscard]] bool isErrorStatus(system::FrameStatus status) {
  return status == system::FrameStatus::kTrackFailed ||
         status == system::FrameStatus::kInitializationFailed ||
         status == system::FrameStatus::kLost;
}


}  // namespace sfc_slam::viewer::observation_display
