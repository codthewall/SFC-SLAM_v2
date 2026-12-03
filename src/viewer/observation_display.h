#ifndef SFC_SLAM_VIEWER_OBSERVATION_DISPLAY_H
#define SFC_SLAM_VIEWER_OBSERVATION_DISPLAY_H

#include <QString>

#include <vector>

#include "system/system_observation.h"
#include "viewer/image_canvas.h"

/// 观测数据 → 界面文字的换算。
///
/// 放在这里而不是 `MainWindow` 的匿名命名空间里，是因为「实时」与「回放」两条路径
/// 都要用同一套换算（`main_window.cpp` 的 `applySnapshot` 和
/// `main_window_playback.cpp` 的 `showCachedFrame`）——各写一份，徽章和状态栏迟早
/// 会给出两种说法。
namespace sfc_slam::viewer::observation_display {

/// 把观测里的特征点换成画布认识的形态。参考端坐标缺失（相机为空导致投影不出、
/// 或本帧没有匹配）时不画线：连到 NaN 只会让整帧的匹配线消失。
[[nodiscard]] std::vector<CanvasFeature> toCanvasFeatures(const system::FrameObservation& observation);

/// 跟踪状态的显示文字。枚举到文案的映射只在一处。
[[nodiscard]] QString statusTextFor(system::FrameStatus status);

/// 这三种状态要染红（设计稿里徽章有正常绿与失败红两种）。
[[nodiscard]] bool isErrorStatus(system::FrameStatus status);

}  // namespace sfc_slam::viewer::observation_display

#endif  // SFC_SLAM_VIEWER_OBSERVATION_DISPLAY_H
