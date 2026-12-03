#pragma once

/**
 * @file monitor_panel.h
 * @brief 右上角「运行状态与资源监控」面板。
 *
 * 只负责把数字显示对：**不做任何取数、不做任何格式化决策之外的判断**。
 * 数据由 `MainWindow` 从 `system::FrameObservation` 与进程资源读数里取出后逐项 set。
 *
 * 为什么逐项 set 而不是 `setObservation(FrameObservation)`：这个面板要显示的
 * 一半内容（CPU、内存、数据集名）根本不在观测结构里。混着传会让面板依赖
 * `system_observation.h`，而它对观测结构的字段变化应该完全无感。
 */

#include <cstddef>

#include "viewer/panel_widget.h"

class QLabel;
class QProgressBar;

namespace sfc_slam::viewer {

class MonitorPanel final : public PanelWidget {
  Q_OBJECT

 public:
  explicit MonitorPanel(QWidget* parent = nullptr);

  /// 数据集名（过长时中间省略，路径太深也要能看出是哪个序列）。
  void setDatasetName(const QString& name);
  /// 实时帧率；`fps <= 0` 时显示为「—」。
  void setFrameRate(double fps);
  /// 跟踪状态：正常走 `setTrackingStatus("跟踪中", false)`，失败/丢失传 `true`。
  void setTrackingStatus(const QString& text, bool isError);
  /// 单帧耗时（毫秒）。
  void setFrameMillis(double millis);
  /// D2：按累计耗时降序的前三段概览（形如「跟踪 3.1ms 42% · 提取 2.4ms 32%」）。
  /// `detail` 是九段全文，挂到 tooltip；传空则清掉提示。
  void setStageSummary(const QString& summary, const QString& detail);
  /// D3：后台局部 BA 一行。`busy` 为真时文字换成强调色，让「点云落后一帧」有出处。
  void setBackendSummary(const QString& summary, bool busy);
  /// 本帧提取到的特征点数。
  void setFeatureCount(std::size_t count);
  /// 地图点总数。
  void setMapPointCount(std::size_t count);
  /// 本帧有效内点数。
  void setInlierCount(std::size_t count);
  /// 进程 CPU 占用（百分比，0–100 表示占满一个核）。
  void setCpuPercent(double percent);
  /// 进程常驻内存（MiB）。
  void setMemoryMegabytes(double megabytes);

  /// 回到「还没有数据」的初始显示（换数据集时调用）。
  void resetValues();

 private:
  QLabel* mDataset = nullptr;
  QLabel* mFrameRate = nullptr;
  QLabel* mStatus = nullptr;
  QLabel* mFrameMillis = nullptr;
  QLabel* mStageSummary = nullptr;
  QLabel* mBackendSummary = nullptr;
  QLabel* mFeatures = nullptr;
  QLabel* mMapPoints = nullptr;
  QLabel* mInliers = nullptr;
  QProgressBar* mCpuBar = nullptr;
  QLabel* mCpuText = nullptr;
  QProgressBar* mMemoryBar = nullptr;
  QLabel* mMemoryText = nullptr;
};

}  // namespace sfc_slam::viewer
