#pragma once

/**
 * @file frame_source.h
 * @brief 数据源抽象与 TUM RGB-D 数据集的读取、时间戳配对。
 *
 * 分层：`associateByTimestamp` 是纯函数（不做任何文件 IO），配对策略可以在单测里
 * 穷举边界；`parseTimestampFile` / `parseAssociationsFile` 只负责文本解析；
 * `TumRgbdSource` 才碰磁盘上的图像。这样「配对算错」和「图读不到」是两类可分辨的
 * 失败，不会混成一个「跑出来轨迹不对」。
 */

#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "io/frame.h"

namespace sfc_slam::io {

/**
 * @brief 数据源构造或解析过程中的一条错误。
 */
struct FrameSourceError {
  /// 出错的配置字段或文件路径；为空表示整体性错误。
  std::string field;
  /// 人类可读的原因。
  std::string message;

  /// 拼成 `[field] message`；field 为空时只有 message。
  [[nodiscard]] std::string describe() const;
};

using FrameSourceErrors = std::vector<FrameSourceError>;

/**
 * @brief TUM 时间戳文件里的一行：时间戳 + 相对路径。
 */
struct TimestampedEntry {
  /// 采集时间戳（秒）。
  double timestamp = 0.0;
  /// 相对数据集根目录的路径，如 `rgb/1305031102.175304.png`。
  std::string relativePath;
};

/// 一组 RGB 与深度条目的配对。
using FramePair = std::pair<TimestampedEntry, TimestampedEntry>;

/**
 * @brief 解析 TUM 的 `rgb.txt` / `depth.txt`。
 *
 * 格式：忽略 `#` 开头的注释行；每行两个字段 `时间戳 相对路径`。
 *
 * @param path 文件路径。
 * @return 按文件内原始顺序的条目；失败时返回错误列表（含行号）。
 */
[[nodiscard]] std::variant<std::vector<TimestampedEntry>, FrameSourceErrors> parseTimestampFile(
    const std::string& path);

/**
 * @brief 解析 TUM 的 `associations.txt`。
 *
 * 格式：忽略 `#` 注释；每行四个字段 `rgb时间戳 rgb路径 depth时间戳 depth路径`。
 */
[[nodiscard]] std::variant<std::vector<FramePair>, FrameSourceErrors> parseAssociationsFile(
    const std::string& path);

/**
 * @brief 按最近时间戳把 RGB 与深度条目配成对。
 *
 * 策略（与 TUM 官方 `associate.py` 等价）：
 * 1. 枚举所有 `|t_rgb - t_depth| <= maxDifference` 的候选；
 * 2. 按差值升序贪心取用，每侧条目最多用一次；
 * 3. 结果按 RGB 时间戳升序返回。
 *
 * 不做「顺序扫描后指针不回退」的单遍配对：TUM 的 depth 流与 rgb 流时间戳互相
 * 交叉（depth 常比同序号 rgb 早 15ms），单遍配对会把已经跳过的条目永久丢弃，
 * 在起步/结尾几帧上少配好几对。
 *
 * @param rgb RGB 条目，调用方不必预排序。
 * @param depth 深度条目，调用方不必预排序。
 * @param maxDifference 允许的最大时间差（秒），TUM 官方脚本用 0.02。
 * @return 配对列表；输入为空或无满足条件的配对时返回空列表。
 * @throw std::invalid_argument maxDifference 为负。
 */
[[nodiscard]] std::vector<FramePair> associateByTimestamp(const std::vector<TimestampedEntry>& rgb,
                                                          const std::vector<TimestampedEntry>& depth,
                                                          double maxDifference);

/**
 * @brief 帧数据源抽象。
 *
 * 上层只依赖这个接口，因此后续接真实相机（RealSense / 播放 bag）时不必改跟踪流程。
 */
class FrameSource {
 public:
  virtual ~FrameSource() = default;

  /**
   * @brief 取下一帧。
   * @return 下一帧；已到末尾返回 `std::nullopt`。
   */
  [[nodiscard]] virtual std::optional<Frame> next() = 0;

  /// 是否已取完。
  [[nodiscard]] virtual bool isDone() const = 0;

  /// 总帧数（配对成功、准备读取的帧数）。
  [[nodiscard]] virtual std::size_t size() const = 0;

  /// 数据源名称，用于日志。
  [[nodiscard]] virtual std::string name() const = 0;
};

/**
 * @brief TUM RGB-D 数据源构造参数。
 */
struct TumRgbdSourceConfig {
  /// 数据集根目录（含 `rgb.txt` / `depth.txt` 或指定 associations 文件）。
  std::string datasetPath;
  /// 关联文件绝对路径或相对数据集根目录的路径；为空则用 rgb.txt + depth.txt 自动配对。
  std::string associationsFile;
  /// 深度量化系数，TUM 为 5000。
  double depthScale = 5000.0;
  /// 深度通道标定系数，乘在换算结果上（1.0 表示完全信任 `depthScale`）。
  double depthScaleCorrection = 1.0;
  /// 深度有效下限（米）。
  double depthMin = 0.1;
  /// 深度有效上限（米）。
  double depthMax = 10.0;
  /// 自动配对时允许的最大时间差（秒）。
  double maxAssociationDifference = 0.02;
  /// 是否按时间戳节流（离线播放模拟实时），单测里应保持关闭。
  bool throttle = false;
};

/**
 * @brief TUM RGB-D 数据集帧源。
 *
 * 读取失败的文件不中断整个序列：跳过该帧、累加 `skippedFrames()`。理由是数据集里
 * 偶发一张损坏的 PNG 不该让整条轨迹作废，但跳过多少帧必须可查——静默跳过会让人
 * 误以为「这一段本来就没数据」。
 */
class TumRgbdSource final : public FrameSource {
 public:
  /**
   * @brief 打开数据集。
   * @return 成功时返回帧源；失败时返回全部错误（路径不存在、文件缺失、解析失败等）。
   */
  [[nodiscard]] static std::variant<std::unique_ptr<TumRgbdSource>, FrameSourceErrors> open(
      const TumRgbdSourceConfig& config);

  [[nodiscard]] std::optional<Frame> next() override;
  [[nodiscard]] bool isDone() const override;
  [[nodiscard]] std::size_t size() const override;
  [[nodiscard]] std::string name() const override;

  /// 因文件读取失败被跳过的帧数。
  [[nodiscard]] std::size_t skippedFrames() const { return mSkippedFrames; }

  /// 只用于单测：已配对条目一览。
  [[nodiscard]] const std::vector<FramePair>& pairs() const { return mPairs; }

 private:
  TumRgbdSource(TumRgbdSourceConfig config, std::vector<FramePair> pairs);

  TumRgbdSourceConfig mConfig;
  std::vector<FramePair> mPairs;
  std::size_t mIndex = 0;
  std::size_t mSkippedFrames = 0;
  double mPreviousTimestamp = 0.0;
};

}  // namespace sfc_slam::io
