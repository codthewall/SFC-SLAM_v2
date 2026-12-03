#pragma once

/**
 * @file tum_dataset.h
 * @brief TUM RGB-D 数据集的**随机访问**视图，供查看器逐帧驱动与回放使用。
 *
 * ## 为什么需要它
 * `TumRgbdSource` 是「顺序消费一次」的帧源：接口里只有 `next()`，没有回退，也
 * 问不到「第 N 帧的时间戳」（交接 §6.2）。查看器要做的三件事——先显示「共 N 帧」、
 * 跳到第 N 帧、拖回第 300 帧——一个只能前进的游标都给不了。
 *
 * ## 为什么不复制一份读取代码
 * 打开数据集这条路径上有四件事必须两边完全一致：配对来源（`associations.txt` 还是
 * `rgb.txt`+`depth.txt` 自动配对）、配对容差、深度量化系数与量程、以及「深度按
 * `IMREAD_UNCHANGED` 读、再换成米制」。任何一处走岔，症状都是「查看器里看到的第
 * 42 帧」和「跑批时第 42 帧」不是同一张图——而这在结果上只表现为「调参数时数字
 * 对不上」。因此本文件把这三段实现提升为共享函数，`TumRgbdSource` 与 `TumDataset`
 * 都只做「调用 + 游标」。
 *
 * 这几个自由函数对外可见的唯一理由就是上面这条：它们没有独立语义，不要被其它
 * 模块直接调用。
 */

#include <atomic>
#include <cstddef>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "io/frame.h"
#include "io/frame_source.h"

namespace sfc_slam::io {

/**
 * @brief 一对配对帧对应的两个磁盘文件（已解析成绝对路径）。
 */
struct TumFrameFiles {
  std::filesystem::path color;
  std::filesystem::path depth;
};

/**
 * @brief 校验数据集配置里与读取相关的字段。
 *
 * 覆盖：`datasetPath` 非空且是目录、`depthScale > 0`、`depthScaleCorrection > 0`、
 * `depthMax > depthMin`。返回空列表表示通过。
 *
 * 之所以在「打开数据集」这一层就校验深度参数：它们是换算米制的直接输入，错了
 * 后面每一帧的深度都是错的，而错在轨迹上只表现为「精度莫名其妙地差」。
 */
[[nodiscard]] FrameSourceErrors validateTumSourceConfig(const TumRgbdSourceConfig& config);

/**
 * @brief 把配置解析成有序的配对列表。
 *
 * `associationsFile` 非空时完全以它为准（不再自动配对——混用两种来源会让
 * 「为什么这一帧没跑」无法追查）；否则读 `rgb.txt` + `depth.txt` 按时间戳配对。
 *
 * @return 成功时按 RGB 时间戳升序的配对；失败时返回错误列表（含字段名与行号）。
 */
[[nodiscard]] std::variant<std::vector<FramePair>, FrameSourceErrors> resolveTumPairs(
    const TumRgbdSourceConfig& config);

/**
 * @brief 把一对配对的相对路径解析成磁盘绝对路径。
 *
 * 路径本身是相对数据集根目录时拼接根目录；已经是绝对路径则原样返回。
 */
[[nodiscard]] TumFrameFiles resolveTumFrameFiles(const std::string& datasetPath,
                                                 const FramePair& pair);

/**
 * @brief 读一对配对帧，换算成米制。
 *
 * @return 成功时返回帧；彩色图或深度图任一读不到时返回 `std::nullopt`。
 *
 * 刻意不抛异常也不在这里记日志：读取失败是「这一帧不可用」这种正常状态，调用方
 * 才有资格决定是跳过（`TumRgbdSource` 累加跳过计数）还是提示用户（查看器把该帧
 * 标红并允许继续翻页）。
 */
[[nodiscard]] std::optional<Frame> loadTumFrame(const TumRgbdSourceConfig& config,
                                                const FramePair& pair);

/**
 * @brief TUM RGB-D 数据集的随机访问视图。
 *
 * 生命周期与线程模型：`open()` 时一次性解析配对表（只读文件文本），此后所有读取
 * 都是 `const` 且不共享游标——同一个实例可以被多个线程同时 `frameAt()`（查看器
 * 的前台预取线程与播放线程各读各的）。实例本身不是线程安全的**构造**对象：
 * 不要一边 `open()` 一边读。
 */
class TumDataset final {
 public:
  /**
   * @brief 打开数据集。
   * @return 成功时返回数据集；失败时返回全部错误（可一次看到多个字段的问题）。
   */
  [[nodiscard]] static std::variant<std::unique_ptr<TumDataset>, FrameSourceErrors> open(
      const TumRgbdSourceConfig& config);

  /// 可读帧数（配对成功的对数，含读取时可能失败的那些）。
  [[nodiscard]] std::size_t size() const { return mPairs.size(); }

  /**
   * @brief 第 `index` 帧的时间戳（秒），供播放条只取时间戳时省一次解码。
   * @return 时间戳；`index` 越界时返回 `std::nullopt`（不抛异常）。
   */
  [[nodiscard]] std::optional<double> timestampAt(std::size_t index) const;

  /**
   * @brief 读第 `index` 帧。
   * @return 该帧；`index` 越界或文件读不到时返回 `std::nullopt`。
   */
  [[nodiscard]] std::optional<Frame> frameAt(std::size_t index) const;

  /// 配对表（只读，按 RGB 时间戳升序）。查看器用它显示帧文件名。
  [[nodiscard]] const std::vector<FramePair>& pairs() const { return mPairs; }

  /**
   * @brief 累计解码失败次数：`frameAt()` 返回 `nullopt` 时自增。
   *
   * 计的是**本实例被问过多少次坏帧**，不是「数据集里有几个坏帧」——同一帧取两次
   * 会记两次。查看器拿它做「这次回放跳过了 N 帧」的提示，所以重复计两次反而是对的：
   * 它反映的是用户实际遇到的空图次数。
   *
   * 这个计数器是 `mutable std::atomic`，`frameAt()` 仍可多线程并发调用；它是唯一
   * 被写的东西，不参与任何返回值计算，因此不违反「无状态、可并发」的承诺。
   */
  [[nodiscard]] std::size_t skippedFrames() const;

  /// 人类可读的名称，用于日志与窗口标题。
  [[nodiscard]] std::string name() const;

 private:
  TumDataset(TumRgbdSourceConfig config, std::vector<FramePair> pairs);

  TumRgbdSourceConfig mConfig;
  std::vector<FramePair> mPairs;
  mutable std::atomic<std::size_t> mSkippedFrames{0};
};

}  // namespace sfc_slam::io
