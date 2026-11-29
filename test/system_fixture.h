#pragma once

/**
 * @file system_fixture.h
 * @brief P8.1 集成测试夹具：合成帧源、假提取器、可跑通全链路的短序列。
 *
 * ## 为什么必须自己实现 `FrameSource` 与 `FeatureExtractor`
 * P8.1 的两条验收之一就是「模块之间只通过抽象接口交互（换 FakeExtractor 能跑）」。
 * 如果测试直接开一个 TUM 数据集，那验证的是「某一版数据能跑」，换机器、换环境就
 * 失效；而换成实现抽象接口的合成件，验证的才是「编排层没有偷偷依赖具体实现」。
 *
 * ## 为什么合成序列要沿一条直线平移
 * 跟踪靠恒速模型外推 + 搜索窗，匀速直线运动是最容易满足它的场景；而这里要测的
 * 是编排顺序与模块接线，不是精度上限。用匀速直线能让「应当一直跟踪成功」成为一个
 * 干净、可断言的期望——任何一帧失败都说明接线错了，而不是参数没调好。
 *
 * ## 为什么假提取器按整块像素网格撒点
 * `System` 只在 `trackRgbd` 里调一次 `extract`，之后不再做特征层面的二次加工；
 * 因此提取器只要能给出「确定性、可重复、带正确 bearing 与深度」的特征即可。
 * 网格撒点保证相邻帧的同一格落在同一个世界点上（相机只平移，格点固定在图像上，
 * 世界点按深度反算），匹配关系天然稳定。
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include "camera/camera.h"
#include "camera/pinhole_rgbd_camera.h"
#include "features/feature_extractor.h"
#include "io/frame.h"
#include "io/frame_source.h"
#include "io/settings.h"
#include "mapping_fixture.h"
#include "optimizer_scene.h"
#include "synthetic_geometry.h"
#include "system/system.h"
#include "tracker_fixture.h"
#include "utils/se3.h"

namespace sfc_slam::test {

/// 一帧合成 RGB-D：图像只在需要的地方非空（`System` 不读像素，只把它转给提取器）。
inline io::Frame makeSyntheticFrame(double timestamp) {
  io::Frame frame;
  frame.timestamp = timestamp;
  frame.color = cv::Mat::zeros(8, 8, CV_8UC3);
  frame.depthMeters = cv::Mat::zeros(8, 8, CV_32FC1);
  return frame;
}

/**
 * @brief 按给定序列回放的帧源。
 *
 * `size()` 返回剩余帧数（不是总数）：`System` 用它打一行日志，剩余数更接近
 * 「这轮还能处理多少」。`name()` 固定为 `synthetic`，便于在日志里分辨。
 */
class ReplayFrameSource final : public io::FrameSource {
 public:
  explicit ReplayFrameSource(std::vector<io::Frame> frames) : mFrames(std::move(frames)) {}

  [[nodiscard]] std::optional<io::Frame> next() override {
    if (mIndex >= mFrames.size()) {
      return std::nullopt;
    }
    return mFrames[mIndex++];
  }

  [[nodiscard]] bool isDone() const override { return mIndex >= mFrames.size(); }

  [[nodiscard]] std::size_t size() const override { return mFrames.size() - mIndex; }

  [[nodiscard]] std::string name() const override { return "synthetic"; }

 private:
  std::vector<io::Frame> mFrames;
  std::size_t mIndex = 0;
};

/// 永远返回空的可选值，用来验证「没有帧了」这条路径。
class EmptyFrameSource final : public io::FrameSource {
 public:
  [[nodiscard]] std::optional<io::Frame> next() override { return std::nullopt; }
  [[nodiscard]] bool isDone() const override { return true; }
  [[nodiscard]] std::size_t size() const override { return 0; }
  [[nodiscard]] std::string name() const override { return "empty"; }
};

/**
 * @brief 假提取器：按调用次序逐帧返回预设特征。
 *
 * 不读图像（合成场景里彩色图是全零），因此每次 `extract` 只是把下一份预设特征
 * 交出去。这层替换要验证的是「编排层只依赖抽象接口」，不是提取质量。
 *
 * 帧数用尽后返回空特征集——这正好覆盖「提取为空」那条失败分支，也避免测试
 * 因为多调了一次而读到悬空数据。
 */
class SequenceExtractor final : public features::FeatureExtractor {
 public:
  explicit SequenceExtractor(std::vector<features::Features> frames)
      : mFrames(std::move(frames)) {}

  [[nodiscard]] features::Features extract(const cv::Mat& image, const cv::Mat& mask) const override {
    static_cast<void>(image);
    static_cast<void>(mask);
    if (mIndex >= mFrames.size()) {
      return {};
    }
    return mFrames[mIndex++];
  }

  [[nodiscard]] const char* name() const override { return "sequence"; }

  /// 已被调用的次数，用来断言「空帧不触发提取」这类行为。
  [[nodiscard]] std::size_t callCount() const { return mIndex; }

 private:
  std::vector<features::Features> mFrames;
  mutable std::size_t mIndex = 0;
};

/// 提供一个空的提取器（模拟「这一帧什么都没提取到」）。
class EmptyExtractor final : public features::FeatureExtractor {
 public:
  [[nodiscard]] features::Features extract(const cv::Mat& image, const cv::Mat& mask) const override {
    static_cast<void>(image);
    static_cast<void>(mask);
    return {};
  }
  [[nodiscard]] const char* name() const override { return "empty"; }
};

/**
 * @brief 一份可用于 `System` 的配置：TUM 内参 + 收紧的阈值。
 *
 * 数据集路径留空——注入帧源之后 `System` 不会碰磁盘，路径写不存在的目录反而会
 * 掩盖「是否真的没去打开文件」这类回归。
 */
inline io::Settings syntheticSettings() {
  io::Settings settings;
  settings.camera.type = "PinholeRGBD";
  settings.camera.intrinsics = tumIntrinsics();
  settings.camera.depthScale = 5000.0;
  settings.camera.depthMin = 0.1;
  settings.camera.depthMax = 10.0;
  settings.camera.fps = 30.0;

  // 单测场景只有十几个特征：把内点下限降下来，否则每帧都判「内点不足」，
  // 测的就不是编排而是阈值。
  settings.tracking.minInliers = 8;
  settings.tracking.minFramesBetweenKeyFrames = 1;
  // 强制插帧间隔压到 2：序列只有 6 帧，用默认 30 永远触发不了 c1b，
  // 而「跟踪健康时靠强制上限插帧」正是这条 fixture 要验证的路径之一。
  settings.tracking.maxFramesBetweenKeyFrames = 2;
  settings.tracking.keyFrameMaxTrackedRatio = 0.5;
  settings.tracking.keyFrameMinInlierRatio = 0.2;

  settings.localMapping.minObservations = 1;  // RGB-D：深度点单观测是设计形态
  // 阈值取 1.0：剔除判据是「比例严格大于阈值」，取 1.0 即永不摘关键帧。
  // 这样集成测试才能断言「插入了几帧，地图里就有几帧」，而剔除规则本身
  // 由 test_local_culling 系列逐条覆盖（两件事分开测，改一处不会连累另一处）。
  settings.localMapping.redundantKeyFrameRatio = 1.0;

  settings.optimization.maxIterations = 10;
  settings.optimization.verbose = false;

  settings.dataSource.type = "TUM_RGBD";
  settings.dataSource.datasetPath = "";
  settings.dataSource.associationsFile = "";
  settings.dataSource.throttle = false;

  settings.output.trajectoryPath = "";
  settings.output.logPath = "";
  settings.output.logLevel = "error";
  return settings;
}

/// 一条合成序列：位姿真值、世界点、每帧特征与每帧深度图。
struct SyntheticSequence {
  std::vector<utils::Mat4> poses;
  std::vector<Eigen::Vector3d> points;
  std::vector<features::Features> features;
  /// 与 `features[f]` 同序：第 f 帧第 i 个特征看到的是 `points[pointIndices[f][i]]`。
  std::vector<std::vector<std::size_t>> pointIndices;
  std::vector<cv::Mat> depthImages;
  /// 首帧就有深度的点数：初始化只用这些建初始地图。
  std::size_t initialPointCount = 0;
};

/**
 * @brief 造一条相机沿 x 轴匀速平移、可被完整跟踪的合成序列。
 *
 * ## 点为什么分两组
 * 首帧初始化只能建出「首帧深度图里有值的点」。除此之外还需要验证「三角化真的
 * 产出新点」这条路径，否则局部建图里最关键的一步在集成测试里从来没被执行过。
 *
 * 做法是：**所有点在所有帧都可见、都能被特征匹配到**，但只给前
 * `initialPointCount` 个点在**首帧**写入深度值。于是：
 * - 首帧初始化 → 只建出前 `initialPointCount` 个地图点；
 * - 跟踪第 2 帧起 → 全部点的特征都在，但后半部分暂时没有地图点（跟踪只用到有的那些）；
 * - 插入第二个关键帧 → 后半部分点的种子深度来自新帧、伙伴帧（首帧）看到同一
 *   特征但那里没有地图点，三角化顺利建出新点。
 *
 * 之所以不用「后期点在前几帧不可见」来制造同样的效果：相机一走，点就会进出画面，
 * 可见性要逐帧试凑，改一个参数整条序列就崩；而「可见但首帧没深度」在几何上是
 * 恒成立的，与帧数、步长都无关。
 *
 * ## 逐点约束
 * 每个候选点必须在**每一帧**都投到图内且距边界 20 像素以上，并且在每一帧都不与
 * 已收下的点落在同一个整数像素上（一个像素只能有一个深度，共用会让读回的深度
 * 属于另一个点）。
 *
 * @param stepMeters 每帧沿 x 轴的位移。取 0.05 米是算过的：3 米深处约 8.6 像素，
 *        既落在跟踪的 20 像素搜索窗内，又让两帧基线的视差（约 1.9°）高过
 *        三角化的 1° 下限。
 */
inline SyntheticSequence makeSyntheticSequence(const camera::Camera& camera, std::size_t frameCount,
                                               double stepMeters,
                                               std::size_t initialPointCount,
                                               std::size_t deferredPointCount) {
  SyntheticSequence sequence;
  sequence.initialPointCount = initialPointCount;
  const camera::CameraIntrinsics& intrinsics = camera.intrinsics();

  for (std::size_t frame = 0; frame < frameCount; ++frame) {
    sequence.poses.push_back(makePose(
        0.0, 0.0, 0.0, Eigen::Vector3d(stepMeters * static_cast<double>(frame), 0.0, 0.0)));
    sequence.features.emplace_back();
    sequence.pointIndices.emplace_back();
    sequence.depthImages.push_back(cv::Mat::zeros(intrinsics.height, intrinsics.width, CV_32FC1));
  }

  std::vector<std::set<std::pair<int, int>>> occupied(frameCount);
  std::vector<std::vector<cv::Mat>> descriptors(frameCount);

  const std::size_t totalPoints = initialPointCount + deferredPointCount;
  const std::size_t attemptLimit = totalPoints * 40;
  DeterministicRandom random(777001u);

  for (std::size_t attempt = 0; attempt < attemptLimit && sequence.points.size() < totalPoints;
       ++attempt) {
    const bool hasInitialDepth = sequence.points.size() < initialPointCount;
    const Eigen::Vector3d pointCamera(1.1 * random.symmetric(), 0.9 * random.symmetric(),
                                      2.75 + 1.25 * random.symmetric());
    const Eigen::Vector3d pointWorld = toWorld(sequence.poses.front(), pointCamera);

    // 先在临时表里算好每帧的像素，确认全帧可见且无碰撞再落盘，避免收一半留下来。
    std::vector<std::pair<int, int>> cells(frameCount);
    std::vector<Eigen::Vector2d> pixels(frameCount);
    bool accepted = true;
    for (std::size_t frame = 0; frame < frameCount; ++frame) {
      if (!projectsWithMargin(camera, sequence.poses[frame], pointWorld, 20.0)) {
        accepted = false;
        break;
      }
      const std::optional<Eigen::Vector2d> pixel =
          projectPixel(camera, sequence.poses[frame], pointWorld);
      if (!pixel.has_value()) {
        accepted = false;
        break;
      }
      const auto cell = std::make_pair(static_cast<int>(std::lround(pixel->y())),
                                       static_cast<int>(std::lround(pixel->x())));
      if (occupied[frame].count(cell) != 0) {
        accepted = false;
        break;
      }
      cells[frame] = cell;
      pixels[frame] = *pixel;
    }
    if (!accepted) {
      continue;
    }

    // 只有「首帧有深度」那组才在首帧写深度；其余帧一律写，保证每个点的种子与验证
    // 深度都来自真实几何。
    const std::size_t pointIndex = sequence.points.size();
    for (std::size_t frame = 0; frame < frameCount; ++frame) {
      const std::optional<camera::Point3> ray = camera.unproject(pixels[frame]);
      if (!ray.has_value()) {
        accepted = false;
        break;
      }
      const double depth = toCamera(sequence.poses[frame], pointWorld).z();
      if (!(depth > 0.0)) {
        accepted = false;
        break;
      }

      features::KeyPoint keyPoint;
      keyPoint.pixel = pixels[frame];
      keyPoint.bearing = *ray;
      sequence.features[frame].keyPoints.push_back(keyPoint);
      sequence.pointIndices[frame].push_back(pointIndex);
      descriptors[frame].push_back(descriptorRow(pointIndex));
      occupied[frame].insert(cells[frame]);

      if (frame == 0 && !hasInitialDepth) {
        continue;
      }
      sequence.depthImages[frame].at<float>(cells[frame].first, cells[frame].second) =
          static_cast<float>(depth);
    }
    if (accepted) {
      sequence.points.push_back(pointWorld);
    }
  }

  for (std::size_t frame = 0; frame < frameCount; ++frame) {
    const auto& rows = descriptors[frame];
    cv::Mat rowsMat(static_cast<int>(rows.size()), kDescriptorBytes, CV_8U);
    for (std::size_t index = 0; index < rows.size(); ++index) {
      rows[index].copyTo(rowsMat.row(static_cast<int>(index)));
    }
    sequence.features[frame].descriptors = rowsMat;
  }
  return sequence;
}

/// 把序列转成按序回放的帧列表（彩色图全零，`System` 只把它转给提取器）。
inline std::vector<io::Frame> makeSyntheticFrames(const SyntheticSequence& sequence) {
  std::vector<io::Frame> frames;
  frames.reserve(sequence.poses.size());
  for (std::size_t frame = 0; frame < sequence.poses.size(); ++frame) {
    io::Frame item;
    item.timestamp = 0.1 * static_cast<double>(frame);
    item.color = cv::Mat::zeros(8, 8, CV_8UC3);
    item.depthMeters = sequence.depthImages[frame];
    frames.push_back(std::move(item));
  }
  return frames;
}

/// 把整条序列的特征打包成 `SequenceExtractor` 需要的列表。
inline std::vector<features::Features> makeFeatureSequence(const SyntheticSequence& sequence) {
  return sequence.features;
}

}  // namespace sfc_slam::test
