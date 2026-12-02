#include "features/orb_extractor.h"

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>
#include <spdlog/spdlog.h>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace sfc_slam::features {

namespace {

/**
 * @brief 就地把选定角点的坐标精化到亚像素（`cv::cornerSubPix`）。
 *
 * 只动 `pt`，不动 `octave` / `angle` / `size`：描述子已经按原始位置算好，这里改的是
 * 「这个角点到底在哪个连续坐标上」。
 *
 * @param gray 灰度图（CV_8U）。
 * @param keyPoints ORB 检出的全部关键点，就地修改。
 * @param indices 需要精化的下标（已过均匀化，只对留下来的点做）。
 * @param window 邻域半径（像素），必须为正。
 */
void refineSubpixel(const cv::Mat& gray, std::vector<cv::KeyPoint>& keyPoints,
                    const std::vector<int>& indices, int window) {
  // 只精化第 0 层：更高层的角点是在降采样图上检出的，整数坐标映射回基准图后本来就可能
  // 偏出几个像素（实测第 2 层以上常常偏 3 px），在基准图上做 cornerSubPix 等于把「层间
  // 量化误差」和「亚像素误差」混在一起，收益说不清。
  std::vector<int> targets;
  targets.reserve(indices.size());
  for (const int index : indices) {
    if (keyPoints[static_cast<std::size_t>(index)].octave == 0) {
      targets.push_back(index);
    }
  }
  if (targets.empty()) {
    return;
  }
  // Debug 构建的 OpenCV 不接受 vector<KeyPoint>（KeyPoint 不是 Mat 元素类型，
  // debug_build_guard 会在编译期拒绝），先转成点集再精化。
  std::vector<cv::Point2f> points;
  points.reserve(targets.size());
  for (const int index : targets) {
    points.push_back(keyPoints[static_cast<std::size_t>(index)].pt);
  }
  // 迭代条件与 OpenCV 官方示例同量级：0.01 px 或 20 次迭代，实际通常 3–5 次收敛。
  const cv::TermCriteria criteria(cv::TermCriteria::EPS | cv::TermCriteria::MAX_ITER, 20, 0.01);
  cv::cornerSubPix(gray, points, cv::Size(window, window), cv::Size(-1, -1), criteria);
  // 位移上限保护：精化是「把点对齐到亚像素」，不是「换一个角点」。图上有成片强角点时
  // cornerSubPix 偶尔会翻到相邻角点上，那种位移会把描述子与坐标拆开，绝不采纳。
  constexpr double kMaxShiftPixels = 1.0;
  std::size_t accepted = 0;
  std::size_t rejected = 0;
  double totalShift = 0.0;
  for (std::size_t position = 0; position < targets.size(); ++position) {
    const cv::Point2f original = keyPoints[static_cast<std::size_t>(targets[position])].pt;
    const cv::Point2f refined = points[position];
    const double shift = std::hypot(refined.x - original.x, refined.y - original.y);
    totalShift += shift;
    if (shift <= kMaxShiftPixels) {
      keyPoints[static_cast<std::size_t>(targets[position])].pt = refined;
      ++accepted;
    } else {
      ++rejected;
    }
  }
  spdlog::debug("亚像素精化：精化 {}/{}，平均位移 {:.3f} px，超限丢弃 {}", accepted, targets.size(),
                targets.empty() ? 0.0 : totalShift / static_cast<double>(targets.size()), rejected);
}
/// 校验配置，非法参数抛 std::invalid_argument 并说明原因。
void validateConfig(const OrbExtractorConfig& config) {
  if (config.nFeatures <= 0) {
    throw std::invalid_argument("OrbExtractor: nFeatures 必须为正，当前 " +
                                std::to_string(config.nFeatures));
  }
  if (config.nLevels <= 0) {
    throw std::invalid_argument("OrbExtractor: nLevels 必须为正，当前 " +
                                std::to_string(config.nLevels));
  }
  if (!(config.scaleFactor > 1.0)) {
    throw std::invalid_argument("OrbExtractor: scaleFactor 必须 > 1，当前 " +
                                std::to_string(config.scaleFactor));
  }
  if (config.fastThreshold <= 0) {
    throw std::invalid_argument("OrbExtractor: fastThreshold 必须为正，当前 " +
                                std::to_string(config.fastThreshold));
  }
  if (config.patchSize % 2 == 0) {
    throw std::invalid_argument("OrbExtractor: patchSize 必须为奇数，当前 " +
                                std::to_string(config.patchSize));
  }
  if (config.oversampleFactor <= 0) {
    throw std::invalid_argument("OrbExtractor: oversampleFactor 必须为正，当前 " +
                                std::to_string(config.oversampleFactor));
  }
  // 降级阈值必须为正且不高于主阈值：比主阈值还高就不是「降级」，
  // 而是悄悄换了另一套更强的提取策略，调参时会得到反直觉的结果。
  if (config.relaxedFastThreshold <= 0) {
    throw std::invalid_argument("OrbExtractor: relaxedFastThreshold 必须为正，当前 " +
                                std::to_string(config.relaxedFastThreshold));
  }
  if (config.relaxedFastThreshold > config.fastThreshold) {
    throw std::invalid_argument("OrbExtractor: relaxedFastThreshold(" +
                                std::to_string(config.relaxedFastThreshold) +
                                ") 不应高于 fastThreshold(" + std::to_string(config.fastThreshold) +
                                ")：降级阈值只能更宽松");
  }
}

/// 把输入图规整成单通道 8 位灰度图；无法转换时返回空矩阵。
cv::Mat toGray(const cv::Mat& image) {
  if (image.empty()) {
    return {};
  }
  if (image.type() == CV_8UC1) {
    return image;
  }
  cv::Mat gray;
  if (image.channels() == 3) {
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
  } else if (image.channels() == 4) {
    cv::cvtColor(image, gray, cv::COLOR_BGRA2GRAY);
  } else {
    return {};
  }
  return gray;
}

}  // namespace

OrbExtractor::OrbExtractor(const camera::Camera& camera, OrbExtractorConfig config)
    : mCamera(camera), mConfig(config) {
  validateConfig(mConfig);
  mOrb = cv::ORB::create(
      /*nfeatures=*/mConfig.nFeatures * mConfig.oversampleFactor,
      /*scaleFactor=*/static_cast<float>(mConfig.scaleFactor),
      /*nlevels=*/mConfig.nLevels,
      /*edgeThreshold=*/mConfig.edgeThreshold,
      /*firstLevel=*/0,
      /*WTA_K=*/2,
      /*scoreType=*/cv::ORB::HARRIS_SCORE,
      /*patchSize=*/mConfig.patchSize,
      /*fastThreshold=*/mConfig.fastThreshold);
}

std::vector<int> OrbExtractor::selectUniformly(const std::vector<cv::KeyPoint>& keyPoints,
                                               int cellSize, int target,
                                               const cv::Size& imageSize) {
  if (target <= 0 || keyPoints.empty() || imageSize.width <= 0 || imageSize.height <= 0) {
    return {};
  }

  // 网格退化时直接按响应值取前 target 个。
  if (cellSize <= 0) {
    std::vector<int> indices(keyPoints.size());
    for (std::size_t i = 0; i < indices.size(); ++i) {
      indices[i] = static_cast<int>(i);
    }
    std::stable_sort(indices.begin(), indices.end(), [&keyPoints](int lhs, int rhs) {
      return keyPoints[static_cast<std::size_t>(lhs)].response >
             keyPoints[static_cast<std::size_t>(rhs)].response;
    });
    if (static_cast<int>(indices.size()) > target) {
      indices.resize(static_cast<std::size_t>(target));
    }
    std::sort(indices.begin(), indices.end());
    return indices;
  }

  const int columns = std::max(1, imageSize.width / cellSize);
  const int rows = std::max(1, imageSize.height / cellSize);

  // 每个网格内按响应值降序排好，轮询时每格依次取最优的那个点。
  std::unordered_map<int, std::vector<int>> cells;
  cells.reserve(keyPoints.size());
  for (std::size_t i = 0; i < keyPoints.size(); ++i) {
    const cv::KeyPoint& keyPoint = keyPoints[i];
    const int column = std::clamp(static_cast<int>(keyPoint.pt.x) / cellSize, 0, columns - 1);
    const int row = std::clamp(static_cast<int>(keyPoint.pt.y) / cellSize, 0, rows - 1);
    cells[row * columns + column].push_back(static_cast<int>(i));
  }

  for (auto& [cellIndex, members] : cells) {
    static_cast<void>(cellIndex);
    std::stable_sort(members.begin(), members.end(), [&keyPoints](int lhs, int rhs) {
      return keyPoints[static_cast<std::size_t>(lhs)].response >
             keyPoints[static_cast<std::size_t>(rhs)].response;
    });
  }

  // 轮询：第 round 轮从每个非空网格取第 round 优的点，直到凑够 target。
  // 这样纹理丰富区与贫瘠区以相同权重参与，避免所有点挤在一处。
  std::vector<int> selected;
  selected.reserve(static_cast<std::size_t>(target));
  for (int round = 0; static_cast<int>(selected.size()) < target; ++round) {
    bool pickedAny = false;
    for (int cellIndex = 0; cellIndex < rows * columns; ++cellIndex) {
      const auto iterator = cells.find(cellIndex);
      if (iterator == cells.end()) {
        continue;
      }
      const std::vector<int>& members = iterator->second;
      if (static_cast<std::size_t>(round) >= members.size()) {
        continue;
      }
      selected.push_back(members[static_cast<std::size_t>(round)]);
      pickedAny = true;
      if (static_cast<int>(selected.size()) >= target) {
        break;
      }
    }
    if (!pickedAny) {
      break;  // 所有网格都取完了，点数不足 target 是数据本身的问题
    }
  }

  std::sort(selected.begin(), selected.end());
  return selected;
}

Features OrbExtractor::extract(const cv::Mat& image, const cv::Mat& mask) const {
  return extractWith(mOrb, image, mask);
}

Features OrbExtractor::extractRelaxed(const cv::Mat& image, const cv::Mat& mask) const {
  if (!mRelaxedOrb) {
    mRelaxedOrb = cv::ORB::create(
        /*nfeatures=*/mConfig.nFeatures * mConfig.oversampleFactor,
        /*scaleFactor=*/static_cast<float>(mConfig.scaleFactor),
        /*nlevels=*/mConfig.nLevels,
        /*edgeThreshold=*/mConfig.edgeThreshold,
        /*firstLevel=*/0,
        /*WTA_K=*/2,
        /*scoreType=*/cv::ORB::HARRIS_SCORE,
        /*patchSize=*/mConfig.patchSize,
        /*fastThreshold=*/mConfig.relaxedFastThreshold);
  }
  return extractWith(mRelaxedOrb, image, mask);
}

Features OrbExtractor::extractWith(const cv::Ptr<cv::ORB>& orb, const cv::Mat& image,
                                   const cv::Mat& mask) const {
  const cv::Mat gray = toGray(image);
  if (gray.empty() || !orb) {
    return {};
  }

  std::vector<cv::KeyPoint> detectedKeyPoints;
  cv::Mat detectedDescriptors;
  // 检出与描述子分两步：亚像素精化必须在「算描述子之前」完成，否则描述子是按旧坐标的
  // 像素块算出来的，会和坐标对不上（实测那样做 400 帧 ATE 反而 +3.3%）。
  orb->detect(gray, detectedKeyPoints, mask);

  if (detectedKeyPoints.empty()) {
    return {};
  }

  // 精化必须在 compute 之前、且对全部角点做：compute 会按图像边界自己丢掉一部分点
  // （行长与输入不再一一对应），所以不能「先均匀化选子集再精化」——那样下标会错位。
  if (mConfig.subpixelRefineWindow > 0) {
    std::vector<int> allIndices(detectedKeyPoints.size());
    for (std::size_t index = 0; index < allIndices.size(); ++index) {
      allIndices[index] = static_cast<int>(index);
    }
    refineSubpixel(gray, detectedKeyPoints, allIndices, mConfig.subpixelRefineWindow);
  }
  // 精化之后再算描述子：角点坐标是描述子采样的中心，两者必须是同一个位置。
  orb->compute(gray, detectedKeyPoints, detectedDescriptors);
  if (detectedDescriptors.empty() ||
      detectedDescriptors.rows != static_cast<int>(detectedKeyPoints.size())) {
    spdlog::warn("ORB 描述子行数 {} 与角点数 {} 不一致，本帧特征作废", detectedDescriptors.rows,
                 detectedKeyPoints.size());
    return {};
  }

  const std::vector<int> selected =
      selectUniformly(detectedKeyPoints, mConfig.gridCellSize, mConfig.nFeatures, gray.size());

  // 先把候选点算成 KeyPoint 并顺手丢掉落在畸变有效域外的点，
  // 再一次性把描述子搬过来 —— 保证关键点与描述子严格一一对应。
  std::vector<KeyPoint> keptKeyPoints;
  std::vector<int> keptSourceRows;
  keptKeyPoints.reserve(selected.size());
  keptSourceRows.reserve(selected.size());

  for (const int index : selected) {
    const cv::KeyPoint& keyPoint = detectedKeyPoints[static_cast<std::size_t>(index)];
    const Pixel pixel(static_cast<double>(keyPoint.pt.x), static_cast<double>(keyPoint.pt.y));

    // 提取阶段就换算出射线方向：跟踪与三角化都要用它，
    // 每个特征点在这里算一次，比在每帧跟踪时重复迭代去畸变便宜得多。
    const std::optional<camera::Point3> bearing = mCamera.unproject(pixel);
    if (!bearing.has_value()) {
      continue;  // 超出畸变有效域或图像范围，该角点无法可靠反投影
    }

    KeyPoint result;
    result.pixel = pixel;
    result.level = keyPoint.octave;
    // ORB 的 size 是描述子采样窗口边长，除以 patchSize 得到该层的相对尺度。
    result.scale = std::pow(mConfig.scaleFactor, keyPoint.octave);
    result.bearing = bearing.value();

    keptKeyPoints.push_back(result);
    keptSourceRows.push_back(index);
  }

  if (keptKeyPoints.empty()) {
    return {};
  }

  Features features;
  features.keyPoints = std::move(keptKeyPoints);
  features.descriptors.create(static_cast<int>(keptSourceRows.size()), kDescriptorBytes, CV_8U);
  for (std::size_t row = 0; row < keptSourceRows.size(); ++row) {
    detectedDescriptors.row(keptSourceRows[row])
        .copyTo(features.descriptors.row(static_cast<int>(row)));
  }

  return features;
}

}  // namespace sfc_slam::features
