/**
 * @file loop_detector.cpp
 * @brief 闭环检测：空间邻近选候选 + 描述子比值匹配 + PnP 几何校验。
 *
 * 三段各有各的失败模式，因此判定顺序固定：距离筛选便宜但宽，描述子匹配可以
 * 剔除无关帧，PnP 贵但能给出位姿并剔除离群。任何一段放宽都会让错误候选走到
 * 下一段，而错误候选一旦被当成闭环接受，代价是把整张地图拧向错误方向。
 */

#include "mapping/loop_detector.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <utility>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <spdlog/spdlog.h>

#include "camera/camera.h"
#include "features/feature_extractor.h"
#include "map/key_frame.h"
#include "map/map.h"
#include "map/map_point.h"
#include "utils/se3.h"

namespace sfc_slam::mapping {
namespace {

/// 一条描述子匹配：候选帧特征下标 → 当前帧特征下标。
struct Match {
  std::size_t candidateIndex = 0;
  std::size_t currentIndex = 0;
  int distance = 0;
};

/// 一条 3D-2D 对应：世界点 + 当前帧像素。
struct Correspondence {
  Eigen::Vector3d worldPoint = Eigen::Vector3d::Zero();
  Eigen::Vector2d pixel = Eigen::Vector2d::Zero();
};

/// 256 位向量的 Hamming 距离（ORB 描述子是 32 字节）。
///
/// 直接按 64 位字 `popcount`，不走 `cv::norm`：后者每次调用都要构造 Mat 头并按
/// 元素类型分派，实测在「1000 × 1000 描述子」的闭环检索里每对约 70 ns，把
/// ratioMatches 推到了单候选 ~70 ms。这里只做纯整数异或 + 位计数，结果与
/// `cv::norm(NORM_HAMMING)` 位对位相同（8U 的 Hamming 范数就是异或后的位数）。
int hammingDistance(const unsigned char* left, const unsigned char* right, int byteCount) {
  int distance = 0;
  int index = 0;
  for (; index + 8 <= byteCount; index += 8) {
    std::uint64_t leftWord = 0;
    std::uint64_t rightWord = 0;
    std::memcpy(&leftWord, left + index, sizeof(leftWord));
    std::memcpy(&rightWord, right + index, sizeof(rightWord));
    distance += static_cast<int>(std::popcount(leftWord ^ rightWord));
  }
  for (; index < byteCount; ++index) {
    distance += static_cast<int>(std::popcount(static_cast<unsigned int>(left[index] ^ right[index])));
  }
  return distance;
}

/**
 * @brief 双向各取最近邻太贵，这里只做候选 → 当前的单向搜索。
 *
 * 回路两帧的视角不同，当前帧能看到而候选看不到的特征本来就多；单向搜索配上
 * Lowe 比值检验已经足够把重复纹理压住。
 */
std::vector<Match> ratioMatches(const cv::Mat& candidateDescriptors,
                                const cv::Mat& currentDescriptors, int maxHammingDistance,
                                double ratioTest) {
  std::vector<Match> matches;
  if (candidateDescriptors.empty() || currentDescriptors.empty()) {
    return matches;
  }
  if (candidateDescriptors.type() != currentDescriptors.type() ||
      candidateDescriptors.cols != currentDescriptors.cols) {
    return matches;
  }
  const int byteCount = currentDescriptors.cols;
  for (int candidateRow = 0; candidateRow < candidateDescriptors.rows; ++candidateRow) {
    const unsigned char* probe = candidateDescriptors.ptr<unsigned char>(candidateRow);
    int best = maxHammingDistance + 1;
    int second = maxHammingDistance + 1;
    int bestIndex = -1;
    for (int currentRow = 0; currentRow < currentDescriptors.rows; ++currentRow) {
      const int distance =
          hammingDistance(probe, currentDescriptors.ptr<unsigned char>(currentRow), byteCount);
      if (distance < best) {
        second = best;
        best = distance;
        bestIndex = currentRow;
      } else if (distance < second) {
        second = distance;
      }
    }
    if (bestIndex < 0 || best > maxHammingDistance) {
      continue;
    }
    if (static_cast<double>(best) > ratioTest * static_cast<double>(second)) {
      continue;
    }
    matches.push_back(Match{static_cast<std::size_t>(candidateRow),
                            static_cast<std::size_t>(bestIndex), best});
  }
  return matches;
}

/**
 * @brief 用「候选帧观测到的地图点」在当前帧里找像素，组成 3D-2D 对应。
 *
 * 只有候选帧已经观测到的特征才有 3D 坐标；其余匹配对当前帧毫无用处，直接丢弃。
 */
std::vector<Correspondence> buildCorrespondences(const map::KeyFrame& candidate,
                                                const map::KeyFrame& current,
                                                const std::vector<Match>& matches) {
  std::vector<Correspondence> correspondences;
  const std::vector<const map::MapPoint*> observed = candidate.observedMapPoints();
  if (observed.empty()) {
    return correspondences;
  }
  const auto& currentKeyPoints = current.features().keyPoints;
  correspondences.reserve(observed.size());
  for (const map::MapPoint* point : observed) {
    if (point == nullptr) {
      continue;
    }
    const std::optional<std::size_t> featureIndex = candidate.featureIndexOf(point);
    if (!featureIndex.has_value()) {
      continue;
    }
    const auto found = std::find_if(matches.begin(), matches.end(), [&](const Match& match) {
      return match.candidateIndex == *featureIndex;
    });
    if (found == matches.end() || found->currentIndex >= currentKeyPoints.size()) {
      continue;
    }
    correspondences.push_back(
        Correspondence{point->position(), currentKeyPoints[found->currentIndex].pixel});
  }
  return correspondences;
}

/// 把 3D-2D 对应里的像素换成去畸变归一化坐标，再解 PnP；返回 T_world_camera。
std::optional<utils::Mat4> solveCameraPose(const std::vector<Correspondence>& correspondences,
                                          const camera::Camera& camera,
                                          const LoopDetectorConfig& config,
                                          std::size_t& inlierCount) {
  if (correspondences.size() < 6) {
    return std::nullopt;
  }
  cv::Mat objectPoints(static_cast<int>(correspondences.size()), 3, CV_64F);
  cv::Mat imagePoints(static_cast<int>(correspondences.size()), 2, CV_64F);
  int rows = 0;
  for (const Correspondence& correspondence : correspondences) {
    const std::optional<camera::Point3> ray = camera.unproject(correspondence.pixel);
    if (!ray.has_value()) {
      continue;
    }
    objectPoints.at<double>(rows, 0) = correspondence.worldPoint.x();
    objectPoints.at<double>(rows, 1) = correspondence.worldPoint.y();
    objectPoints.at<double>(rows, 2) = correspondence.worldPoint.z();
    imagePoints.at<double>(rows, 0) = ray->x();
    imagePoints.at<double>(rows, 1) = ray->y();
    ++rows;
  }
  if (rows < 6) {
    return std::nullopt;
  }
  objectPoints = objectPoints.rowRange(0, rows).clone();
  imagePoints = imagePoints.rowRange(0, rows).clone();

  const camera::CameraIntrinsics& intrinsics = camera.intrinsics();
  const double focal = intrinsics.fx > 0.0 ? intrinsics.fx : 1.0;
  // 归一化坐标下 1 单位误差 ≈ focal 像素，所以像素阈值要除以 focal。
  const float threshold = static_cast<float>(config.pnpReprojectionError / focal);
  const cv::Mat normalizedCamera = cv::Mat::eye(3, 3, CV_64F);

  cv::Mat rotationVector;
  cv::Mat translationVector;
  std::vector<int> inliers;
  const bool solved = cv::solvePnPRansac(objectPoints, imagePoints, normalizedCamera, cv::Mat(),
                                         rotationVector, translationVector, false,
                                         config.pnpIterations, threshold, config.pnpConfidence,
                                         inliers, cv::SOLVEPNP_ITERATIVE);
  if (!solved || inliers.size() < 6) {
    return std::nullopt;
  }

  cv::Mat rotationMatrix;
  cv::Rodrigues(rotationVector, rotationMatrix);
  Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      rotation(row, column) = rotationMatrix.at<double>(row, column);
    }
  }
  const Eigen::Vector3d translation(translationVector.at<double>(0),
                                    translationVector.at<double>(1),
                                    translationVector.at<double>(2));
  // OpenCV 给的是 X_camera = R * X_world + t，即 T_camera_world；
  // 项目约定 pose() 是 T_world_camera，两者差一个逆（与 g2o_optimizer 同一处理）。
  inlierCount = inliers.size();
  return utils::se3Inverse(utils::makeTransform(rotation, translation));
}

/// FNV-1a：把描述子的一段字节压成一个桶编号。只要求确定性，不要求抗碰撞。
std::uint32_t hashBytes(const unsigned char* data, std::size_t length) {
  std::uint32_t hash = 2166136261U;
  for (std::size_t index = 0; index < length; ++index) {
    hash ^= static_cast<std::uint32_t>(data[index]);
    hash *= 16777619U;
  }
  return hash;
}

/// 两个已排序桶集合的交集大小（双指针）。
std::size_t sharedBins(const std::vector<std::uint32_t>& left,
                       const std::vector<std::uint32_t>& right) {
  std::size_t shared = 0;
  std::size_t i = 0;
  std::size_t j = 0;
  while (i < left.size() && j < right.size()) {
    if (left[i] == right[j]) {
      ++shared;
      ++i;
      ++j;
    } else if (left[i] < right[j]) {
      ++i;
    } else {
      ++j;
    }
  }
  return shared;
}

}  // namespace

LoopDetector::LoopDetector(LoopDetectorConfig config) : mConfig(std::move(config)) {}

std::vector<LoopDetector::Candidate> LoopDetector::distanceCandidates(
    const map::Map& map, const map::KeyFrame& current) const {
  std::vector<Candidate> candidates;
  const Eigen::Vector3d currentCenter = utils::translationOf(current.pose());
  for (const map::KeyFrame* keyFrame : map.keyFrames()) {
    if (keyFrame == nullptr || keyFrame->isBad() || keyFrame->id() == current.id()) {
      continue;
    }
    const std::uint64_t gap = current.id() > keyFrame->id() ? current.id() - keyFrame->id()
                                                            : keyFrame->id() - current.id();
    if (gap < mConfig.minKeyFrameGap) {
      continue;
    }
    const double distance = (utils::translationOf(keyFrame->pose()) - currentCenter).norm();
    if (distance > mConfig.maxCandidateDistanceMeters) {
      continue;
    }
    candidates.push_back(Candidate{keyFrame->id(), distance});
  }
  std::sort(candidates.begin(), candidates.end(),
            [](const Candidate& left, const Candidate& right) {
              return left.distanceMeters < right.distanceMeters;
            });
  if (candidates.size() > mConfig.maxCandidates) {
    candidates.resize(mConfig.maxCandidates);
  }
  return candidates;
}

std::optional<LoopConstraint> LoopDetector::verifyCandidate(
    const map::KeyFrame& current, const map::KeyFrame& candidate) const {
  if (current.camera() == nullptr || candidate.camera() == nullptr) {
    return std::nullopt;
  }
  const std::vector<Match> matches = ratioMatches(candidate.features().descriptors,
                                                  current.features().descriptors,
                                                  mConfig.maxHammingDistance, mConfig.ratioTest);
  if (matches.size() < mConfig.minCorrespondences) {
    spdlog::debug("LoopDetector: {} vs {} 比值匹配只有 {} 对（下限 {}）", current.id(), candidate.id(),
                  matches.size(), mConfig.minCorrespondences);
    return std::nullopt;
  }
  const std::vector<Correspondence> correspondences =
      buildCorrespondences(candidate, current, matches);
  if (correspondences.size() < mConfig.minCorrespondences) {
    spdlog::debug("LoopDetector: {} vs {} 落在候选帧地图点上的只有 {} 对（下限 {}）", current.id(),
                  candidate.id(), correspondences.size(), mConfig.minCorrespondences);
    return std::nullopt;
  }
  std::size_t inliers = 0;
  const std::optional<utils::Mat4> worldPose =
      solveCameraPose(correspondences, *current.camera(), mConfig, inliers);
  if (!worldPose.has_value() || inliers < mConfig.minInliers) {
    spdlog::debug("LoopDetector: {} vs {} PnP 内点 {} / 对应 {}（下限 {}），求解{}", current.id(),
                  candidate.id(), inliers, correspondences.size(), mConfig.minInliers,
                  worldPose.has_value() ? "成功" : "失败");
    return std::nullopt;
  }
  const double inlierRatio =
      static_cast<double>(inliers) / static_cast<double>(correspondences.size());
  if (inlierRatio < mConfig.minInlierRatio) {
    spdlog::debug("LoopDetector: {} vs {} 内点比例 {:.2f} 低于下限 {:.2f}", current.id(),
                  candidate.id(), inlierRatio, mConfig.minInlierRatio);
    return std::nullopt;
  }
  // PnP 位姿与里程计位姿之差就是本次测到的漂移。错匹配通常给出米级偏移。
  const double drift =
      (utils::translationOf(*worldPose) - utils::translationOf(current.pose())).norm();
  if (!(drift <= mConfig.maxDriftMeters)) {
    spdlog::debug("LoopDetector: {} vs {} 测得漂移 {:.3f} m 超过上限 {:.3f} m", current.id(),
                  candidate.id(), drift, mConfig.maxDriftMeters);
    return std::nullopt;
  }
  if (drift < mConfig.minDriftMeters) {
    spdlog::debug("LoopDetector: {} vs {} 漂移 {:.3f} m 低于最小门槛 {:.3f} m，不做回写", current.id(),
                  candidate.id(), drift, mConfig.minDriftMeters);
    return std::nullopt;
  }
  LoopConstraint constraint;
  constraint.currentId = current.id();
  constraint.candidateId = candidate.id();
  constraint.candidateToCurrent = utils::se3Relative(candidate.pose(), *worldPose);
  constraint.inliers = inliers;
  constraint.driftMeters = drift;
  return constraint;
}

std::vector<LoopDetector::Candidate> LoopDetector::appearanceCandidates(
    const map::Map& map, const map::KeyFrame& current) const {
  std::vector<Candidate> candidates;
  const std::vector<std::uint32_t>& currentSignature = signatureOf(current);
  if (currentSignature.empty()) {
    return candidates;
  }
  const Eigen::Vector3d currentCenter = utils::translationOf(current.pose());
  for (const map::KeyFrame* keyFrame : map.keyFrames()) {
    if (keyFrame == nullptr || keyFrame->isBad() || keyFrame->id() == current.id()) {
      continue;
    }
    const std::uint64_t gap = current.id() > keyFrame->id() ? current.id() - keyFrame->id()
                                                           : keyFrame->id() - current.id();
    if (gap < mConfig.minKeyFrameGap) {
      continue;
    }
    const double distance = (utils::translationOf(keyFrame->pose()) - currentCenter).norm();
    if (distance > mConfig.retrievalMaxDistanceMeters) {
      continue;
    }
    const std::vector<std::uint32_t>& other = signatureOf(*keyFrame);
    if (other.empty()) {
      continue;
    }
    const std::size_t smaller = std::min(currentSignature.size(), other.size());
    const double ratio = static_cast<double>(sharedBins(currentSignature, other)) /
                         static_cast<double>(smaller);
    if (ratio < mConfig.minSharedRatio) {
      continue;
    }
    candidates.push_back(Candidate{keyFrame->id(), distance, ratio});
  }
  std::sort(candidates.begin(), candidates.end(),
            [](const Candidate& left, const Candidate& right) {
              return left.similarity > right.similarity;
            });
  if (candidates.size() > mConfig.maxCandidates) {
    candidates.resize(mConfig.maxCandidates);
  }
  return candidates;
}

const std::vector<std::uint32_t>& LoopDetector::signatureOf(const map::KeyFrame& keyFrame) const {
  const auto found = mSignatures.find(keyFrame.id());
  if (found != mSignatures.end()) {
    return found->second;
  }
  std::vector<std::uint32_t> bins;
  const cv::Mat& descriptors = keyFrame.features().descriptors;
  if (!descriptors.empty() && descriptors.type() == CV_8U && descriptors.depth() == CV_8U) {
    bins.reserve(static_cast<std::size_t>(descriptors.rows) * 4U);
    for (int row = 0; row < descriptors.rows; ++row) {
      const unsigned char* data = descriptors.ptr<unsigned char>(row);
      const std::size_t length = static_cast<std::size_t>(descriptors.cols);
      // 4 段 × 8 字节：ORB 的 32 字节描述子里每段都携带独立的位模式，
      // 段哈希落桶后「共享桶比例」就是两个视角的视觉重叠度。
      for (std::size_t chunk = 0; chunk + 8U <= length; chunk += 8U) {
        bins.push_back(hashBytes(data + chunk, 8U) % static_cast<std::uint32_t>(mConfig.retrievalBins));
      }
    }
  }
  std::sort(bins.begin(), bins.end());
  bins.erase(std::unique(bins.begin(), bins.end()), bins.end());
  return mSignatures.emplace(keyFrame.id(), std::move(bins)).first->second;
}

std::optional<LoopConstraint> LoopDetector::detect(const map::Map& map,
                                                   const map::KeyFrame& current) const {
  const std::vector<Candidate> candidates = mConfig.appearanceRetrievalEnabled
                                                ? appearanceCandidates(map, current)
                                                : distanceCandidates(map, current);
  spdlog::debug("LoopDetector: 关键帧 {} {}候选 {} 个{}", current.id(),
                mConfig.appearanceRetrievalEnabled ? "外观" : "邻近", candidates.size(),
                candidates.empty() ? ""
                                   : "（首个相似度 " + std::to_string(candidates.front().similarity) +
                                         "，距离 " + std::to_string(candidates.front().distanceMeters) +
                                         " m）");
  std::optional<LoopConstraint> best;
  for (const Candidate& entry : candidates) {
    const map::KeyFrame* candidate = map.keyFrame(entry.id);
    if (candidate == nullptr) {
      continue;
    }
    std::optional<LoopConstraint> constraint = verifyCandidate(current, *candidate);
    if (!constraint.has_value()) {
      continue;
    }
    if (!mConfig.selectBestCandidate) {
      best = std::move(constraint);
      break;
    }
    // 都通过了就要比分：内点多说明重叠足，同分时挑漂移小的（更可能是真回路）。
    if (!best.has_value() || constraint->inliers > best->inliers ||
        (constraint->inliers == best->inliers && constraint->driftMeters < best->driftMeters)) {
      best = std::move(constraint);
    }
  }
  if (!best.has_value() || !confirmed(*best)) {
    return std::nullopt;
  }
  spdlog::info("LoopDetector: 关键帧 {} 认回 {}，PnP 内点 {}，漂移 {:.3f} m", best->currentId,
               best->candidateId, best->inliers, best->driftMeters);
  return best;
}

bool LoopDetector::confirmed(const LoopConstraint& constraint) const {
  if (mConfig.confirmationAttempts <= 1) {
    return true;
  }
  const std::uint64_t pending = mPendingCandidate;
  const std::uint64_t gap = constraint.candidateId > pending ? constraint.candidateId - pending
                                                             : pending - constraint.candidateId;
  if (mPendingCount == 0 || gap > mConfig.confirmationGap) {
    mPendingCandidate = constraint.candidateId;
    mPendingCount = 1;
  } else {
    mPendingCandidate = constraint.candidateId;
    ++mPendingCount;
  }
  if (mPendingCount >= mConfig.confirmationAttempts) {
    mPendingCandidate = 0;
    mPendingCount = 0;
    return true;
  }
  spdlog::debug("LoopDetector: 关键帧 {} 认回 {}，第 {} 次确认（需 {} 次）", constraint.currentId,
                constraint.candidateId, mPendingCount, mConfig.confirmationAttempts);
  return false;
}

}  // namespace sfc_slam::mapping
