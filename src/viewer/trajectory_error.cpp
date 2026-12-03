#include "viewer/trajectory_error.h"

#include <algorithm>
#include <cmath>

#include <QDir>
#include <QFileInfo>
#include <QString>

#include <Eigen/SVD>

namespace sfc_slam::viewer {

namespace {

/// TUM 官方工具用的关联容差：相差超过 20 ms 的两帧不当成同一时刻。
constexpr double kAssociationWindowSeconds = 0.02;
/// 每隔这么多帧往灰线里补一个点。633 帧全画会糊成一段粗线，30 帧约等于 2 Hz。
constexpr std::size_t kGroundTruthStride = 15;
/// 少于这么多对点时不做最小二乘：两三个点解出来的旋转比首帧对齐更不可信。
constexpr std::size_t kMinAlignmentSamples = 10;
/**
 * 第二奇异值与第一奇异值之比低于此值就认为点在 3D 里近似共线。
 *
 * 共线时绕这条线的旋转完全不可辨识，SVD 会给出一个任意的转角——跑一次就能
 * 把整条真值折线转飞。宁可保留上一次的解。
 */
constexpr double kDegenerateRatio = 0.02;

}  // namespace

bool TrajectoryErrorMeter::load(const QString& datasetPath) {
  reset();

  const QString path = QDir(datasetPath).filePath(QStringLiteral("groundtruth.txt"));
  if (!QFileInfo::exists(path)) {
    return false;
  }

  auto parsed = io::parseTrajectoryFile(path.toStdString());
  if (const auto* errors = std::get_if<io::TrajectoryErrors>(&parsed)) {
    Q_UNUSED(errors);
    return false;
  }

  mSamples = std::get<std::vector<io::TrajectorySample>>(std::move(parsed));
  // TUM 的关联文件按时间递增，但真值文件不保证；查找用二分，必须先排序。
  std::sort(mSamples.begin(), mSamples.end(),
            [](const io::TrajectorySample& lhs, const io::TrajectorySample& rhs) {
              return lhs.timestamp < rhs.timestamp;
            });
  return !mSamples.empty();
}

void TrajectoryErrorMeter::reset() {
  mSamples.clear();
  mGroundTruthPoints.clear();
  mGroundTruthRevision = 0;
  mCrossCovariance.setZero();
  mEstimatedSum.setZero();
  mTruthSum.setZero();
  mAlignmentSamples = 0;
  mAligned = false;
  mAlignment = utils::identityTransform();
  mHasError = false;
  mCurrentError = 0.0;
  mMaxError = 0.0;
  mDrawnSamples = 0;
}

std::optional<std::size_t> TrajectoryErrorMeter::nearestSample(double timestamp) const {
  if (mSamples.empty()) {
    return std::nullopt;
  }
  const auto upper = std::lower_bound(
      mSamples.begin(), mSamples.end(), timestamp,
      [](const io::TrajectorySample& sample, double value) { return sample.timestamp < value; });

  std::optional<std::size_t> best;
  double bestDistance = kAssociationWindowSeconds;
  const auto consider = [&](std::size_t index) {
    const double distance = std::abs(mSamples[index].timestamp - timestamp);
    if (distance <= bestDistance) {
      bestDistance = distance;
      best = index;
    }
  };
  if (upper != mSamples.end()) {
    consider(static_cast<std::size_t>(std::distance(mSamples.begin(), upper)));
  }
  if (upper != mSamples.begin()) {
    consider(static_cast<std::size_t>(std::distance(mSamples.begin(), upper)) - 1);
  }
  return best;
}

bool TrajectoryErrorMeter::realign() {
  if (mAlignmentSamples < kMinAlignmentSamples) {
    return false;
  }

  const double count = static_cast<double>(mAlignmentSamples);
  const Eigen::Vector3d estimatedCentroid = mEstimatedSum / count;
  const Eigen::Vector3d truthCentroid = mTruthSum / count;
  // 中心化协方差：H = Σpqᵀ − (Σp)(Σq)ᵀ / n。这样每帧只累加三个量，不必重扫历史。
  const Eigen::Matrix3d centered = mCrossCovariance - mEstimatedSum * mTruthSum.transpose() / count;

  // Kabsch：H = U S Vᵀ，R = V · diag(1, 1, det(V Uᵀ)) · Uᵀ。不放尺度（S 只用来判退化）。
  const Eigen::JacobiSVD<Eigen::Matrix3d> svd(centered, Eigen::ComputeFullU |
                                                             Eigen::ComputeFullV);
  const Eigen::Vector3d singular = svd.singularValues();
  if (singular[0] <= 0.0 || singular[1] < kDegenerateRatio * singular[0]) {
    return false;
  }

  Eigen::Matrix3d rotation = svd.matrixV() * svd.matrixU().transpose();
  if (rotation.determinant() < 0.0) {
    // 反射修正：SVD 在 det<0 时给的是镜像，把它翻回真旋转。
    Eigen::Matrix3d flip = Eigen::Matrix3d::Identity();
    flip(2, 2) = -1.0;
    rotation = svd.matrixV() * flip * svd.matrixU().transpose();
  }

  utils::Mat4 alignment = utils::identityTransform();
  alignment.block<3, 3>(0, 0) = rotation;
  alignment.block<3, 1>(0, 3) = truthCentroid - rotation * estimatedCentroid;
  mAlignment = alignment;
  return true;
}

void TrajectoryErrorMeter::redrawGroundTruth() {
  // 对齐变了，之前按旧变换画出来的灰线全部作废；按新变换从 0 重画到已走过的时刻。
  mGroundTruthPoints.clear();
  const utils::Mat4 toEstimatedFrame = mAlignment.inverse();
  for (std::size_t draw = 0; draw < mDrawnSamples && draw < mSamples.size();
       draw += kGroundTruthStride) {
    mGroundTruthPoints.push_back(
        (toEstimatedFrame * mSamples[draw].pose).block<3, 1>(0, 3).cast<float>());
  }
  ++mGroundTruthRevision;
}

void TrajectoryErrorMeter::observe(const system::FrameObservation& observation) {
  if (mSamples.empty() || !observation.hasPose) {
    return;
  }
  const std::optional<std::size_t> index = nearestSample(observation.timestamp);
  if (!index.has_value()) {
    return;
  }

  const utils::Mat4& truth = mSamples[*index].pose;
  const Eigen::Vector3d estimatedPoint =
      observation.poseWorldToCamera.block<3, 1>(0, 3).cast<double>();
  const Eigen::Vector3d truthPoint = truth.block<3, 1>(0, 3).cast<double>();

  mCrossCovariance += estimatedPoint * truthPoint.transpose();
  mEstimatedSum += estimatedPoint;
  mTruthSum += truthPoint;
  ++mAlignmentSamples;

  if (!mAligned) {
    // 初值仍用第一对帧：前 10 帧点不够，用最小二乘解出来的是一个噪声很大的旋转，
    // 灰线会在开头几帧乱甩。首帧对齐只负责「先有个能看的初值」。
    // T_align 把「估计世界系」搬到「真值世界系」：X_gt = T_align · X_est。
    mAlignment = truth * observation.poseWorldToCamera.inverse();
    mAligned = true;
  } else {
    const utils::Mat4 previous = mAlignment;
    if (realign() && (mAlignment - previous).norm() > 1.0e-9) {
      redrawGroundTruth();
    }
  }

  const Eigen::Vector3f aligned =
      (mAlignment * observation.poseWorldToCamera).block<3, 1>(0, 3).cast<float>();
  const Eigen::Vector3f reference = truth.block<3, 1>(0, 3).cast<float>();
  mCurrentError = static_cast<double>((aligned - reference).norm());
  mHasError = true;
  mMaxError = std::max(mMaxError, mCurrentError);

  // 灰线只补到当前时刻：整条真值一次性画出来等于把答案先摊在桌上。
  // 注意方向：点云/轨迹画在**估计**世界系里，所以真值要反向搬过来（X_est = T⁻¹·X_gt），
  // 而不是拿 T_align 再乘一遍。
  if (*index + 1 > mDrawnSamples) {
    const utils::Mat4 toEstimatedFrame = mAlignment.inverse();
    for (std::size_t draw = mDrawnSamples; draw <= *index; ++draw) {
      if (draw % kGroundTruthStride != 0) {
        continue;
      }
      mGroundTruthPoints.push_back(
          (toEstimatedFrame * mSamples[draw].pose).block<3, 1>(0, 3).cast<float>());
    }
    mDrawnSamples = *index + 1;
    ++mGroundTruthRevision;
  }
}

}  // namespace sfc_slam::viewer
