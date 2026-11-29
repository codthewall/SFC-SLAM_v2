/**
 * @file pnp_solver.cpp
 * @brief PnP RANSAC 的实现，含项目位姿与 OpenCV 外参之间的双向转换。
 */

#include "tracking/pnp_solver.h"

#include <spdlog/spdlog.h>

#include <cstddef>
#include <optional>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

namespace sfc_slam::tracking::detail {

namespace {

/// 3x3 相机内参矩阵（OpenCV 约定）。
///
/// 逐元素赋值而不是用 `cv::Mat_<double>(3,3) << ...`：后者在 OpenCV 4.x 已被
/// 标记废弃（C4996），项目开 /W4 会把这条警告带进每次构建。
[[nodiscard]] cv::Mat cameraMatrixOf(const camera::CameraIntrinsics& intrinsics) {
  cv::Mat matrix = cv::Mat::zeros(3, 3, CV_64F);
  matrix.at<double>(0, 0) = intrinsics.fx;
  matrix.at<double>(0, 2) = intrinsics.cx;
  matrix.at<double>(1, 1) = intrinsics.fy;
  matrix.at<double>(1, 2) = intrinsics.cy;
  matrix.at<double>(2, 2) = 1.0;
  return matrix;
}

/// 1x5 畸变系数（k1, k2, p1, p2, k3，OpenCV 约定）。
[[nodiscard]] cv::Mat distortionOf(const camera::CameraIntrinsics& intrinsics) {
  cv::Mat coefficients(1, 5, CV_64F);
  coefficients.at<double>(0, 0) = intrinsics.k1;
  coefficients.at<double>(0, 1) = intrinsics.k2;
  coefficients.at<double>(0, 2) = intrinsics.p1;
  coefficients.at<double>(0, 3) = intrinsics.p2;
  coefficients.at<double>(0, 4) = intrinsics.k3;
  return coefficients;
}

/**
 * @brief 把 T_world_camera 转成 OpenCV 的 (rvec, tvec)。
 *
 * OpenCV 的外参方向是 world → camera，与项目位姿相反，所以这里必须取逆。
 * 写反了 PnP 会「求解成功但位姿完全不对」，且在单位阵附近看不出来。
 *
 * @return 输入不是刚体变换时返回 false。
 */
[[nodiscard]] bool toRodriguesParams(const utils::Mat4& pose, cv::Mat& rotationVector,
                                     cv::Vec3d& translationVector) {
  if (!utils::isRigidTransform(pose)) {
    return false;
  }
  const utils::Mat4 cameraPose = utils::se3Inverse(pose);
  const Eigen::Matrix3d rotation = utils::rotationOf(cameraPose);
  const Eigen::Vector3d translation = utils::translationOf(cameraPose);

  cv::Mat rotationMatrix(3, 3, CV_64F);
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      rotationMatrix.at<double>(row, column) = rotation(row, column);
    }
  }
  cv::Rodrigues(rotationMatrix, rotationVector);
  translationVector = cv::Vec3d(translation.x(), translation.y(), translation.z());
  return true;
}

/// 把 OpenCV 的 (rvec, tvec) 转回 T_world_camera。
[[nodiscard]] utils::Mat4 fromRodriguesParams(const cv::Mat& rotationVector,
                                              const cv::Vec3d& translationVector) {
  cv::Mat rotationMatrix;
  cv::Rodrigues(rotationVector, rotationMatrix);

  Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      rotation(row, column) = rotationMatrix.at<double>(row, column);
    }
  }
  const Eigen::Vector3d translation(translationVector[0], translationVector[1],
                                    translationVector[2]);
  return utils::se3Inverse(utils::makeTransform(rotation, translation));
}

/// 把对应拆成 OpenCV 需要的两组点。
void fillObjectAndImagePoints(const std::vector<TrackedCorrespondence>& correspondences,
                              std::vector<cv::Point3d>& objectPoints,
                              std::vector<cv::Point2d>& imagePoints) {
  objectPoints.reserve(correspondences.size());
  imagePoints.reserve(correspondences.size());
  for (const TrackedCorrespondence& correspondence : correspondences) {
    objectPoints.emplace_back(correspondence.pointWorld.x(), correspondence.pointWorld.y(),
                              correspondence.pointWorld.z());
    imagePoints.emplace_back(correspondence.pixel.x(), correspondence.pixel.y());
  }
}

}  // namespace

std::optional<utils::Mat4> solvePnpPose(const PnpRequest& request, std::vector<int>& inliers) {
  inliers.clear();
  if (request.correspondences == nullptr || request.camera == nullptr) {
    return std::nullopt;
  }
  const std::vector<TrackedCorrespondence>& correspondences = *request.correspondences;
  if (correspondences.size() < kMinimumPnpPoints) {
    return std::nullopt;
  }

  std::vector<cv::Point3d> objectPoints;
  std::vector<cv::Point2d> imagePoints;
  fillObjectAndImagePoints(correspondences, objectPoints, imagePoints);

  cv::Mat rotationVector;
  cv::Vec3d translationVector;
  if (!toRodriguesParams(request.initialPose, rotationVector, translationVector)) {
    return std::nullopt;
  }

  const camera::CameraIntrinsics& intrinsics = request.camera->intrinsics();
  // OpenCV 的 ransacReprojThreshold 形参是 float（配置里是 double），显式转换而不是
  // 让编译器在 /W4 下报 C4244：这个降精度是 OpenCV 接口决定的，不是笔误。
  const auto reprojectionThreshold = static_cast<float>(request.reprojectionError);
  try {
    const bool solved = cv::solvePnPRansac(
        objectPoints, imagePoints, cameraMatrixOf(intrinsics), distortionOf(intrinsics),
        rotationVector, translationVector, true, request.iterations, reprojectionThreshold,
        request.confidence, inliers, cv::SOLVEPNP_ITERATIVE);
    if (!solved || inliers.empty()) {
      return std::nullopt;
    }
  } catch (const cv::Exception& exception) {
    // OpenCV 在退化输入（点共线、初值含 NaN）时会抛；这是运行期分支而非编程错误，
    // 所以转成返回值，但按 R-019 记一条日志保留上下文。
    spdlog::warn("Tracker: solvePnPRansac 抛出异常：{}", exception.what());
    return std::nullopt;
  }

  return fromRodriguesParams(rotationVector, translationVector);
}

}  // namespace sfc_slam::tracking::detail
