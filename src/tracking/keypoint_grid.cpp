/**
 * @file keypoint_grid.cpp
 * @brief `KeypointGrid` 的实现：构造一次、查询多次。
 */

#include "tracking/keypoint_grid.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace sfc_slam::tracking::detail {

namespace {

/// 向下取整成 int，并夹到 [low, high]：坐标可能略在图外（投影边界与网格边界
/// 不是同一个判据），不夹就会越界访问。
[[nodiscard]] int clampFloor(double value, int low, int high) {
  if (!(value > 0.0)) {
    return low;
  }
  const double floored = std::floor(value);
  if (floored >= static_cast<double>(high)) {
    return high;
  }
  return static_cast<int>(floored);
}

}  // namespace

KeypointGrid::KeypointGrid(const std::vector<features::KeyPoint>& keyPoints, double cellSize)
    : mKeyPoints(&keyPoints), mCellSize(cellSize) {
  if (!(cellSize > 0.0)) {
    throw std::invalid_argument("KeypointGrid: cellSize 必须为正");
  }
  if (keyPoints.empty()) {
    mColumns = 0;
    mRows = 0;
    return;
  }

  // 网格范围由关键点自身的包围盒决定，而不是由图像尺寸决定：跟踪层拿不到
  // 图像尺寸，而「特征只可能出现在有角点的地方」这一点已经足够。
  double maxX = keyPoints.front().pixel.x();
  double maxY = keyPoints.front().pixel.y();
  for (const features::KeyPoint& keyPoint : keyPoints) {
    maxX = std::max(maxX, keyPoint.pixel.x());
    maxY = std::max(maxY, keyPoint.pixel.y());
  }
  mColumns = std::max(1, static_cast<int>(std::floor(maxX / cellSize)) + 1);
  mRows = std::max(1, static_cast<int>(std::floor(maxY / cellSize)) + 1);
  mCells.assign(static_cast<std::size_t>(mColumns) * static_cast<std::size_t>(mRows), {});

  for (std::size_t index = 0; index < keyPoints.size(); ++index) {
    const int column = columnOf(keyPoints[index].pixel.x());
    const int row = rowOf(keyPoints[index].pixel.y());
    mCells[cellIndex(column, row)].push_back(static_cast<std::uint32_t>(index));
  }
}

void KeypointGrid::collect(const Eigen::Vector2d& center, double radius,
                           std::vector<std::uint32_t>& out) const {
  if (empty()) {
    return;
  }
  const int firstColumn = clampFloor((center.x() - radius) / mCellSize, 0, mColumns - 1);
  const int lastColumn = clampFloor((center.x() + radius) / mCellSize, 0, mColumns - 1);
  const int firstRow = clampFloor((center.y() - radius) / mCellSize, 0, mRows - 1);
  const int lastRow = clampFloor((center.y() + radius) / mCellSize, 0, mRows - 1);
  for (int row = firstRow; row <= lastRow; ++row) {
    for (int column = firstColumn; column <= lastColumn; ++column) {
      const std::vector<std::uint32_t>& indices =
          mCells[cellIndex(column, row)];
      out.insert(out.end(), indices.begin(), indices.end());
    }
  }
}

bool KeypointGrid::empty() const noexcept {
  return mKeyPoints == nullptr || mKeyPoints->empty() || mCells.empty();
}

int KeypointGrid::columnOf(double x) const {
  return clampFloor(x / mCellSize, 0, mColumns - 1);
}

int KeypointGrid::rowOf(double y) const {
  return clampFloor(y / mCellSize, 0, mRows - 1);
}

std::size_t KeypointGrid::cellIndex(int column, int row) const {
  return static_cast<std::size_t>(row) * static_cast<std::size_t>(mColumns) +
         static_cast<std::size_t>(column);
}

}  // namespace sfc_slam::tracking::detail
