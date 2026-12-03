// 深度形变场测量探针（计划 P2）：只回答一个问题——在本仓现有位姿下，深度误差在像平面上
// 是**恒定**的，还是**逐位置变化**的？
//   恒定       ⇒ A1（逐像素形变场）不成立，回去做 A2/B；
//   非常定且格间差异 > 0.5% ⇒ A1 立项，网格场进管线。
//
// 为什么不用「深度 vs 真值」而用**比方程**：
//   设像素 u 的深度真值为 d*(u) = d(u)·s(cell(u))，把带误差的深度反投成世界点 X，
//   再把 X 投回另一帧 j 得到 z = (R_j^T (X − t_j))_z。若 X 落在真实表面上，则
//       d_i·s(cell_i) ≈ z·s(cell_j)
//   两边取对数得到本探针的唯一方程：
//       log s_a − log s_b = log z − log d_i          (1)
//   每行只有 ±1 两个系数。好处很关键：内参、序列级常数尺度（含 depthScaleCorrection 那
//   3.75%）在 (1) 里完全约掉——共模偏置不可辨识，正好从方程里消失，不会污染 s 的形状。
//   代价：X 本身是用带形变的深度算出来的，s 的二阶曲率会以 O(|∇s|²) 漏进来；这一项在
//   0.5% 量级的判据下可忽略，但**不能**用它去做 0.05% 级的精度核算。
//
// 为什么网格与多项式用同一份方程：
//   多项式只当「低阶模型够不够」的对照。做法不是另跑一遍求解，而是把解出来的 48 个格值
//   用加权最小二乘拟一个 6 项低阶面（1, x, y, xy, x², y²），报 R² 与残差极差——
//   若低阶面能吃掉 90% 的格间变化，就交付多项式参数（7 个数 vs 48 个数，接线代价差一个量级）。
//
// 用法：
//   sfc_probe_depth_field <settings.yaml> --traj <est_traj.txt> [--gt <gt.txt>]
//       [--stride 5] [--step 16] [--offsets -6,-3,-1,1,3,6]
//       [--out results/depth_field_fr2.csv] [--emit-field config/field.yaml]
//   给 --gt 时位姿源换成真值（oracle 口径，只作诊断上限，不进验收，R-035）。

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <spdlog/fmt/fmt.h>
#include <spdlog/spdlog.h>

#include "camera/camera.h"
#include "camera/pinhole_rgbd_camera.h"
#include "io/frame.h"
#include "io/frame_source.h"
#include "io/settings.h"
#include "io/trajectory_writer.h"
#include "utils/se3.h"

namespace {

using sfc_slam::camera::CameraIntrinsics;
using sfc_slam::io::Frame;
using sfc_slam::io::loadSettings;
using sfc_slam::io::parseTrajectoryFile;
using sfc_slam::io::TrajectorySample;
using sfc_slam::io::TumRgbdSource;
using sfc_slam::io::TumRgbdSourceConfig;
using sfc_slam::utils::Mat4;
using sfc_slam::utils::Vec3;

constexpr double kAssociationToleranceSeconds = 0.02;
constexpr int kPolyTerms = 6;

struct Options {
  std::string settingsPath;
  std::string trajectoryPath;
  std::string truthPath;
  std::string outputPath;
  std::string fieldPath;
  int stride = 5;
  int sampleStep = 16;
  std::vector<int> offsets{-6, -3, -1, 1, 3, 6};
  int gridCols = 8;
  int gridRows = 6;
  double minDepthMeters = 0.5;
  double maxDepthMeters = 6.0;
  double maxLogRatio = 0.5;
  double huberLog = 0.02;
  int iterations = 3;
  double minCellFraction = 0.01;
  std::string injectPath;  // 把已知形变场乘回深度图，验证测量器本身（--inject）
};

void printUsage() {
  spdlog::info("用法: sfc_probe_depth_field <settings.yaml> --traj <traj.txt> [--gt gt.txt]");
  spdlog::info("       [--stride 5] [--step 16] [--offsets -6,-3,-1,1,3,6]");
  spdlog::info("       [--out results/depth_field.csv] [--emit-field config/field.yaml]");
  spdlog::info("       [--inject config/field.yaml]  把已知场乘回深度图，验证测量器本身");

}

std::vector<int> parseOffsets(const std::string& text) {
  std::vector<int> offsets;
  int value = 0;
  bool negative = false;
  for (const char character : text) {
    if (character == '-') {
      negative = true;
    } else if (character >= '0' && character <= '9') {
      value = value * 10 + (character - '0');
    } else if (character == ',') {
      if (value != 0) offsets.push_back(negative ? -value : value);
      value = 0;
      negative = false;
    }
  }
  if (value != 0) offsets.push_back(negative ? -value : value);
  offsets.erase(std::remove_if(offsets.begin(), offsets.end(),
                               [](int offset) { return offset == 0; }),
                offsets.end());
  std::sort(offsets.begin(), offsets.end());
  return offsets;
}

std::optional<Options> parseOptions(int argc, char** argv) {
  if (argc < 2) return std::nullopt;
  Options options;
  options.settingsPath = argv[1];
  for (int index = 2; index < argc; ++index) {
    const std::string argument = argv[index];
    const auto value = [&](const char* name) -> std::optional<std::string> {
      if (index + 1 >= argc) {
        spdlog::error("{} 需要一个参数", name);
        return std::nullopt;
      }
      return std::string(argv[++index]);
    };
    if (argument == "--traj") {
      const auto text = value("--traj");
      if (!text) return std::nullopt;
      options.trajectoryPath = *text;
    } else if (argument == "--gt") {
      const auto text = value("--gt");
      if (!text) return std::nullopt;
      options.truthPath = *text;
    } else if (argument == "--stride") {
      const auto text = value("--stride");
      if (!text) return std::nullopt;
      options.stride = std::max(1, std::atoi(text->c_str()));
    } else if (argument == "--step") {
      const auto text = value("--step");
      if (!text) return std::nullopt;
      options.sampleStep = std::max(1, std::atoi(text->c_str()));
    } else if (argument == "--offsets") {
      const auto text = value("--offsets");
      if (!text) return std::nullopt;
      options.offsets = parseOffsets(*text);
    } else if (argument == "--out") {
      const auto text = value("--out");
      if (!text) return std::nullopt;
      options.outputPath = *text;
    } else if (argument == "--emit-field") {
      const auto text = value("--emit-field");
      if (!text) return std::nullopt;
      options.fieldPath = *text;
    } else if (argument == "--inject") {
      const auto text = value("--inject");
      if (!text) return std::nullopt;
      options.injectPath = *text;
    } else if (argument == "-h" || argument == "--help") {
      printUsage();
      return std::nullopt;
    } else {
      spdlog::error("未知参数 {}", argument);
      printUsage();
      return std::nullopt;
    }
  }
  if (options.trajectoryPath.empty()) {
    spdlog::error("缺少 --traj");
    return std::nullopt;
  }
  if (options.offsets.empty()) {
    spdlog::error("--offsets 不能为空");
    return std::nullopt;
  }
  return options;
}

std::string joinErrors(const std::vector<std::string>& messages) {
  std::string text;
  for (const std::string& message : messages) {
    if (!text.empty()) text += "；";
    text += message;
  }
  return text;
}

std::optional<TrajectorySample> nearestSample(const std::vector<TrajectorySample>& samples,
                                              double timestamp) {
  const auto iterator = std::lower_bound(
      samples.begin(), samples.end(), timestamp,
      [](const TrajectorySample& sample, double value) { return sample.timestamp < value; });
  std::optional<TrajectorySample> best;
  double bestDistance = std::numeric_limits<double>::infinity();
  for (auto cursor = (iterator == samples.begin() ? iterator : iterator - 1);
       cursor != samples.end() && cursor != iterator + 1; ++cursor) {
    const double distance = std::abs(cursor->timestamp - timestamp);
    if (distance < bestDistance) {
      bestDistance = distance;
      best = *cursor;
    }
  }
  if (!best.has_value() || bestDistance > kAssociationToleranceSeconds) return std::nullopt;
  return best;
}

struct CachedFrame {
  double timestamp = 0.0;
  cv::Mat depth;
  Mat4 pose = Mat4::Identity();
  std::size_t index = 0;
};

struct Equation {
  int first = 0;   // log s 的 +1 侧（中心帧的格子）
  int second = 0;  // log s 的 −1 侧（投影目标帧的格子）
  float rhs = 0.0F;
  float depth = 0.0F;  // 中心帧量到的深度，用于按距离分层统计
};

int cellIndex(double u, double v, int cols, int rows, int width, int height) {
  const int column = std::clamp(static_cast<int>(u * cols / width), 0, cols - 1);
  const int row = std::clamp(static_cast<int>(v * rows / height), 0, rows - 1);
  return row * cols + column;
}

double sampleDepth(const cv::Mat& depth, int u, int v) {
  if (depth.empty() || depth.type() != CV_32F) return -1.0;
  if (u < 0 || v < 0 || u >= depth.cols || v >= depth.rows) return -1.0;
  const float value = depth.at<float>(v, u);
  if (!std::isfinite(value) || value <= 0.0F) return -1.0;
  return static_cast<double>(value);
}

// 注入用的形变场，格式与 --emit-field 的输出一致。用途是自洽性验证：把探针自己
// 量出来的场按「真实摄动」的口径乘回深度图，再重跑测量，看能不能把同一个场量回来。
// 这是区分「测到的是深度形变」和「测到的是位姿/时间错位」唯一干净的实验——位姿与
// 时间戳完全不变，唯一被改动的是深度值本身。
struct InjectedField {
  int cols = 0;
  int rows = 0;
  std::vector<double> scales;

  [[nodiscard]] bool valid() const {
    return cols > 0 && rows > 0 && scales.size() == static_cast<std::size_t>(cols * rows);
  }

  // 在格子中心放置节点后做双线性插值，超出边界夹紧到边缘格。
  // P3 的 applyDepthDeformation 必须用同一套插值，否则离线标定与在线应用口径不一致。
  [[nodiscard]] double scaleAt(double u, double v, int width, int height) const {
    const double x = std::clamp(u * cols / static_cast<double>(width) - 0.5, 0.0,
                                static_cast<double>(cols - 1));
    const double y = std::clamp(v * rows / static_cast<double>(height) - 0.5, 0.0,
                                static_cast<double>(rows - 1));
    const int x0 = std::clamp(static_cast<int>(std::floor(x)), 0, cols - 1);
    const int y0 = std::clamp(static_cast<int>(std::floor(y)), 0, rows - 1);
    const int x1 = std::min(x0 + 1, cols - 1);
    const int y1 = std::min(y0 + 1, rows - 1);
    const double tx = x - x0;
    const double ty = y - y0;
    const auto at = [this](int column, int row) {
      return scales[static_cast<std::size_t>(row * cols + column)];
    };
    const double top = at(x0, y0) * (1.0 - tx) + at(x1, y0) * tx;
    const double bottom = at(x0, y1) * (1.0 - tx) + at(x1, y1) * tx;
    return top * (1.0 - ty) + bottom * ty;
  }
};

std::optional<InjectedField> loadInjectedField(const std::string& path) {
  std::ifstream file(path);
  if (!file) {
    spdlog::error("注入场读取失败：{}", path);
    return std::nullopt;
  }
  InjectedField field;
  std::string line;
  std::vector<double> scales;
  bool collecting = false;
  while (std::getline(file, line)) {
    const std::size_t comment = line.find('#');
    if (comment != std::string::npos) line.erase(comment);
    if (line.find("gridColumns:") != std::string::npos) {
      field.cols = std::stoi(line.substr(line.find(':') + 1));
    } else if (line.find("gridRows:") != std::string::npos) {
      field.rows = std::stoi(line.substr(line.find(':') + 1));
    } else if (line.find("scales:") != std::string::npos) {
      collecting = true;
      const std::size_t bracket = line.find('[');
      if (bracket != std::string::npos) line = line.substr(bracket + 1);
    }
    if (!collecting) continue;
    for (std::size_t index = 0; index < line.size(); ++index) {
      if (line[index] == ']') {
        collecting = false;
        break;
      }
      if (line[index] == ',' || line[index] == ' ') continue;
      const std::size_t start = index;
      while (index < line.size() && (std::isdigit(static_cast<unsigned char>(line[index])) != 0 ||
                                     line[index] == '-' || line[index] == '+' ||
                                     line[index] == '.' || line[index] == 'e' ||
                                     line[index] == 'E')) {
        index += 1;
      }
      if (index > start) scales.push_back(std::stod(line.substr(start, index - start)));
      if (index > 0) index -= 1;
    }
  }
  field.scales = scales;
  if (!field.valid()) {
    spdlog::error("注入场不合法：{}×{} 却读到 {} 个尺度（{}）", field.rows, field.cols,
                  field.scales.size(), path);
    return std::nullopt;
  }
  return field;
}

// 把形变场乘进深度图。无效深度（0/NaN）保持原样，避免把空洞填成观测。
void injectField(cv::Mat& depth, const InjectedField& field) {
  if (depth.empty() || depth.type() != CV_32F) return;
  const int width = depth.cols;
  const int height = depth.rows;
  for (int v = 0; v < height; ++v) {
    auto* row = depth.ptr<float>(v);
    for (int u = 0; u < width; ++u) {
      const float value = row[u];
      if (!std::isfinite(value) || value <= 0.0F) continue;
      row[u] = static_cast<float>(value * field.scaleAt(u + 0.5, v + 0.5, width, height));
    }
  }
}

// 用测得的深度反投到世界系：先用相机模型把像素化成归一化射线，再乘深度、
// 再按位姿搬到世界系。必须走相机模型而不是手写针孔——手写版与地图点几何口径
// 不一致（docs/VIEWER-DATA-DELIVERY.md:253）。TUM 数据集自带校准（fr1 的
// intrinsics.txt）是零畸变，所以这里走 `unproject` 与纯针孔等价，但换序列
// （fr3 鱼眼）时不至于静默错。
std::optional<Vec3> backProject(const Mat4& pose, const sfc_slam::camera::PinholeRgbdCamera& camera,
                                double u, double v, double depth) {
  const auto ray = camera.unproject(sfc_slam::camera::Pixel(u, v));
  if (!ray.has_value()) return std::nullopt;
  const Vec3 cameraPoint = (*ray) * depth;
  return Vec3(pose.block<3, 3>(0, 0) * cameraPoint + pose.block<3, 1>(0, 3));
}

// 把世界点投到另一帧，返回 (u, v, z)；z ≤ 0 表示落在相机背后，畸变域外返回空。
std::optional<Eigen::Vector3d> projectInto(const Mat4& pose,
                                           const sfc_slam::camera::PinholeRgbdCamera& camera,
                                           const Vec3& worldPoint) {
  const Vec3 relative = pose.block<3, 3>(0, 0).transpose() *
                        (worldPoint - pose.block<3, 1>(0, 3));
  if (relative.z() <= 1e-6) return std::nullopt;
  const auto pixel = camera.project(relative);
  if (!pixel.has_value()) return std::nullopt;
  return Eigen::Vector3d(pixel->x(), pixel->y(), relative.z());
}

struct Collector {
  const Options* options = nullptr;
  const sfc_slam::camera::PinholeRgbdCamera* camera = nullptr;
  std::vector<Equation>* equations = nullptr;
  int imageWidth = 640;
  int imageHeight = 480;
  std::size_t pixels = 0;
  std::size_t candidates = 0;
};

std::size_t collectFromPixel(const CachedFrame& center, const std::vector<CachedFrame>& window,
                             std::size_t centerPosition, int u, int v, Collector& collector) {
  const Options& options = *collector.options;
  const double depth = sampleDepth(center.depth, u, v);
  if (depth < options.minDepthMeters || depth > options.maxDepthMeters) return 0;
  const int width = center.depth.cols;
  const int height = center.depth.rows;
  const std::optional<Vec3> world =
      backProject(center.pose, *collector.camera, u, v, depth);
  if (!world.has_value()) return 0;
  const int ownCell = cellIndex(u, v, options.gridCols, options.gridRows, width, height);
  const double logDepth = std::log(depth);
  std::size_t added = 0;
  for (const int offset : options.offsets) {
    const long target = static_cast<long>(centerPosition) + offset;
    if (target < 0 || target >= static_cast<long>(window.size())) continue;
    const CachedFrame& other = window[static_cast<std::size_t>(target)];
    const std::optional<Eigen::Vector3d> projection =
        projectInto(other.pose, *collector.camera, *world);
    if (!projection.has_value()) continue;
    const double z = (*projection).z();
    if (z < options.minDepthMeters || z > options.maxDepthMeters) continue;
    if ((*projection).x() < 2.0 || (*projection).y() < 2.0 ||
        (*projection).x() > static_cast<double>(width) - 3.0 ||
        (*projection).y() > static_cast<double>(height) - 3.0) {
      continue;
    }
    const int tu = static_cast<int>(std::lround((*projection).x()));
    const int tv = static_cast<int>(std::lround((*projection).y()));
    if (sampleDepth(other.depth, tu, tv) < options.minDepthMeters) continue;
    const double rhs = std::log(z) - logDepth;
    if (std::abs(rhs) > options.maxLogRatio) continue;
    const int targetCell = cellIndex((*projection).x(), (*projection).y(), options.gridCols,
                                     options.gridRows, width, height);
    if (targetCell == ownCell) continue;
    Equation equation;
    equation.first = ownCell;
    equation.second = targetCell;
    equation.rhs = static_cast<float>(rhs);
    equation.depth = static_cast<float>(depth);
    collector.equations->push_back(equation);
    ++added;
  }
  return added;
}

void collectFromFrame(const CachedFrame& center, const std::vector<CachedFrame>& window,
                      std::size_t centerPosition, Collector& collector) {
  const Options& options = *collector.options;
  const int width = center.depth.cols;
  const int height = center.depth.rows;
  collector.imageWidth = width;
  collector.imageHeight = height;
  for (int v = 2; v < height - 2; v += options.sampleStep) {
    for (int u = 2; u < width - 2; u += options.sampleStep) {
      collector.pixels += 1;
      collector.candidates += collectFromPixel(center, window, centerPosition, u, v, collector);
    }
  }
}

// 解 (1)：48 个未知数的加权最小二乘，Huber IRLS 三轮，脊项 1e-6 只为数值稳定。
// 规范自由度：给所有 log s 同时加常数不改变 (1) 的值，故解完按方程加权平均归零，
// 使格间几何均值为 1 —— 序列级常数尺度留给 depthScaleCorrection，两者不重叠。
bool solveGrid(const std::vector<Equation>& equations, const Options& options,
               Eigen::VectorXd& logScale, std::vector<std::size_t>& cellCount,
               std::vector<double>& residualMedian) {
  const int terms = options.gridCols * options.gridRows;
  Eigen::MatrixXd normal = Eigen::MatrixXd::Zero(terms, terms);
  Eigen::VectorXd rhs = Eigen::VectorXd::Zero(terms);
  Eigen::VectorXd weights = Eigen::VectorXd::Ones(static_cast<Eigen::Index>(equations.size()));
  logScale = Eigen::VectorXd::Zero(terms);
  residualMedian.assign(terms, 0.0);
  cellCount.assign(static_cast<std::size_t>(terms), 0);

  std::vector<double> residuals(equations.size(), 0.0);
  for (int iteration = 0; iteration <= options.iterations; ++iteration) {
    normal.setZero();
    rhs.setZero();
    for (std::size_t index = 0; index < equations.size(); ++index) {
      const Equation& equation = equations[index];
      const double weight = weights[static_cast<Eigen::Index>(index)];
      if (weight <= 0.0) continue;
      normal(equation.first, equation.first) += weight;
      normal(equation.second, equation.second) += weight;
      normal(equation.first, equation.second) -= weight;
      normal(equation.second, equation.first) -= weight;
      rhs(equation.first) += weight * equation.rhs;
      rhs(equation.second) -= weight * equation.rhs;
    }
    for (int term = 0; term < terms; ++term) normal(term, term) += 1e-6;
    const Eigen::LDLT<Eigen::MatrixXd> decomposition(normal);
    if (decomposition.info() != Eigen::Success) return false;
    logScale = decomposition.solve(rhs);
    double weightSum = 0.0;
    double offset = 0.0;
    for (std::size_t index = 0; index < equations.size(); ++index) {
      const Equation& equation = equations[index];
      const double weight = weights[static_cast<Eigen::Index>(index)];
      const double prediction = logScale(equation.first) - logScale(equation.second);
      const double residual = equation.rhs - prediction;
      residuals[index] = residual;
      offset += weight * residual;
      weightSum += weight;
    }
    if (weightSum > 0.0) logScale.array() += offset / weightSum;
    if (iteration == options.iterations) break;
    for (std::size_t index = 0; index < equations.size(); ++index) {
      const double magnitude = std::abs(residuals[index]);
      weights[static_cast<Eigen::Index>(index)] =
          magnitude <= options.huberLog ? 1.0 : options.huberLog / magnitude;
    }
  }

  std::vector<std::vector<double>> perCell(static_cast<std::size_t>(terms));
  for (std::size_t index = 0; index < equations.size(); ++index) {
    if (weights[static_cast<Eigen::Index>(index)] <= 0.0) continue;
    perCell[static_cast<std::size_t>(equations[index].first)].push_back(std::abs(residuals[index]));
    perCell[static_cast<std::size_t>(equations[index].second)].push_back(std::abs(residuals[index]));
    cellCount[static_cast<std::size_t>(equations[index].first)] += 1;
    cellCount[static_cast<std::size_t>(equations[index].second)] += 1;
  }
  for (int term = 0; term < terms; ++term) {
    std::vector<double>& values = perCell[static_cast<std::size_t>(term)];
    if (values.empty()) continue;
    std::sort(values.begin(), values.end());
    residualMedian[static_cast<std::size_t>(term)] = values[values.size() / 2];
  }
  return true;
}

// 6 项低阶面：1, x, y, xy, x², y²（x, y 为 ±1 归一化像平面坐标）。
Eigen::Matrix<double, 1, kPolyTerms> polyFeatures(double u, double v, int width, int height) {
  const double x = 2.0 * u / static_cast<double>(width) - 1.0;
  const double y = 2.0 * v / static_cast<double>(height) - 1.0;
  Eigen::Matrix<double, 1, kPolyTerms> features;
  features << 1.0, x, y, x * y, x * x, y * y;
  return features;
}

double quantile(std::vector<double> values, double fraction) {
  if (values.empty()) return 0.0;
  std::sort(values.begin(), values.end());
  const std::size_t index = static_cast<std::size_t>(std::min(
      values.size() - 1, static_cast<std::size_t>(fraction * static_cast<double>(values.size()))));
  return values[index];
}

}  // namespace

int main(int argc, char** argv) {
  const std::optional<Options> options = parseOptions(argc, argv);
  if (!options.has_value()) return 1;

  const auto settingsResult = loadSettings(options->settingsPath);
  if (const auto* errors = std::get_if<sfc_slam::io::SettingsErrors>(&settingsResult)) {
    std::vector<std::string> messages;
    for (const auto& error : *errors) messages.push_back(error.field + ": " + error.message);
    spdlog::error("配置读取失败：{}", joinErrors(messages));
    return 1;
  }
  const sfc_slam::io::Settings settings = std::get<sfc_slam::io::Settings>(settingsResult);
  const CameraIntrinsics intrinsics = settings.camera.intrinsics;

  // 用管线自己的相机模型做去畸变/投影，避免探针引入针孔近似偏差。
  std::optional<sfc_slam::camera::PinholeRgbdCamera> camera;
  try {
    camera.emplace(intrinsics);
  } catch (const std::invalid_argument& error) {
    spdlog::error("内参非法（{}），检查分辨率与焦距是否齐全", error.what());
    return 1;
  }

  const auto trajectoryResult = parseTrajectoryFile(options->trajectoryPath);
  if (const auto* errors = std::get_if<sfc_slam::io::TrajectoryErrors>(&trajectoryResult)) {
    std::vector<std::string> messages;
    for (const auto& error : *errors) messages.push_back(error.message);
    spdlog::error("轨迹读取失败：{}", joinErrors(messages));
    return 1;
  }
  std::vector<TrajectorySample> poses =
      std::get<std::vector<TrajectorySample>>(trajectoryResult);
  std::string poseSource = "估计轨迹";
  if (!options->truthPath.empty()) {
    const auto truthResult = parseTrajectoryFile(options->truthPath);
    if (const auto* errors = std::get_if<sfc_slam::io::TrajectoryErrors>(&truthResult)) {
      std::vector<std::string> messages;
      for (const auto& error : *errors) messages.push_back(error.message);
      spdlog::error("真值读取失败：{}", joinErrors(messages));
      return 1;
    }
    poses = std::get<std::vector<TrajectorySample>>(truthResult);
    poseSource = "真值轨迹（oracle，只作诊断上限）";
  }
  if (poses.empty()) {
    spdlog::error("位姿为空");
    return 1;
  }
  spdlog::info("位姿源：{}，{} 条", poseSource, poses.size());

  TumRgbdSourceConfig sourceConfig;
  sourceConfig.datasetPath = settings.dataSource.datasetPath;
  sourceConfig.associationsFile = settings.dataSource.associationsFile;
  sourceConfig.depthScale = settings.camera.depthScale;
  sourceConfig.depthMin = settings.camera.depthMin;
  sourceConfig.depthMax = settings.camera.depthMax;
  sourceConfig.depthScaleCorrection = settings.camera.depthScaleCorrection;
  auto opened = TumRgbdSource::open(sourceConfig);
  if (const auto* errors = std::get_if<sfc_slam::io::FrameSourceErrors>(&opened)) {
    std::vector<std::string> messages;
    for (const auto& error : *errors) messages.push_back(error.message);
    spdlog::error("数据集打开失败：{}", joinErrors(messages));
    return 1;
  }
  std::unique_ptr<TumRgbdSource> source =
      std::get<std::unique_ptr<TumRgbdSource>>(std::move(opened));

  const int maxOffset = std::max(std::abs(options->offsets.front()), options->offsets.back());
  const std::size_t windowSize = static_cast<std::size_t>(2 * maxOffset + 1);
  std::vector<CachedFrame> window;
  window.reserve(windowSize);
  std::vector<Equation> equations;
  Collector collector;
  collector.options = &*options;
  collector.camera = &*camera;
  collector.equations = &equations;

  std::size_t frameIndex = 0;
  std::size_t processedFrames = 0;
  std::optional<InjectedField> injected;
  if (!options->injectPath.empty()) {
    injected = loadInjectedField(options->injectPath);
    if (!injected.has_value()) return 1;
    spdlog::info("注入形变场：{}（{}×{}），量出来的场应与它逐格一致才是可信测量",
                 options->injectPath, injected->rows, injected->cols);
  }
  while (!source->isDone()) {
    const std::optional<Frame> next = source->next();
    if (!next.has_value()) break;
    CachedFrame cached;
    cached.timestamp = next->timestamp;
    cached.depth = next->depthMeters;
    if (injected.has_value() && !cached.depth.empty()) injectField(cached.depth, *injected);
    cached.index = frameIndex++;
    const std::optional<TrajectorySample> pose = nearestSample(poses, cached.timestamp);
    if (!pose.has_value() || cached.depth.empty()) {
      window.clear();
      continue;
    }
    cached.pose = pose->pose;
    window.push_back(cached);
    if (window.size() < windowSize) continue;
    const std::size_t centerPosition = windowSize / 2;
    if (window[centerPosition].index % static_cast<std::size_t>(options->stride) == 0) {
      collectFromFrame(window[centerPosition], window, centerPosition, collector);
      processedFrames += 1;
      if (processedFrames % 50 == 0) {
        spdlog::info("已处理 {} 帧，{} 个像素，{} 条方程", processedFrames, collector.pixels,
                     equations.size());
      }
    }
    window.erase(window.begin());
  }

  if (equations.size() < 10000) {
    spdlog::error("有效方程只有 {} 条，样本不足（加大 --stride 覆盖 / 检查位姿覆盖）",
                  equations.size());
    return 1;
  }

  const int terms = options->gridCols * options->gridRows;
  Eigen::VectorXd logScale;
  std::vector<std::size_t> cellCount;
  std::vector<double> residualMedian;
  if (!solveGrid(equations, *options, logScale, cellCount, residualMedian)) {
    spdlog::error("法方程求解失败");
    return 1;
  }

  // 极差：只用覆盖足够多的格子，避免边缘格被少量方程拉偏。
  const double minCellShare = options->minCellFraction * static_cast<double>(equations.size());
  std::vector<double> qualified;
  for (int term = 0; term < terms; ++term) {
    if (static_cast<double>(cellCount[static_cast<std::size_t>(term)]) < minCellShare) continue;
    qualified.push_back(logScale(term));
  }
  if (qualified.size() < 2) {
    spdlog::error("覆盖合格的格子只有 {} 个，无法比较格间差异（降 --min-cell 或加大采样）",
                  qualified.size());
    return 1;
  }
  const auto [minLog, maxLog] = std::minmax_element(qualified.begin(), qualified.end());
  const double spread = *maxLog - *minLog;

  spdlog::info("=== 1 样本 ===");
  spdlog::info("帧 {} / 像素 {} / 候选 {} / 方程 {}（位姿源：{}）", processedFrames,
               collector.pixels, collector.candidates, equations.size(), poseSource);
  spdlog::info("覆盖合格的格子 {} / {}（门槛 ≥{:.0f} 条方程）", qualified.size(), terms,
               minCellShare);

  spdlog::info("=== 2 逐格尺度 s = exp(log s)（行优先，{}×{}）===", options->gridRows,
               options->gridCols);
  for (int row = 0; row < options->gridRows; ++row) {
    std::string line;
    for (int column = 0; column < options->gridCols; ++column) {
      const int term = row * options->gridCols + column;
      line += fmt::format("{:8.5f}", std::exp(logScale(term)));
    }
    spdlog::info("{}", line);
  }
  spdlog::info("=== 3 逐格覆盖（方程数）===");
  for (int row = 0; row < options->gridRows; ++row) {
    std::string line;
    for (int column = 0; column < options->gridCols; ++column) {
      const int term = row * options->gridCols + column;
      line += fmt::format("{:8d}", cellCount[static_cast<std::size_t>(term)]);
    }
    spdlog::info("{}", line);
  }

  spdlog::info("=== 4 判据 ===");
  spdlog::info("格间 log s 极差 = {:.5f}（尺度比 max/min = {:.5f}，{:.3f}%）", spread,
               std::exp(spread), 100.0 * (std::exp(spread) - 1.0));
  spdlog::info("判读：>0.5% ⇒ 深度误差在像平面上非常定，A1 立项；≤0.5% ⇒ A1 不成立，回 A2/B");

  // 低阶面拟合：给「用 6 个多项式系数代替 48 格」提供依据。
  Eigen::MatrixXd design(terms, kPolyTerms);
  Eigen::VectorXd targets(terms);
  const double imageWidth = static_cast<double>(collector.imageWidth);
  const double imageHeight = static_cast<double>(collector.imageHeight);
  for (int row = 0; row < options->gridRows; ++row) {
    for (int column = 0; column < options->gridCols; ++column) {
      const int term = row * options->gridCols + column;
      const double u = (column + 0.5) * imageWidth / options->gridCols;
      const double v = (row + 0.5) * imageHeight / options->gridRows;
      design.row(term) = polyFeatures(u, v, collector.imageWidth, collector.imageHeight);
      targets(term) = logScale(term);
    }
  }
  const Eigen::VectorXd poly =
      (design.transpose() * design + 1e-9 * Eigen::MatrixXd::Identity(kPolyTerms, kPolyTerms))
          .ldlt()
          .solve(design.transpose() * targets);
  const Eigen::VectorXd prediction = design * poly;
  const double totalEnergy = (targets.array() - targets.mean()).square().sum();
  const double residualEnergy = (targets - prediction).array().square().sum();
  double polyMin = std::numeric_limits<double>::infinity();
  double polyMax = -polyMin;
  for (int row = 0; row < options->gridRows; ++row) {
    for (int column = 0; column < options->gridCols; ++column) {
      const double u = (column + 0.5) * imageWidth / options->gridCols;
      const double v = (row + 0.5) * imageHeight / options->gridRows;
      const double value =
          polyFeatures(u, v, collector.imageWidth, collector.imageHeight).dot(poly);
      polyMin = std::min(polyMin, value);
      polyMax = std::max(polyMax, value);
    }
  }
  spdlog::info("=== 5 低阶面（6 项）对照 ===");
  spdlog::info("R² = {:.4f}，低阶面极差 = {:.5f}（{:.3f}%）", 1.0 - residualEnergy / totalEnergy,
               polyMax - polyMin, 100.0 * (std::exp(polyMax - polyMin) - 1.0));

  if (!options->outputPath.empty()) {
    std::ofstream csv(options->outputPath);
    csv << "row,column,scale,equations,residual_median\n";
    for (int row = 0; row < options->gridRows; ++row) {
      for (int column = 0; column < options->gridCols; ++column) {
        const int term = row * options->gridCols + column;
        csv << row << ',' << column << ',' << std::exp(logScale(term)) << ','
            << cellCount[static_cast<std::size_t>(term)] << ','
            << residualMedian[static_cast<std::size_t>(term)] << "\n";
      }
    }
    spdlog::info("逐格结果已写入 {}", options->outputPath);
  }

  if (!options->fieldPath.empty()) {
    std::ofstream field(options->fieldPath);
    field << "# 由 sfc_probe_depth_field 生成：" << poseSource << "\n";
    field << "# 格间 log s 极差 " << spread << "（尺度比 "
          << std::exp(spread) << "）\n";
    field << "gridColumns: " << options->gridCols << "\n";
    field << "gridRows: " << options->gridRows << "\n";
    field << "scales: [";
    for (int term = 0; term < terms; ++term) {
      if (term != 0) field << ", ";
      field << fmt::format("{:.6f}", std::exp(logScale(term)));
    }
    field << "]\n";
    spdlog::info("形变场已写入 {}", options->fieldPath);
  }
  return 0;
}
