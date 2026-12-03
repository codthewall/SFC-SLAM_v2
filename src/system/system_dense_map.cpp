#include "system/system_dense_map.h"

#include <algorithm>
#include <chrono>
#include <unordered_set>

#include <spdlog/spdlog.h>

#include "system/dense_map_geometry.h"

namespace sfc_slam::system {
namespace {

/// 队列上限：一个在融合 + 三个在排。再多就丢最旧的——稠密点云晚一帧没人看得出，
/// 但队列无限长会把内存吃穿。
constexpr std::size_t kMaxPendingFrames = 4;

}  // namespace

DenseMapService::DenseMapService(const DenseMapConfig& config) : mConfig(config) {}

DenseMapService::~DenseMapService() { stop(); }

bool DenseMapService::start() {
  const std::lock_guard<std::mutex> lock(mMutex);
  if (mRunning) {
    return true;
  }
  if (!(mConfig.voxelSizeMeters > 0.0)) {
    spdlog::error("DenseMap: 体素边长 {} 非法，稠密重建不启动", mConfig.voxelSizeMeters);
    return false;
  }
  mStop = false;
  mRunning = true;
  mWorker = std::thread(&DenseMapService::runLoop, this);
  spdlog::info("DenseMap: 后台融合线程已启动（{:.3f} m 体素，步长 {}，深度 {:.2f}–{:.2f} m）",
               mConfig.voxelSizeMeters, mConfig.pixelStride, mConfig.minDepthMeters,
               mConfig.maxDepthMeters);
  return true;
}

void DenseMapService::stop() {
  {
    const std::lock_guard<std::mutex> lock(mMutex);
    if (!mRunning) {
      return;
    }
    mStop = true;
    mDiscarded += mPending.size();
    mPending.clear();
  }
  mWorkAvailable.notify_all();
  if (mWorker.joinable()) {
    mWorker.join();
  }
  const std::lock_guard<std::mutex> lock(mMutex);
  mRunning = false;
  if (mPublished != nullptr) {
    spdlog::info("DenseMap: 停止，已发布 {} 个点 / {} 个三角形（融合 {} 关键帧），丢弃 {} 帧",
                 mPublished->points.size(), mPublished->triangleIndices.size() / 3U,
                 mPublished->integratedKeyFrames, mDiscarded + mDroppedWhileBusy);
  }
}

void DenseMapService::setConfig(const DenseMapConfig& config) {
  const std::lock_guard<std::mutex> lock(mMutex);
  mConfig = config;
  // 体素边长/深度窗口一变，已缓存的相机系点也得重新过滤，只能整份重算。
  if (!mCached.empty()) {
    mRebuildFrom = 0;
    ++mWorkSerial;
    mWorkAvailable.notify_one();
  }
}

DenseMapConfig DenseMapService::config() const {
  const std::lock_guard<std::mutex> lock(mMutex);
  return mConfig;
}

bool DenseMapService::submitFrame(std::uint64_t keyFrameId, double timestamp,
                                  const utils::Mat4& pose, const cv::Mat& depthMeters,
                                  const cv::Mat& colorBgr,
                                  std::shared_ptr<const camera::Camera> camera) {
  if (depthMeters.empty() || camera == nullptr) {
    return false;
  }
  const std::lock_guard<std::mutex> lock(mMutex);
  if (!mRunning || mStop) {
    return false;
  }
  if (mCached.count(keyFrameId) > 0) {
    return false;
  }
  if (mPending.size() >= kMaxPendingFrames) {
    ++mDroppedWhileBusy;
    mPending.pop_front();
  }
  Request request;
  request.id = keyFrameId;
  request.timestamp = timestamp;
  request.pose = pose;
  // 深拷贝是「主循环单帧增幅 ≤5%」的对价：几何计算全在后台，主线程只搬内存。
  request.depthMeters = depthMeters.clone();
  request.colorBgr = colorBgr.clone();
  request.camera = std::move(camera);
  mPending.push_back(std::move(request));
  ++mWorkSerial;
  mWorkAvailable.notify_one();
  return true;
}

void DenseMapService::refreshPoses(const std::vector<std::pair<std::uint64_t, utils::Mat4>>& poses) {
  const std::lock_guard<std::mutex> lock(mMutex);
  bool changed = false;
  for (const auto& entry : poses) {
    const auto found = mPoses.find(entry.first);
    if (found == mPoses.end() || (found->second - entry.second).norm() < 1.0e-12) {
      continue;
    }
    found->second = entry.second;
    changed = true;
  }
  if (!changed) {
    return;
  }
  mRebuildFrom = 0;
  ++mWorkSerial;
  mWorkAvailable.notify_one();
}

void DenseMapService::invalidateFrom(std::uint64_t keyFrameId) {
  const std::lock_guard<std::mutex> lock(mMutex);
  std::erase_if(mCached, [keyFrameId](const auto& entry) { return entry.first >= keyFrameId; });
  std::erase_if(mPoses, [keyFrameId](const auto& entry) { return entry.first >= keyFrameId; });
  mRebuildFrom = 0;
  ++mWorkSerial;
  mWorkAvailable.notify_one();
}

void DenseMapService::discardKeyFrame(std::uint64_t keyFrameId) {
  const std::lock_guard<std::mutex> lock(mMutex);
  if (mCached.erase(keyFrameId) == 0U && mPoses.erase(keyFrameId) == 0U) {
    return;
  }
  mRebuildFrom = 0;
  ++mWorkSerial;
  mWorkAvailable.notify_one();
}

bool DenseMapService::pruneMissing(const std::vector<std::uint64_t>& liveIds) {
  const std::lock_guard<std::mutex> lock(mMutex);
  if (mCached.empty()) {
    return false;
  }
  std::unordered_set<std::uint64_t> live(liveIds.begin(), liveIds.end());
  const std::size_t removed = std::erase_if(
      mCached, [&live](const auto& entry) { return live.count(entry.first) == 0; });
  if (removed == 0U) {
    return false;
  }
  std::erase_if(mPoses, [&live](const auto& entry) { return live.count(entry.first) == 0; });
  mRebuildFrom = 0;
  ++mWorkSerial;
  mWorkAvailable.notify_one();
  return true;
}

std::shared_ptr<const DenseMapSnapshot> DenseMapService::snapshot() const {
  const std::lock_guard<std::mutex> lock(mMutex);
  return mPublished;
}

bool DenseMapService::busy() const {
  const std::lock_guard<std::mutex> lock(mMutex);
  return !mPending.empty() || mRebuildFrom.has_value() || mDoneSerial < mWorkSerial;
}

std::size_t DenseMapService::cachedKeyFrames() const {
  const std::lock_guard<std::mutex> lock(mMutex);
  return mCached.size();
}

bool DenseMapService::flush(std::uint32_t timeoutMillis) {
  std::unique_lock<std::mutex> lock(mMutex);
  return mIdle.wait_for(lock, std::chrono::milliseconds(timeoutMillis), [this] {
    return mPending.empty() && !mRebuildFrom.has_value() && mDoneSerial >= mWorkSerial;
  });
}

void DenseMapService::runLoop() {
  std::unique_lock<std::mutex> lock(mMutex);
  while (true) {
    mWorkAvailable.wait(lock, [this] {
      return mStop || !mPending.empty() || mRebuildFrom.has_value();
    });
    if (mStop) {
      return;
    }

    std::vector<Request> batch;
    while (!mPending.empty() && batch.size() < kMaxPendingFrames) {
      batch.push_back(std::move(mPending.front()));
      mPending.pop_front();
    }
    const std::uint64_t serial = mWorkSerial;
    const DenseMapConfig config = mConfig;
    std::vector<dense::FrameContribution> contributions;
    contributions.reserve(mCached.size() + batch.size());
    for (const auto& entry : mCached) {
      const auto pose = mPoses.find(entry.first);
      if (pose != mPoses.end()) {
        contributions.push_back(dense::FrameContribution{pose->second, entry.second});
      }
    }
    lock.unlock();

    // 新帧的采样在锁外做（这是最贵的一步），只有写回缓存时才加锁。
    for (const Request& request : batch) {
      auto prepared = std::make_shared<PreparedFrame>(prepare(request, config));
      lock.lock();
      if (!prepared->cameraPoints.empty()) {
        mCached[prepared->id] = prepared;
        mPoses[prepared->id] = request.pose;
        contributions.push_back(dense::FrameContribution{request.pose, prepared});
      } else {
        ++mDiscarded;
      }
      lock.unlock();
    }

    const auto started = std::chrono::steady_clock::now();
    DenseMapSnapshot built = dense::buildSnapshot(contributions, config);
    const double elapsed = std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - started)
                               .count();
    auto snapshot = std::make_shared<DenseMapSnapshot>(std::move(built));

    lock.lock();
    snapshot->integratedKeyFrames = mCached.size();
    snapshot->buildMillis = elapsed;
    snapshot->revision = ++mRevision;
    mRebuildFrom.reset();
    if (serial > mDoneSerial) {
      mDoneSerial = serial;
    }
    mPublished = std::move(snapshot);
    if (mPending.empty() && mDoneSerial >= mWorkSerial) {
      mIdle.notify_all();
    }
    spdlog::debug("DenseMap: 快照 r{}，{} 点 / {} 三角形，融合 {} 帧，重建 {:.1f} ms",
                  mPublished->revision, mPublished->points.size(),
                  mPublished->triangleIndices.size() / 3U, mPublished->integratedKeyFrames,
                  mPublished->buildMillis);
  }
}

DenseMapService::PreparedFrame DenseMapService::prepare(const Request& request,
                                                        const DenseMapConfig& config) const {
  PreparedFrame prepared;
  prepared.id = request.id;
  prepared.timestamp = request.timestamp;
  const camera::CameraIntrinsics& intrinsics = request.camera->intrinsics();
  const int stride = std::max(1, config.pixelStride);
  const int rows = std::min(request.depthMeters.rows, intrinsics.height);
  const int cols = std::min(request.depthMeters.cols, intrinsics.width);
  const bool hasColor = !request.colorBgr.empty();
  for (int v = 0; v < rows; v += stride) {
    for (int u = 0; u < cols; u += stride) {
      const float depth = request.depthMeters.at<float>(v, u);
      if (!(depth >= static_cast<float>(config.minDepthMeters)) ||
          !(depth <= static_cast<float>(config.maxDepthMeters))) {
        continue;
      }
      // 走 `Camera::unproject` 而不是手写 pinhole：TUM 的 k1/k2 不为零，手写就与
      // 地图点的几何口径不一致（D5 §5.2 缺口①的另一半）。
      const std::optional<camera::Point3> ray = request.camera->unproject(camera::Pixel(u, v));
      if (!ray.has_value()) {
        continue;
      }
      prepared.cameraPoints.push_back(((*ray) * static_cast<double>(depth)).cast<float>());
      Eigen::Vector3f color(1.0F, 1.0F, 1.0F);
      if (hasColor && v < request.colorBgr.rows && u < request.colorBgr.cols) {
        const cv::Vec3b bgr = request.colorBgr.at<cv::Vec3b>(v, u);
        color = Eigen::Vector3f(static_cast<float>(bgr[2]), static_cast<float>(bgr[1]),
                                static_cast<float>(bgr[0])) /
                255.0F;
      }
      prepared.colors.push_back(color);
    }
  }
  return prepared;
}

}  // namespace sfc_slam::system
