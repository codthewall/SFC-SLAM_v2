/**
 * @file tracking_session_fixture.h
 * @brief `TrackingSession` 单测的共用场景：合成地图 + 好帧/坏帧输入 + 结果取值助手。
 *
 * 为什么单独抽头文件（R-002）：状态机、重定位、接口/配置三块用例分放三个翻译单元，
 * 但它们共用同一套「必然成功」「必然失败」的帧，重复定义会让「失败帧到底怎么造的」
 * 出现三份不一致的版本。
 *
 * 失败帧用「整帧描述子错开」制造，成功帧用同一套夹具，两边都不依赖随机性。
 */

#pragma once

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <optional>

#include "map/map.h"
#include "tracking/tracking_session.h"
#include "tracker_fixture.h"

namespace sfc_slam::test {

using tracking::SessionError;
using tracking::SessionErrorCode;
using tracking::SessionOutcome;
using tracking::SessionResult;
using tracking::TrackResult;
using tracking::TrackingSession;
using tracking::TrackingSessionConfig;
using tracking::TrackingState;

/// 40 度（弧度）。MSVC 的 M_PI 需要 _USE_MATH_DEFINES，测试里直接用常量更省事。
inline constexpr double kFortyDegrees = 40.0 * 3.14159265358979323846 / 180.0;

/// 一套可复用的跟踪场景：相机、参考关键帧位姿、合成点集。
struct SessionRig {
  camera::PinholeRgbdCamera camera = makeCamera();
  utils::Mat4 referencePose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  TrackingFixture fixture = makeTrackingFixture(camera, referencePose, 80);

  /// 一份必然成功的帧观测（描述子与参考帧一致）。
  [[nodiscard]] features::Features goodFeatures() const {
    const utils::Mat4 truth = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.08, 0.0, 0.0));
    return observeFrame(camera, truth, fixture.points, 0);
  }

  /// 一份必然失败的帧观测（整帧描述子错开，匹配不到任何地图点）。
  [[nodiscard]] features::Features badFeatures() const {
    const utils::Mat4 truth = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.08, 0.0, 0.0));
    return observeFrame(camera, truth, fixture.points, 9999);
  }
};

/// 建一次地图，之后反复取「好帧/坏帧」的输入。
class SessionHarness {
 public:
  SessionHarness()
      : mMap(),
        mReference(addReferenceKeyFrame(mMap, mRig.fixture, mRig.camera, 0.0)) {}

  /// 造一个会话；`lostThreshold` 即连续失败多少帧判丢失。
  [[nodiscard]] TrackingSession makeSession(int lostThreshold = 3,
                                            bool retryWithFallbackPoses = true) const {
    TrackingSessionConfig config;
    config.lostAfterConsecutiveFailures = lostThreshold;
    config.retryWithFallbackPoses = retryWithFallbackPoses;
    return TrackingSession{tracking::Tracker{lenientTrackerConfig()}, config};
  }

  /// 好特征 + 任意位姿初值：用来制造「特征没问题，只是初值跑飞」的帧。
  [[nodiscard]] tracking::TrackInput goodWithInitialPose(double timestamp,
                                                         const utils::Mat4& initialPose) const {
    tracking::TrackInput input =
        makeTrackInput(mRig.goodFeatures(), timestamp, initialPose, mReference, mRig.camera);
    input.map = &mMap;
    return input;
  }

  /// 成功帧的输入。带上地图：重定位要在地图里检索候选关键帧。
  [[nodiscard]] tracking::TrackInput good(double timestamp) const {
    tracking::TrackInput input =
        makeTrackInput(mRig.goodFeatures(), timestamp, mRig.referencePose, mReference, mRig.camera);
    input.map = &mMap;
    return input;
  }

  /// 失败帧的输入。
  [[nodiscard]] tracking::TrackInput bad(double timestamp) const {
    tracking::TrackInput input =
        makeTrackInput(mRig.badFeatures(), timestamp, mRig.referencePose, mReference, mRig.camera);
    input.map = &mMap;
    return input;
  }

  [[nodiscard]] const map::Map& map() const { return mMap; }

 private:
  SessionRig mRig;
  map::Map mMap;
  const map::KeyFrame* mReference = nullptr;
};

/// 断言结果是成功，并取出跟踪结果。
[[nodiscard]] inline std::optional<TrackResult> trackResultOf(const SessionOutcome& outcome) {
  if (!std::holds_alternative<TrackResult>(outcome)) {
    return std::nullopt;
  }
  return std::get<TrackResult>(outcome);
}

/// 断言结果是单帧跟踪错误。
[[nodiscard]] inline const tracking::TrackingError* trackerErrorOf(const SessionOutcome& outcome) {
  return std::get_if<tracking::TrackingError>(&outcome);
}

/// 断言结果是会话级错误。
[[nodiscard]] inline const SessionError* sessionErrorOf(const SessionOutcome& outcome) {
  return std::get_if<SessionError>(&outcome);
}

/// 推进一帧但不关心本帧结果（多数用例只关心状态迁移）。`process` 标了 nodiscard，
/// 直接丢弃返回值会在 /W4 下报 C4834，所以统一走这里。
inline void advance(TrackingSession& session, const tracking::TrackInput& input) {
  const SessionResult ignored = session.process(input);
  static_cast<void>(ignored);
}

}  // namespace sfc_slam::test
