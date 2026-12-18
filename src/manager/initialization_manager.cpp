#include <algorithm>

#include "eskf_localizer/manager/initialization_manager.hpp"

namespace eskf_localizer {

/** @brief Cache a map-to-base pose and preserve the pose message Header time. */
void InitializationManager::setPose(const Eigen::Vector3d& p, const Eigen::Matrix3d& R, int64_t t)
{
  p_base_ = p;
  R_ = R;
  stamp_ns_ = t;
  pose_ready_ = true;
  state_ = imu_ready_ ? TrackingState::INITIALIZED : TrackingState::WAITING_IMU;
}

/** @brief Record first-IMU readiness using the sample's sensor Header timestamp. */
void InitializationManager::setImu(const ImuSample& imu)
{
  imu_stamp_ns_ = imu.stamp_ns;
  imu_ready_ = imu.stamp_ns > 0;
  if (pose_ready_ && imu_ready_) {
    state_ = TrackingState::INITIALIZED;
  }
}

/** @brief Drop a rejected pose so a later global-init result can replace it. */
void InitializationManager::clearPose()
{
  pose_ready_ = false;
  stamp_ns_ = 0;
  state_ = TrackingState::UNINITIALIZED;
}

/**
 * @brief Decide how the latched pose transfers into the current IMU epoch.
 *
 * A zero Header or a Header within `kCurrentPoseToleranceNs` of the newest IMU
 * is the manual "current pose" mode. An older pose is only transferred at its
 * own time, by replaying buffered IMU samples from that time; if the ring no
 * longer covers it, at most `kMaxAlignmentNs` of bounded alignment is allowed.
 * Otherwise the pose is rejected instead of being stamped as current.
 */
InitializationManager::InitTiming
InitializationManager::resolveTiming(const std::vector<ImuSample>& imu_history) const
{
  InitTiming t;
  if (!pose_ready_ || !imu_ready_) {
    return t;
  }
  t.decided = true;
  t.state_stamp_ns = imu_stamp_ns_;
  // A zero Header means "current pose"; there is no source time to age against.
  t.pose_age_ns = stamp_ns_ == 0 ? 0 : imu_stamp_ns_ - stamp_ns_;

  if (stamp_ns_ == 0) {
    t.current = true;
    return t;
  }
  if (t.pose_age_ns <= kCurrentPoseToleranceNs) {
    if (t.pose_age_ns < -kCurrentPoseToleranceNs) {
      t.reject = true;
      t.reason = "INITIALIZATION_POSE_IN_FUTURE";
      return t;
    }
    t.current = true;
    return t;
  }

  // Historical pose: replay from the last sample at or before the pose time.
  size_t first_after = imu_history.size();
  size_t last_before = imu_history.size();
  for (size_t i = 0; i < imu_history.size(); ++i) {
    if (imu_history[i].stamp_ns <= stamp_ns_) {
      last_before = i;
    } else {
      first_after = i;
      break;
    }
  }
  if (last_before != imu_history.size() && first_after < imu_history.size()) {
    // The replay checkpoint is the pose Header time; the buffered suffix is
    // submitted in order and catches the state up to the newest IMU.
    t.repropagate = true;
    t.state_stamp_ns = stamp_ns_;
    t.first_replay_index = first_after;
    return t;
  }
  if (t.pose_age_ns > 0 && t.pose_age_ns <= kMaxAlignmentNs) {
    t.aligned = true;
    return t;
  }
  t.reject = true;
  t.reason = "INITIALIZATION_HISTORY_INSUFFICIENT";
  return t;
}

/**
 * @brief Construct the nominal state at the IMU origin from the cached base pose.
 * @param lever IMU origin in base_link coordinates, metres.
 * @param state_stamp_ns State time chosen by `resolveTiming`, nanoseconds.
 * @param v_map Initial map-frame velocity of the IMU origin, metres/second.
 * @param position_offset_map Bounded-alignment displacement, metres.
 * @return Initial map-frame state with the frozen initial covariance.
 */
Estimate InitializationManager::initial(const Eigen::Vector3d& lever,
                                        int64_t state_stamp_ns,
                                        const Eigen::Vector3d& v_map,
                                        const Eigen::Vector3d& position_offset_map) const
{
  Estimate e;
  e.x.p = p_base_ + R_ * lever + position_offset_map;
  e.x.v = v_map;
  e.x.R = R_;
  e.x.stamp_ns = state_stamp_ns;
  e.P = initialCovariance();
  return e;
}
} // namespace eskf_localizer
