#include <algorithm>
#include <limits>
#include <cmath>

#include "eskf_localizer/manager/initialization_manager.hpp"

namespace eskf_localizer {
namespace {
constexpr int64_t kInitializationHistoryNs = 6000000000LL;
constexpr size_t kMaxInitializationImuHistory = 4096;
constexpr int64_t kSeedImuMaxAgeNs = 50000000LL;
}

/** @brief Cache a map-to-base pose and preserve the pose message Header time. */
void InitializationManager::setPose(const Eigen::Vector3d& p, const Eigen::Matrix3d& R, int64_t t)
{
  p_base_ = p;
  R_ = R;
  stamp_ns_ = t;
  pose_ready_ = true;
}

/** @brief Record first-IMU readiness using the sample's sensor Header timestamp. */
void InitializationManager::setImu(const ImuSample& imu)
{
  imu_stamp_ns_ = imu.stamp_ns;
  imu_ready_ = imu.stamp_ns > 0;
}

/** @brief Drop a rejected pose so a later global-init result can replace it. */
void InitializationManager::clearPose()
{
  pose_ready_ = false;
  stamp_ns_ = 0;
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
void InitializationManager::recordImuHistory(const ImuSample& sample)
{
  if (sample.stamp_ns > 0 &&
      (imu_history_.empty() || sample.stamp_ns > imu_history_.back().stamp_ns)) {
    imu_history_.push_back(sample);
    const int64_t cutoff = sample.stamp_ns - kInitializationHistoryNs;
    while (!imu_history_.empty() && imu_history_.front().stamp_ns < cutoff) {
      imu_history_.erase(imu_history_.begin());
    }
    if (imu_history_.size() > kMaxInitializationImuHistory) {
      imu_history_.erase(imu_history_.begin(),
                         imu_history_.begin() +
                             (imu_history_.size() - kMaxInitializationImuHistory));
    }
  }
}

/** @brief Nearest valid IMU sample for a seed time, within 50 ms. */
const ImuSample* InitializationManager::imuNear(int64_t target_ns, const ImuSample* latest) const
{
  const ImuSample* best = latest;
  int64_t best_dt =
      best ? std::abs(best->stamp_ns - target_ns) : std::numeric_limits<int64_t>::max();
  for (const auto& sample : imu_history_) {
    const int64_t dt = std::abs(sample.stamp_ns - target_ns);
    if (dt < best_dt) {
      best = &sample;
      best_dt = dt;
    }
  }
  return best_dt <= kSeedImuMaxAgeNs ? best : nullptr;
}

/**
 * @brief Select a planar velocity seed at the initialization time.
 *
 * The nearest adapter-valid Kistler sample is preferred, with Wheel as the
 * fallback. Seeds use the same lever-arm physics and observation variance as
 * the running filter; no synthetic lateral velocity is introduced.
 */
InitializationManager::VelocitySeed InitializationManager::velocitySeedAt(int64_t target_ns, const ImuSample* latest,
                                      const Eigen::Vector3d& imu_in_base,
                                      const Eigen::Vector3d& optical_in_imu,
                                      const Eigen::Matrix3d& R_imu_optical) const
{
  const OpticalVelocityMeasurement* optical = nullptr;
  int64_t optical_dt = std::numeric_limits<int64_t>::max();
  for (const auto& sample : optical_history_) {
    if (!sample.use_x) {
      continue;
    }
    const int64_t dt = std::abs(sample.stamp_ns - target_ns);
    if (dt < optical_dt) {
      optical = &sample;
      optical_dt = dt;
    }
  }
  const WheelVelocityMeasurement* wheel = nullptr;
  int64_t wheel_dt = std::numeric_limits<int64_t>::max();
  for (const auto& sample : wheel_history_) {
    const int64_t dt = std::abs(sample.stamp_ns - target_ns);
    if (dt < wheel_dt) {
      wheel = &sample;
      wheel_dt = dt;
    }
  }
  const bool use_optical = optical && optical_dt <= InitializationManager::kVelocitySeedWindowNs;
  const bool use_wheel = wheel && wheel_dt <= InitializationManager::kVelocitySeedWindowNs;
  if (!use_optical && !use_wheel) {
    return {};
  }

  const ImuSample* imu = imuNear(target_ns, latest);
  if (!imu) {
    return {};
  }

  const Eigen::Vector3d omega = imu->omega;
  VelocitySeed seed;
  // Kistler is the primary vx source; Wheel only seeds when no usable Kistler
  // sample covers the window, matching the running Fx arbitration.
  if (use_optical) {
    const Eigen::Vector3d v_body =
        R_imu_optical * Eigen::Vector3d(optical->xy.x(), optical->xy.y(), 0.0) -
        omega.cross(optical_in_imu);
    seed.v_map = rotation() * v_body;
    seed.source = "kistler";
    seed.vx = optical->xy.x();
  } else {
    const Eigen::Vector3d v_body =
        Eigen::Vector3d(wheel->speed_m_s, 0.0, 0.0) + omega.cross(imu_in_base);
    seed.v_map = rotation() * v_body;
    seed.source = "wheel";
    seed.vx = wheel->speed_m_s;
  }
  seed.valid = true;
  return seed;
}

/** @brief Retain adapter-valid Kistler samples for later seed selection. */
void InitializationManager::recordSeedCandidate(const OpticalVelocityMeasurement& sample)
{
  if (!sample.status_good || !sample.xy.allFinite() || sample.stamp_ns <= 0 || !sample.use_x) {
    return;
  }
  if (!optical_history_.empty() && sample.stamp_ns < optical_history_.back().stamp_ns) {
    return;
  }
  optical_history_.push_back(sample);
  const int64_t cutoff = sample.stamp_ns - kInitializationHistoryNs;
  while (!optical_history_.empty() && optical_history_.front().stamp_ns < cutoff) {
    optical_history_.pop_front();
  }
}

/** @brief Retain valid Wheel samples for later seed selection. */
void InitializationManager::recordSeedCandidate(const WheelVelocityMeasurement& sample)
{
  if (!sample.valid || !std::isfinite(sample.speed_m_s) || sample.stamp_ns <= 0) {
    return;
  }
  if (!wheel_history_.empty() && sample.stamp_ns < wheel_history_.back().stamp_ns) {
    return;
  }
  wheel_history_.push_back(sample);
  const int64_t cutoff = sample.stamp_ns - kInitializationHistoryNs;
  while (!wheel_history_.empty() && wheel_history_.front().stamp_ns < cutoff) {
    wheel_history_.pop_front();
  }
}

/** @brief Release pre-initialization history once an epoch exists. */
void InitializationManager::clearHistory()
{
  imu_history_.clear();
  optical_history_.clear();
  wheel_history_.clear();
}

} // namespace eskf_localizer
