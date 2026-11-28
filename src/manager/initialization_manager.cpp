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

/**
 * @brief Construct the nominal state at the IMU origin from the cached base pose.
 * @param lever IMU origin in base_link coordinates, metres.
 * @return Initial map-frame state with frozen covariance and the later input stamp.
 */
Estimate InitializationManager::initial(const Eigen::Vector3d& lever) const
{
  Estimate e;
  e.x.p = p_base_ + R_ * lever;
  e.x.R = R_;
  e.x.stamp_ns = std::max(stamp_ns_, imu_stamp_ns_);
  e.P = initialCovariance();
  return e;
}
} // namespace eskf_localizer
