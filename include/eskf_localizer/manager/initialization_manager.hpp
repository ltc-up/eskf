#pragma once

#include "eskf_localizer/kalman_filter/covariance.hpp"
#include "eskf_localizer/kalman_filter/imu_propagation.hpp"

namespace eskf_localizer {
enum class TrackingState
{
  UNINITIALIZED, ///< No accepted map/base initialization pose.
  WAITING_IMU,   ///< Pose latched; no valid source-selected IMU sample yet.
  INITIALIZED,   ///< Initial state exists; no accepted localization update yet.
  TRACKING,      ///< Recent accepted measurement and usable propagation.
  DEGRADED,      ///< Initialization remains valid but accepted updates are stale.
  LOST           ///< Accepted updates exceeded the lost timeout.
};

/**
 * @brief Build the initial IMU-origin state from map/base pose and first IMU.
 *
 * Initial pose uses `map -> base_link`; the manager shifts it to the ESKF IMU
 * reference point using the configured lever arm. The first valid IMU Header
 * supplies the state time; no GNSS sample is required by this class.
 */
class InitializationManager
{
public:
  /** @brief Set the accepted base pose and its original sensor Header time. */
  void setPose(const Eigen::Vector3d& p_base, const Eigen::Matrix3d& R, int64_t stamp_ns);

  /** @brief Cache the latest valid body-frame IMU sample. */
  void setImu(const ImuSample& imu);

  /** @brief True after both a pose and an IMU sample have arrived. */
  bool ready() const
  {
    return pose_ready_ && imu_ready_;
  }

  /** @brief Construct initial state and frozen initial covariance.
   *  @param imu_in_base IMU origin expressed in base_link coordinates, metres. */
  Estimate initial(const Eigen::Vector3d& imu_in_base) const;

  /** @brief Return readiness state: uninitialized, waiting for IMU or initialized. */
  TrackingState state() const
  {
    return state_;
  }

  /** @brief Set node-owned tracking state after replay starts. */
  void setState(TrackingState s)
  {
    state_ = s;
  }

private:
  /// Cached map/base pose, position in metres and base-to-map rotation.
  Eigen::Vector3d p_base_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d R_ = Eigen::Matrix3d::Identity();
  /// Original pose and newest IMU Header times, nanoseconds.
  int64_t stamp_ns_ = 0;
  int64_t imu_stamp_ns_ = 0;
  /// Readiness latches; both are required before constructing the initial state.
  bool pose_ready_ = false;
  bool imu_ready_ = false;
  TrackingState state_ = TrackingState::UNINITIALIZED;
};
} // namespace eskf_localizer
