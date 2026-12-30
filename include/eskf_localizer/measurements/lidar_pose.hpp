#pragma once

#include "eskf_localizer/kalman_filter/eskf_filter.hpp"
#include <optional>
#include <limits>

namespace eskf_localizer {
/** @brief 6D `map -> base_link` matcher observation at its scan Header time. */
struct LidarPoseMeasurement
{
  /// Base position in map ENU, metres.
  Eigen::Vector3d p_base = Eigen::Vector3d::Zero();
  /// Rotation from base_link axes to map ENU axes.
  Eigen::Matrix3d R_base = Eigen::Matrix3d::Identity();
  /// Original scan/match Header time, nanoseconds.
  int64_t stamp_ns = 0;
  // Original input covariance is provenance; the observation model uses fixed R.
  std::optional<Eigen::Matrix<double, 6, 6>> input_covariance;
};

/** @brief Fixed-R full pose observation with IMU/base lever-arm correction. */
class LidarPoseObservation
{
public:
  /** @param imu_in_base IMU origin in base_link coordinates, metres. */
  explicit LidarPoseObservation(const Eigen::Vector3d& imu_in_base) : lever_(imu_in_base)
  {
  }

  /** @brief Linearize map position and prior-body right-chart attitude residual. */
  LinearizedObservation linearize(const EskfState& x, const LidarPoseMeasurement& z) const;

  /** @brief Apply fixed physical translation/rotation bounds before NIS update. */
  bool physicalGate(const EskfState& x, const LidarPoseMeasurement& z) const;

private:
  Eigen::Vector3d lever_;
};
} // namespace eskf_localizer
