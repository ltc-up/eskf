#pragma once
#include <chrono>

#include "eskf_localizer/kalman_filter/eskf_filter.hpp"

namespace eskf_localizer {
/** @brief Steering-corrected base longitudinal Wheel speed in m/s. */
struct WheelVelocityMeasurement
{
  /// Longitudinal base_link speed, metres per second.
  double speed_m_s = 0.;
  /// Adapter-level variance, (m/s)^2, before the fixed observation floor.
  double variance = 0.01;
  /// Original EAV26 WheelSpeed Header timestamp, nanoseconds.
  int64_t stamp_ns = 0;
  /// False means no observation is available; zero speed remains a valid value.
  bool valid = false;
  /// Raw four-wheel median/max linear speed for replay-side low-speed guards.
  double raw_median_mps = std::numeric_limits<double>::quiet_NaN();
  double raw_max_mps = std::numeric_limits<double>::quiet_NaN();
  // Wall time for monitoring only. Replay never uses it in the update.
  std::chrono::steady_clock::time_point received = std::chrono::steady_clock::now();
  double observationVariance() const
  {
    return variance + 0.25; // fixed wheel model variance, (m/s)^2
  }
};

/** @brief Wheel vx observation with IMU-to-base angular-rate compensation. */
class WheelVelocityObservation
{
public:
  /** @param imu_in_base IMU origin in base_link coordinates, metres. */
  explicit WheelVelocityObservation(const Eigen::Vector3d& imu_in_base) : lever_(imu_in_base)
  {
  }

  /** @brief Build one-dimensional longitudinal body-frame velocity residual. */
  LinearizedObservation linearize(const EskfState& x,
                                  const Eigen::Vector3d& omega,
                                  const WheelVelocityMeasurement& z) const;
  /** @brief Reject invalid speed and implausible longitudinal residuals. */
  bool
  valid(const EskfState& x, const Eigen::Vector3d& omega, const WheelVelocityMeasurement& z) const;

private:
  Eigen::Vector3d lever_;
};
} // namespace eskf_localizer
