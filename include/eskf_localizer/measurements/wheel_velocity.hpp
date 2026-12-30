#pragma once
#include <cmath>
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

/**
 * @brief Build the longitudinal wheel-speed residual at the vehicle reference point.
 * @param x IMU-origin nominal state.
 * @param omega Held body angular rate in rad/s.
 * @param z Steering-corrected wheel vx in m/s and its measurement variance.
 */
inline LinearizedObservation WheelVelocityObservation::linearize(const EskfState& x,
                                                          const Eigen::Vector3d& omega,
                                                          const WheelVelocityMeasurement& z) const
{
  const Eigen::Vector3d vb = x.R.transpose() * x.v;
  // Convert IMU-origin body velocity to the base reference point before taking vx.
  LinearizedObservation o;
  o.source = "WHEEL";
  o.H = Eigen::MatrixXd::Zero(1, 15);
  o.residual = Eigen::VectorXd::Constant(1, z.speed_m_s - (vb - (omega - x.bg).cross(lever_)).x());
  o.H.block<1, 3>(0, 3) = x.R.transpose().row(0);
  o.H.block<1, 3>(0, 6) = skew(vb).row(0);
  o.H.block<1, 3>(0, 9) = -skew(lever_).row(0);
  // Retain the calibrated base wheel-observation variance in addition to adapter variance.
  o.R = Eigen::MatrixXd::Constant(1, 1, z.observationVariance());
  return o;
}

/** @brief Reject invalid, non-finite, low-speed inconsistent or physically distant samples. */
inline bool WheelVelocityObservation::valid(const EskfState& x,
                                     const Eigen::Vector3d& omega,
                                     const WheelVelocityMeasurement& z) const
{
  constexpr double kNearZeroSpeedMps = 0.2;
  constexpr double kMaximumWheelResidualMps = 5.0;
  if (!z.valid || !std::isfinite(z.speed_m_s) || !std::isfinite(z.variance) || z.variance < 0.) {
    return false;
  }
  const auto o = linearize(x, omega, z);
  const double predicted = z.speed_m_s - o.residual[0];
  return !(std::abs(z.speed_m_s) < kNearZeroSpeedMps && std::abs(predicted) > 2.) &&
         std::abs(o.residual[0]) <= kMaximumWheelResidualMps;
}
} // namespace eskf_localizer
