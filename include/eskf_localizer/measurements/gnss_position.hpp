#pragma once

#include "eskf_localizer/kalman_filter/eskf_filter.hpp"

namespace eskf_localizer {
/** @brief Independent GNSS antenna ENU horizontal position and covariance. */
struct GnssMeasurement
{
  /// ENU map position of antenna phase centre, metres; only x/y are observed.
  Eigen::Vector3d position_map = Eigen::Vector3d::Zero();
  /// East/north covariance in square metres; GNSS does not update ESKF height.
  Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero();
  /// Delay-corrected GPS measurement time, nanoseconds.
  int64_t stamp_ns = 0;
  /// Explicit fix/group/field validity; invalid fixes never enter the filter.
  bool fix_valid = false;
  /// Residual timestamp uncertainty after compensating the mean delay, seconds.
  double time_std_s = 0.;
};

/** @brief 2D antenna-position observation with an independent lever-arm Jacobian. */
class GnssPositionObservation
{
public:
  /** @param antenna_in_imu GNSS antenna position relative to IMU, metres. */
  explicit GnssPositionObservation(const Eigen::Vector3d& antenna_in_imu) : lever_(antenna_in_imu)
  {
  }

  /** @brief Build map-frame XY residual/Jacobian, excluding yaw fusion. */
  LinearizedObservation linearize(const EskfState& x,
                                  const GnssMeasurement& z,
                                  const Eigen::Vector3d& omega = Eigen::Vector3d::Zero()) const;

  /** @brief Reject invalid fix, position or covariance before update. */
  bool valid(const GnssMeasurement& z) const;

private:
  Eigen::Vector3d lever_;
};
} // namespace eskf_localizer
