#pragma once

#include <limits>

#include "eskf_localizer/kalman_filter/eskf_filter.hpp"

namespace eskf_localizer {
/** @brief Raw Kistler vx/vy sample in sensor axes and its Header timestamp. */
struct OpticalVelocityMeasurement
{
  /// Raw sensor-plane vx/vy in metres per second; axes are selected independently.
  Eigen::Vector2d xy = Eigen::Vector2d::Zero();
  /// Frozen G2 per-axis variance, (m/s)^2.
  double variance = 0.26;
  /// Optional independent axis variances; defaults preserve the historical R.
  double variance_x = std::numeric_limits<double>::quiet_NaN();
  double variance_y = std::numeric_limits<double>::quiet_NaN();
  /// Set only after adapter status, timestamp and field checks pass.
  bool status_good = false;
  /// Allows distinct x-only and y-only events at the same Header stamp.
  bool use_x = true;
  bool use_y = true;
  /// True for the raw SIM-8 supervisor tap: replay must not fuse this event.
  bool supervisor_only = false;
  /// Original Kistler sample time, nanoseconds.
  int64_t stamp_ns = 0;
};

/** @brief Kistler planar velocity observation with angular-rate lever correction. */
class OpticalVelocityObservation
{
public:
  /**
   * @param sensor_in_imu Kistler reference point relative to IMU, metres.
   * @param R_imu_sensor Rotation mapping Kistler axes into IMU/body axes.
   */
  OpticalVelocityObservation(const Eigen::Vector3d& sensor_in_imu,
                             const Eigen::Matrix3d& R_imu_sensor)
      : lever_(sensor_in_imu), A_(R_imu_sensor.transpose().topRows<2>())
  {
  }

  /** @brief Linearize requested vx/vy axes using angular rate in rad/s. */
  LinearizedObservation linearize(const EskfState& x,
                                  const Eigen::Vector3d& omega,
                                  const OpticalVelocityMeasurement& z) const;
  /** @brief Check usable status, finite velocity and positive variance. */
  bool valid(const OpticalVelocityMeasurement& z) const;

private:
  Eigen::Vector3d lever_;
  Eigen::Matrix<double, 2, 3> A_;
};
} // namespace eskf_localizer
