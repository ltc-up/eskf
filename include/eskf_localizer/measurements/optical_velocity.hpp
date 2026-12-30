#pragma once
#include <chrono>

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
  /// Original Kistler sample time, nanoseconds.
  int64_t stamp_ns = 0;
  // Wall time for monitoring only. Replay never uses it in the update.
  std::chrono::steady_clock::time_point received = std::chrono::steady_clock::now();
  // Equal sensor Headers may be split, but a row must never be consumed twice.
  bool sharesAxis(const OpticalVelocityMeasurement& other) const
  {
    return (use_x && other.use_x) || (use_y && other.use_y);
  }

  double axisVariance(int axis) const
  {
    const double value = axis == 0 ? variance_x : variance_y;
    return std::isnan(value) ? variance : value;
  }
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

/** @brief Require a usable status and finite positive variance for Kistler data. */
inline bool OpticalVelocityObservation::valid(const OpticalVelocityMeasurement& z) const
{
  return (z.use_x || z.use_y) && z.status_good && z.xy.allFinite() && z.variance > 0. && std::isfinite(z.variance) &&
         (std::isnan(z.variance_x) || (std::isfinite(z.variance_x) && z.variance_x > 0.)) &&
         (std::isnan(z.variance_y) || (std::isfinite(z.variance_y) && z.variance_y > 0.));
}

/**
 * @brief Linearize Kistler vx/vy at its sensor point with angular-rate lever compensation.
 * @param x IMU-origin state; velocity is map-frame and rotation maps body to map.
 * @param omega Held body angular rate in rad/s at the same replay time.
 * @param z Raw Kistler velocity in m/s with independent-axis selection flags.
 * @return Selected residual rows and Jacobian in `[dp,dv,dtheta,dbg,dba]` order.
 */
inline LinearizedObservation OpticalVelocityObservation::linearize(
    const EskfState& x, const Eigen::Vector3d& omega, const OpticalVelocityMeasurement& z) const
{
  const Eigen::Vector3d vb = x.R.transpose() * x.v;
  // Predict sensor-plane velocity from IMU-origin body velocity plus angular
  // lever-arm motion, then rotate into the Kistler's two measurement axes.
  const Eigen::Vector2d h = A_ * (vb + (omega - x.bg).cross(lever_));
  const Eigen::Matrix<double, 2, 3> Hv = A_ * x.R.transpose();
  const Eigen::Matrix<double, 2, 3> Htheta = A_ * skew(vb);
  const Eigen::Matrix<double, 2, 3> Hbg = A_ * skew(lever_);
  const int n = static_cast<int>(z.use_x) + static_cast<int>(z.use_y);
  // Kistler vx and vy may be separate events at the same timestamp so the
  // velocity arbiter can keep lateral data while selecting Wheel for vx.
  LinearizedObservation o;
  o.source = "KISTLER";
  o.H = Eigen::MatrixXd::Zero(n, 15);
  o.residual = Eigen::VectorXd::Zero(n);
  for (int i = 0; i < n; ++i) {
    const int axis = z.use_x ? i : 1;
    o.residual[i] = z.xy[axis] - h[axis];
    o.H.block<1, 3>(i, 3) = Hv.row(axis);
    o.H.block<1, 3>(i, 6) = Htheta.row(axis);
    o.H.block<1, 3>(i, 9) = Hbg.row(axis);
  }
  o.R = Eigen::MatrixXd::Zero(n, n);
  for (int i = 0; i < n; ++i) {
    const int axis = z.use_x ? i : 1;
    o.R(i, i) = z.axisVariance(axis);
  }
  return o;
}
} // namespace eskf_localizer
