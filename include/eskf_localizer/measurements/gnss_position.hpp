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

/** @brief Validate fix, finite ENU XY and positive-definite horizontal covariance. */
inline bool GnssPositionObservation::valid(const GnssMeasurement& z) const
{
  return z.fix_valid && std::isfinite(z.time_std_s) && z.time_std_s >= 0. &&
         z.position_map.head<2>().allFinite() && z.covariance.allFinite() &&
         (z.covariance - z.covariance.transpose()).cwiseAbs().maxCoeff() < 1e-8 &&
         z.covariance.diagonal().minCoeff() > 1e-6 && z.covariance.diagonal().maxCoeff() < 1000. &&
         z.covariance.llt().info() == Eigen::Success;
}

/**
 * @brief Linearize an independent antenna XY observation in map ENU.
 * @param x IMU-origin nominal state in map/body convention.
 * @param z GNSS ENU position and horizontal covariance in metres and square metres.
 * @return Two-dimensional residual and lever-arm Jacobian in 15D error order.
 */
inline LinearizedObservation GnssPositionObservation::linearize(const EskfState& x,
                                                         const GnssMeasurement& z,
                                                         const Eigen::Vector3d& omega) const
{
  LinearizedObservation o;
  o.source = "GNSS";
  o.residual = (z.position_map - (x.p + x.R * lever_)).head<2>();
  o.H = Eigen::MatrixXd::Zero(2, 15);
  o.H.block<2, 3>(0, 0) = Eigen::Matrix<double, 2, 3>::Identity();
  o.H.block<2, 3>(0, 6) = (-x.R * skew(lever_)).topRows<2>();
  o.R = z.covariance;
  if (z.time_std_s > 0.) {
    // A scalar epoch error displaces the antenna along its instantaneous velocity.
    // Preserve the cross term, including rotational velocity at the lever arm.
    const Eigen::Vector3d velocity = x.v + x.R * (omega - x.bg).cross(lever_);
    const Eigen::Vector2d sigma = velocity.head<2>() * z.time_std_s;
    o.R += sigma * sigma.transpose();
  }
  // Same 99.9% chi-square tail probability as the previous 3D gate; the
  // two-dimensional threshold changes only to match the observation rank.
  o.nis_limit = 13.815511;
  return o;
}
} // namespace eskf_localizer
