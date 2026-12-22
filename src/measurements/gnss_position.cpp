#include "eskf_localizer/measurements/gnss_position.hpp"

namespace eskf_localizer {

/** @brief Validate fix, finite ENU XY and positive-definite horizontal covariance. */
bool GnssPositionObservation::valid(const GnssMeasurement& z) const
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
LinearizedObservation GnssPositionObservation::linearize(const EskfState& x,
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
