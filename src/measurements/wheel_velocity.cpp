#include <cmath>

#include "eskf_localizer/measurements/wheel_velocity.hpp"

namespace eskf_localizer {

namespace {
constexpr double kWheelObservationVarianceFloorM2S2 = 0.25;
constexpr double kNearZeroSpeedMps = 0.2;
constexpr double kMaximumWheelResidualMps = 5.0;
} // namespace

/**
 * @brief Build the longitudinal wheel-speed residual at the vehicle reference point.
 * @param x IMU-origin nominal state.
 * @param omega Held body angular rate in rad/s.
 * @param z Steering-corrected wheel vx in m/s and its measurement variance.
 */
LinearizedObservation WheelVelocityObservation::linearize(const EskfState& x,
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
  o.R = Eigen::MatrixXd::Constant(1, 1, z.variance + kWheelObservationVarianceFloorM2S2);
  return o;
}

/** @brief Reject invalid, non-finite, low-speed inconsistent or physically distant samples. */
bool WheelVelocityObservation::valid(const EskfState& x,
                                     const Eigen::Vector3d& omega,
                                     const WheelVelocityMeasurement& z) const
{
  if (!z.valid || !std::isfinite(z.speed_m_s) || !std::isfinite(z.variance) || z.variance < 0.) {
    return false;
  }
  const auto o = linearize(x, omega, z);
  const double predicted = z.speed_m_s - o.residual[0];
  return !(std::abs(z.speed_m_s) < kNearZeroSpeedMps && std::abs(predicted) > 2.) &&
         std::abs(o.residual[0]) <= kMaximumWheelResidualMps;
}
} // namespace eskf_localizer
