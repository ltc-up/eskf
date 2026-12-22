#pragma once

#include "eskf_localizer/kalman_filter/eskf_filter.hpp"

namespace eskf_localizer {
/** A single measured Doppler lateral velocity in base_link, at the synchronized frame Header.
 * vx is intentionally absent; the original Wheel/Kistler longitudinal policy remains unchanged. */
struct RadarLateralMeasurement
{
  double vy_mps = 0.0;
  double variance_m2s2 = 0.0025;
  int64_t stamp_ns = 0;
};

inline LinearizedObservation radarLateralObservation(const EskfState& x,
                                                     const Eigen::Vector3d& omega,
                                                     const Eigen::Vector3d& imu_in_base,
                                                     const RadarLateralMeasurement& z)
{
  const Eigen::Vector3d v = x.R.transpose() * x.v;
  LinearizedObservation o;
  o.source = "RADAR";
  o.nis_limit = 10.827566;
  o.residual = Eigen::VectorXd::Constant(
      1, z.vy_mps - (v - (omega - x.bg).cross(imu_in_base)).y());
  o.H = Eigen::MatrixXd::Zero(1, 15);
  o.H.block<1, 3>(0, 3) = x.R.transpose().row(1);
  o.H.block<1, 3>(0, 6) = skew(v).row(1);
  o.H.block<1, 3>(0, 9) = -skew(imu_in_base).row(1);
  o.R = Eigen::MatrixXd::Constant(1, 1, z.variance_m2s2);
  return o;
}
} // namespace eskf_localizer
