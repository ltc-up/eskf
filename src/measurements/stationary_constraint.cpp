#include "eskf_localizer/measurements/stationary_constraint.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace eskf_localizer {

bool stationaryPropagate(Estimate& estimate,
                         int64_t target_ns,
                         const ImuNoise& noise,
                         const StationaryConfig& config,
                         std::string* reason)
{
  const auto fail = [&](const char* why) {
    if (reason) {
      *reason = why;
    }
    return false;
  };
  if (target_ns < estimate.x.stamp_ns) {
    return fail("LATE");
  }
  const double dt = (target_ns - estimate.x.stamp_ns) * 1e-9;
  if (dt == 0.0) {
    return true;
  }
  if (!(dt > 0.0) || !std::isfinite(dt) || !(noise.max_interval_s > 0.0) ||
      dt > 2.0 * noise.max_interval_s) {
    return fail("IMU_INTERVAL");
  }
  if (!estimate.x.p.allFinite() || !estimate.x.v.allFinite() || !estimate.x.R.allFinite() ||
      !estimate.x.bg.allFinite() || !estimate.x.ba.allFinite() || !estimate.P.allFinite()) {
    return fail("INVALID_NOMINAL");
  }
  Estimate next = estimate;
  const double bg_rw = noise.gyro_bias_rw_rad_s2_sqrt_hz * noise.gyro_bias_rw_rad_s2_sqrt_hz * dt;
  const double ba_rw = noise.accel_bias_rw_m_s3_sqrt_hz * noise.accel_bias_rw_m_s3_sqrt_hz * dt;
  next.P.block<3, 3>(9, 9) += bg_rw * Eigen::Matrix3d::Identity();
  next.P.block<3, 3>(12, 12) += ba_rw * Eigen::Matrix3d::Identity();
  next.P = (0.5 * (next.P + next.P.transpose())).eval();
  next.x.stamp_ns = target_ns;
  if (!next.P.allFinite()) {
    return fail("INVALID_PROPAGATION");
  }
  estimate = next;
  if (reason) {
    reason->clear();
  }
  return true;
}

LinearizedObservation stationaryInertialObservation(const EskfState& x,
                                                     const ImuSample& sample,
                                                     const ImuNoise& noise,
                                                     double dt_s,
                                                     const StationaryConfig& config)
{
  const double dt = std::max(dt_s, 1e-6);
  const double gyro_variance =
      std::max(noise.gyro_density_rad_s_sqrt_hz * noise.gyro_density_rad_s_sqrt_hz / dt *
                   config.static_noise_multiplier,
               1e-12);
  const double accel_variance =
      std::max(noise.accel_density_m_s2_sqrt_hz * noise.accel_density_m_s2_sqrt_hz / dt *
                   config.static_noise_multiplier,
               1e-12);
  const Eigen::Vector3d force = sample.force - x.ba;
  const Eigen::Vector3d angular_rate = sample.omega - x.bg;
  LinearizedObservation o;
  o.source = "STATIONARY_INERTIAL";
  o.residual = Eigen::VectorXd::Zero(6);
  o.residual.head<3>() = -angular_rate;
  o.residual.tail<3>() = -(x.R * force + noise.gravity_map_m_s2);
  o.H = Eigen::MatrixXd::Zero(6, 15);
  o.H.block<3, 3>(0, 9) = -Eigen::Matrix3d::Identity();
  o.H.block<3, 3>(3, 6) = -x.R * skew(force);
  o.H.block<3, 3>(3, 12) = -x.R;
  o.R = Eigen::MatrixXd::Zero(6, 6);
  o.R.block<3, 3>(0, 0) = gyro_variance * Eigen::Matrix3d::Identity();
  o.R.block<3, 3>(3, 3) = accel_variance * Eigen::Matrix3d::Identity();
  o.nis_limit = config.static_nis_limit;
  return o;
}

LinearizedObservation rearAxleHorizontalZupt(const EskfState& x,
                                             const Eigen::Vector3d& omega,
                                             const Eigen::Vector3d& imu_in_base,
                                             const StationaryConfig& config)
{
  const Eigen::Vector3d rate = omega - x.bg;
  const Eigen::Vector3d lever_velocity = rate.cross(imu_in_base);
  const Eigen::Vector3d v_base_map = x.v - x.R * lever_velocity;
  LinearizedObservation o;
  o.source = "ZUPT";
  o.residual = Eigen::VectorXd::Zero(2);
  o.residual << -v_base_map.x(), -v_base_map.y();
  o.H = Eigen::MatrixXd::Zero(2, 15);
  o.H(0, 3) = 1.0;
  o.H(1, 4) = 1.0;
  o.H.block<2, 3>(0, 6) = (x.R * skew(lever_velocity)).topRows<2>();
  o.H.block<2, 3>(0, 9) = (-x.R * skew(imu_in_base)).topRows<2>();
  o.R = Eigen::MatrixXd::Identity(2, 2) * (config.zupt_stddev_mps * config.zupt_stddev_mps);
  o.nis_limit = config.zupt_nis_limit;
  return o;
}

} // namespace eskf_localizer
