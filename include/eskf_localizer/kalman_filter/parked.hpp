#pragma once
#include "eskf_localizer/kalman_filter/imu_propagation.hpp"
#include "eskf_localizer/kalman_filter/eskf_filter.hpp"
#include "eskf_localizer/kalman_filter/covariance.hpp"
#include "eskf_localizer/kalman_filter/nominal_validity.hpp"

namespace eskf_localizer::parked {
// Conditional Gaussian factorization. First assimilate the marginal IMU
// likelihood, then advance using only the conditional angular rate.
constexpr double rate_variance = .01 * .01;
constexpr double contact_variance = .005 * .005;

inline double gyroVariance(const ImuNoise& n, double dt)
{
  return n.gyro_density_rad_s_sqrt_hz * n.gyro_density_rad_s_sqrt_hz / dt;
}

inline LinearizedObservation likelihood(const EskfState& x, const ImuSample& u,
                                        const ImuNoise& n, double dt)
{
  const Eigen::Vector3d gravity = -x.R.transpose() * n.gravity_map_m_s2;
  LinearizedObservation o;
  o.source = "PARK_IMU";
  o.residual = Eigen::VectorXd(6);
  o.residual << u.omega - x.bg, u.force - x.ba - gravity;
  o.H = Eigen::MatrixXd::Zero(6, 15);
  o.H.block<6,6>(0,9).setIdentity();
  o.H.block<3,3>(3,6) = skew(gravity);
  o.R = Eigen::MatrixXd::Zero(6,6);
  o.R.diagonal().head<3>().setConstant(rate_variance + gyroVariance(n, dt));
  o.R.diagonal().tail<3>().setConstant(n.accel_density_m_s2_sqrt_hz *
                                       n.accel_density_m_s2_sqrt_hz / dt);
  o.nis_limit = 22.458; // 99.9%, six degrees of freedom
  return o;
}

inline bool predict(Estimate& e, const ImuSample& u, const ImuNoise& n, double dt,
                    const Eigen::Vector3d& l, PropagationMatrices& m)
{
  if (!(dt > 0. && dt <= n.max_interval_s) || !validNominal(e.x) ||
      !u.omega.allFinite() || !u.force.allFinite() || !l.allFinite()) return false;
  const double gain = rate_variance / (rate_variance + gyroVariance(n,dt));
  const Eigen::Vector3d w = gain * (u.omega - e.x.bg);
  const Eigen::Vector3d arm = w.cross(l);
  const Eigen::Matrix3d A = so3Exp(w * dt);
  const Eigen::Matrix3d J = rightJacobian(w * dt) * dt;
  const Eigen::Matrix3d R = Eigen::Quaterniond(e.x.R * A).normalized().toRotationMatrix();
  const Eigen::Matrix3d L = R * skew(l);
  const Eigen::Matrix3d V = R * skew(arm);
  m = PropagationMatrices{};
  m.F.middleRows<3>(3).setZero();
  m.F.block<3,3>(6,6) = A.transpose();
  m.F.block<3,3>(0,6) = e.x.R * skew(l) - L * A.transpose();
  m.F.block<3,3>(3,6) = -V * A.transpose();
  // Noise order: conditional rate, interval rear velocity, bg RW, ba RW.
  m.G.block<3,3>(6,0) = J;
  m.G.block<3,3>(0,0) = -L * J;
  m.G.block<3,3>(3,0) = -V * J - L;
  m.F.block<9,3>(0,9) = -gain * m.G.block<9,3>(0,0);
  m.G.block<3,3>(0,3) = dt * Eigen::Matrix3d::Identity();
  m.G.block<3,3>(3,3).setIdentity();
  m.G.block<6,6>(9,6).setIdentity();
  m.Q.diagonal().segment<3>(0).setConstant(gain * gyroVariance(n,dt));
  m.Q.diagonal().segment<3>(3).setConstant(contact_variance);
  m.Q.diagonal().segment<3>(6).setConstant(dt * std::pow(n.gyro_bias_rw_rad_s2_sqrt_hz,2));
  m.Q.diagonal().segment<3>(9).setConstant(dt * std::pow(n.accel_bias_rw_m_s3_sqrt_hz,2));
  Estimate next = e;
  next.x.p += (R - e.x.R) * l;
  next.x.R = R;
  next.x.v = R * arm;
  const auto ns = std::llround(dt * 1e9);
  if (ns <= 0 || e.x.stamp_ns > INT64_MAX - ns) return false;
  next.x.stamp_ns += ns;
  next.P = m.F * e.P * m.F.transpose() + m.G * m.Q * m.G.transpose();
  next.P = (.5 * (next.P + next.P.transpose())).eval();
  if (!validNominal(next.x) || !validCovariance(next.P)) return false;
  e = next;
  return true;
}
} // namespace eskf_localizer::parked
