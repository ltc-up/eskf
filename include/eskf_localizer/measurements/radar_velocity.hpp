#pragma once
#include <memory>
#include "eskf_localizer/estimation/radar_motion.hpp"

#include "eskf_localizer/kalman_filter/eskf_filter.hpp"

namespace eskf_localizer {
struct RadarUpdate;

/** One event identity per Radar Header. Legacy vy is used only when research is null. */
struct RadarLateralMeasurement
{
  double vy_mps = 0.0;
  double variance_m2s2 = 0.0025;
  int64_t stamp_ns = 0;
  std::shared_ptr<const RadarUpdate> research{};
  // Evidence only: a qualified full planar fit, independent of the vy update.
  // Never turns this one-axis observation into a two-axis state update.
  bool planar_evidence_valid = false;
  Eigen::Vector2d planar_evidence_mps = Eigen::Vector2d::Zero();
  int64_t evidence_available_ns = 0;
  bool evidence_only = false;
  bool suppress_vy_while_stopped = false;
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
  o.residual = Eigen::VectorXd::Constant(1, z.vy_mps - (v - (omega - x.bg).cross(imu_in_base)).y());
  o.H = Eigen::MatrixXd::Zero(1, 15);
  o.H.block<1, 3>(0, 3) = x.R.transpose().row(1);
  o.H.block<1, 3>(0, 6) = skew(v).row(1);
  o.H.block<1, 3>(0, 9) = -skew(imu_in_base).row(1);
  o.R = Eigen::MatrixXd::Constant(1, 1, z.variance_m2s2);
  return o;
}

struct RadarPolicy
{
  std::string mode = "B";
  int axes = 3, frames = 1;
  double enter = .5, exit = .8, max_x = .5, max_y = .5, max_rate = .5, max_accel = 2., fresh = .2;
  double sx = .1, sy = .1, rho = 0, gyro_std = 0;
  bool add_fit = false;
  bool valid() const;
};

struct RadarUpdate
{
  RadarPolicy policy;
  int axes = 0;
  Eigen::Vector2d velocity = Eigen::Vector2d::Zero();
  Eigen::Matrix2d covariance = Eigen::Matrix2d::Identity();
  // z(rate) = velocity - sensitivity*(rate-reference_rate), fixed polished inliers.
  Eigen::Matrix<double, 2, 3> sensitivity = Eigen::Matrix<double, 2, 3>::Zero();
  Eigen::Vector3d reference_rate = Eigen::Vector3d::Zero();
};

struct RadarGate
{
  int64_t last = 0;
  std::array<int, 2> streak{};
  RadarLateralMeasurement select(const RadarPolicy&,
                                 const RadarMotion&,
                                 int64_t stamp,
                                 double age,
                                 double wheel_max,
                                 const Eigen::Vector3d& prior,
                                 double displacement_speed,
                                 const Eigen::Vector3d& rate,
                                 double acceleration,
                                 bool kistler,
                                 std::string& reason);
};

LinearizedObservation radarObservation(const EskfState&,
                                       const Eigen::Vector3d& omega,
                                       const Eigen::Vector3d& imu_in_base,
                                       const RadarUpdate&);
} // namespace eskf_localizer
