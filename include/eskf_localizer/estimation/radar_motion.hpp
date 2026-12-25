#pragma once
#include <Eigen/Geometry>
#include <array>
#include <string>
#include <vector>

namespace eskf_localizer {
struct RadarPoint
{
  Eigen::Vector3d ray, lever_cross_ray;
  double radial, interval; // negative Doppler and full period, m/s
  size_t radar;
  Eigen::Vector3d origin = Eigen::Vector3d::Zero(), local_ray = Eigen::Vector3d::Zero();
  int64_t stamp_ns = 0;
  float snr = NAN, rcs = NAN, confidence = NAN;
};

struct RadarSupport
{
  int valid = 0, inliers = 0;
  Eigen::Matrix3d information = Eigen::Matrix3d::Zero(); // unscaled A_i' A_i
};

struct RadarMotion
{
  // M1: sensor origin velocity in base axes. M2: rear axle vx,vy,wz.
  Eigen::Vector3d motion = Eigen::Vector3d::Constant(NAN);
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Constant(NAN);
  Eigen::Vector2d directional_rms = Eigen::Vector2d::Constant(NAN);
  std::array<RadarSupport, 4> support{};
  int mask = 0, axes = 0, rank = 0, inliers = 0;
  double condition = INFINITY, rms = NAN;
  std::string reason = "INSUFFICIENT_POINTS";
};

struct RadarFitOptions
{
  double tolerance = .12, max_condition = 100, max_std = .15;
};

// One bit selects M1. Multiple bits select M2. No IMU, wheel or filter seed.
// Historical FA24 R0 planar Huber fit, with yaw rate estimated jointly.
RadarMotion fitRadarFa24R0(const std::vector<RadarPoint>&);

/** Diagnostic-only R0 fit with held gyro fixed; never fused as a measurement. */
struct RadarDirectionalDiagnostic
{
  Eigen::Vector2d velocity = Eigen::Vector2d::Constant(NAN);
  double condition = INFINITY;
  double inlier_fraction = 0.;
  bool ok = false;
};
RadarDirectionalDiagnostic
fitRadarFa24R0Gyro(const std::vector<RadarPoint>&, double yaw_rate_rad_s);

RadarMotion
fitRadarMotion(const std::vector<RadarPoint>&, int mask, const RadarFitOptions& options = {});
} // namespace eskf_localizer
