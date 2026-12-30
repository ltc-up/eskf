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

struct RadarMotion
{
  // Rear axle vx, vy, yaw rate from R0.
  Eigen::Vector3d motion = Eigen::Vector3d::Constant(NAN);
  int axes = 0, rank = 0, inliers = 0;
  double condition = INFINITY, rms = NAN;
  std::string reason = "INSUFFICIENT_POINTS";
};

// Historical FA24 R0 planar Huber fit, with yaw rate estimated jointly.
RadarMotion fitRadarFa24R0(const std::vector<RadarPoint>&);

/** R0 consistency check with held gyro fixed; used for qualification, never fused. */
struct RadarDirectionalDiagnostic
{
  Eigen::Vector2d velocity = Eigen::Vector2d::Constant(NAN);
  double condition = INFINITY;
  double inlier_fraction = 0.;
  bool ok = false;
};
RadarDirectionalDiagnostic
fitRadarFa24R0Gyro(const std::vector<RadarPoint>&, double yaw_rate_rad_s);

} // namespace eskf_localizer
