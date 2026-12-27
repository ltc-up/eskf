#pragma once

#include "eskf_localizer/kalman_filter/eskf_filter.hpp"
#include <optional>
#include <limits>

namespace eskf_localizer {
/** @brief 6D `map -> base_link` matcher observation at its scan Header time. */
struct LidarPoseMeasurement
{
  /// Base position in map ENU, metres.
  Eigen::Vector3d p_base = Eigen::Vector3d::Zero();
  /// Rotation from base_link axes to map ENU axes.
  Eigen::Matrix3d R_base = Eigen::Matrix3d::Identity();
  /// Original scan/match Header time, nanoseconds.
  int64_t stamp_ns = 0;
  std::string frame_id = "map";
  uint64_t observation_id = 0; // source-local identity; Header is replay duplicate key
  std::string backend = "unknown";
  // Presence is distinct from invalidity. Scores never imply calibrated pose R.
  std::optional<bool> matcher_valid, converged;
  std::optional<double> fitness, match_score, inlier_ratio, coverage;
  std::optional<uint64_t> correspondences;
  std::optional<Eigen::Matrix<double, 6, 6>> input_covariance;
  // Explicit trusted geometry contract: rows in [map dp, prior-body right dtheta].
  // No Hessian-to-subspace inference is enabled in this phase.
  std::optional<Eigen::MatrixXd> reliable_projection;
  // Research-only exact map-horizontal yaw residual; requires projection row [0,1,2,5].
  bool horizontal_yaw_only = false;
  // Five-axis modes use ZYX Euler coordinates before row selection.
  bool euler_zyx = false;
  std::optional<Eigen::Matrix<double, 6, 1>> direction_inflation;
};

/** @brief Fixed-R full pose observation with IMU/base lever-arm correction. */
class LidarPoseObservation
{
public:
  /** @param imu_in_base IMU origin in base_link coordinates, metres. */
  explicit LidarPoseObservation(const Eigen::Vector3d& imu_in_base) : lever_(imu_in_base)
  {
  }

  /** @brief Linearize map position and prior-body right-chart attitude residual. */
  LinearizedObservation linearize(const EskfState& x, const LidarPoseMeasurement& z) const;

  /** @brief Fixed 4-by-6 projection selecting map XYZ and map-horizontal yaw. */
  static Eigen::MatrixXd xyzYawProjection();

  /** @brief Apply fixed physical translation/rotation bounds before NIS update. */
  bool
  physicalGate(const EskfState& x,
               const LidarPoseMeasurement& z,
               const Eigen::MatrixXd& projection = Eigen::Matrix<double, 6, 6>::Identity()) const;

private:
  Eigen::Vector3d lever_;
};
} // namespace eskf_localizer
