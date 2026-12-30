#pragma once
#include <cmath>
#include <limits>
#include <optional>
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

/** @brief 6D `map -> base_link` matcher observation at its scan Header time. */
struct LidarPoseMeasurement
{
  /// Base position in map ENU, metres.
  Eigen::Vector3d p_base = Eigen::Vector3d::Zero();
  /// Rotation from base_link axes to map ENU axes.
  Eigen::Matrix3d R_base = Eigen::Matrix3d::Identity();
  /// Original scan/match Header time, nanoseconds.
  int64_t stamp_ns = 0;
  // Original input covariance is provenance; the observation model uses fixed R.
  std::optional<Eigen::Matrix<double, 6, 6>> input_covariance;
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

  /** @brief Apply fixed physical translation/rotation bounds before NIS update. */
  static bool physicalGate(const Eigen::VectorXd& residual);

private:
  Eigen::Vector3d lever_;
};

namespace lidar_pose_detail {
inline constexpr double kMaximumTranslationResidualM = 5.0;
inline constexpr double kMaximumAttitudeResidualRad = 5.0 * M_PI / 180.0;
inline constexpr double kPositionVarianceM2 = 0.25;
inline constexpr double kOrientationStdDevRad = M_PI / 180.0;

} // namespace lidar_pose_detail

/** @brief Reject a full LiDAR pose outside the fixed translation and rotation bounds. */
inline bool LidarPoseObservation::physicalGate(const Eigen::VectorXd& r)
{
  if (r.size() != 6) {
    return false;
  }
  double dp2 = 0., da2 = 0.;
  for (Eigen::Index i = 0; i < 3; ++i) {
    dp2 += r[i] * r[i];
    da2 += r[i + 3] * r[i + 3];
  }
  return std::sqrt(dp2) <= lidar_pose_detail::kMaximumTranslationResidualM &&
         std::sqrt(da2) <= lidar_pose_detail::kMaximumAttitudeResidualRad;
}

/**
 * @brief Linearize the full 6D map-to-base pose residual at the IMU-origin state.
 * @param x Current nominal map/body state.
 * @param z LiDAR map/base pose; its covariance contract is fixed by G2.
 * @return Residual, 6-by-15 Jacobian and fixed 6-by-6 observation covariance.
 */
inline LinearizedObservation LidarPoseObservation::linearize(const EskfState& x,
                                                             const LidarPoseMeasurement& z) const
{
  LinearizedObservation o;
  o.source = "LIDAR";
  o.residual.resize(6);
  o.H = Eigen::MatrixXd::Zero(6, 15);
  o.R = Eigen::MatrixXd::Zero(6, 6);
  // Fixed G2 base-observation covariance; deliberately independent of matcher Hessians.
  o.R.topLeftCorner<3, 3>() = lidar_pose_detail::kPositionVarianceM2 * Eigen::Matrix3d::Identity();
  o.R.bottomRightCorner<3, 3>() =
      std::pow(lidar_pose_detail::kOrientationStdDevRad, 2) * Eigen::Matrix3d::Identity();
  o.residual.head<3>() = z.p_base - (x.p - x.R * lever_);
  o.residual.tail<3>() = so3Log(x.R.transpose() * z.R_base);
  o.H.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity();
  o.H.block<3, 3>(0, 6) = x.R * skew(lever_);
  o.H.block<3, 3>(3, 6) = Eigen::Matrix3d::Identity();
  // Frozen six-dimensional chi-square gate used by the validated baseline.
  o.nis_limit = 22.457744;
  return o;
}

} // namespace eskf_localizer
