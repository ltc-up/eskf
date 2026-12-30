#include <cmath>

#include "eskf_localizer/measurements/lidar_pose.hpp"

namespace eskf_localizer {

namespace {
constexpr double kMaximumTranslationResidualM = 5.0;
constexpr double kMaximumAttitudeResidualRad = 5.0 * M_PI / 180.0;
constexpr double kPositionVarianceM2 = 0.25;
constexpr double kOrientationStdDevRad = M_PI / 180.0;

} // namespace

/** @brief Reject a full LiDAR pose outside the fixed translation and rotation bounds. */
bool LidarPoseObservation::physicalGate(const EskfState& x,
                                        const LidarPoseMeasurement& z) const
{
  const Eigen::VectorXd r = linearize(x, z).residual;
  double dp2 = 0., da2 = 0.;
  for (Eigen::Index i = 0; i < 3; ++i) {
    dp2 += r[i] * r[i];
    da2 += r[i + 3] * r[i + 3];
  }
  return std::sqrt(dp2) <= kMaximumTranslationResidualM &&
         std::sqrt(da2) <= kMaximumAttitudeResidualRad;
}

/**
 * @brief Linearize the full 6D map-to-base pose residual at the IMU-origin state.
 * @param x Current nominal map/body state.
 * @param z LiDAR map/base pose; its covariance contract is fixed by G2.
 * @return Residual, 6-by-15 Jacobian and fixed 6-by-6 observation covariance.
 */
LinearizedObservation LidarPoseObservation::linearize(const EskfState& x,
                                                      const LidarPoseMeasurement& z) const
{
  LinearizedObservation o;
  o.source = "LIDAR";
  o.residual.resize(6);
  o.H = Eigen::MatrixXd::Zero(6, 15);
  o.R = Eigen::MatrixXd::Zero(6, 6);
  // Fixed G2 base-observation covariance; deliberately independent of matcher Hessians.
  o.R.topLeftCorner<3, 3>() = kPositionVarianceM2 * Eigen::Matrix3d::Identity();
  o.R.bottomRightCorner<3, 3>() = std::pow(kOrientationStdDevRad, 2) * Eigen::Matrix3d::Identity();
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
