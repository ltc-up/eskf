#include <cmath>

#include "eskf_localizer/measurements/lidar_pose.hpp"

namespace eskf_localizer {

namespace {
constexpr double kMaximumTranslationResidualM = 5.0;
constexpr double kMaximumAttitudeResidualRad = 5.0 * M_PI / 180.0;
constexpr double kPositionVarianceM2 = 0.25;
constexpr double kOrientationStdDevRad = M_PI / 180.0;

double horizontalYaw(const Eigen::Matrix3d& R)
{
  return std::atan2(R(1, 0), R(0, 0));
}

double wrapAngle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}
} // namespace

/** @brief Select map XYZ and map-horizontal yaw rows from the 6D residual. */
Eigen::MatrixXd LidarPoseObservation::xyzYawProjection()
{
  Eigen::MatrixXd projection = Eigen::MatrixXd::Zero(4, 6);
  projection(0, 0) = projection(1, 1) = projection(2, 2) = projection(3, 5) = 1.;
  return projection;
}

/** @brief Reject a LiDAR pose outside the fixed translation and rotation bounds. */
bool LidarPoseObservation::physicalGate(const EskfState& x,
                                        const LidarPoseMeasurement& z,
                                        const Eigen::MatrixXd& A) const
{
  if (A.cols() != 6 || A.rows() < 1 || !A.allFinite()) {
    return false;
  }
  const Eigen::VectorXd r = A * linearize(x, z).residual;
  double dp2 = 0., da2 = 0.;
  bool has_p = false, has_a = false;
  for (Eigen::Index i = 0; i < A.rows(); ++i) {
    const double pn = A.row(i).head<3>().norm(), an = A.row(i).tail<3>().norm();
    if (pn > 1e-8 && an > 1e-8) {
      return false; // mixed metres/radians have no scalar physical bound
    }
    if (pn > 1e-8) {
      dp2 += r[i] * r[i];
      has_p = true;
    }
    if (an > 1e-8) {
      da2 += r[i] * r[i];
      has_a = true;
    }
  }
  return (!has_p || std::sqrt(dp2) <= kMaximumTranslationResidualM) &&
         (!has_a || std::sqrt(da2) <= kMaximumAttitudeResidualRad);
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
  if (z.euler_zyx) {
    // R = Rz(yaw) Ry(pitch) Rx(roll), right perturbation R Exp(dtheta).
    const auto angles = [](const Eigen::Matrix3d& R) {
      return Eigen::Vector3d(std::atan2(R(2, 1), R(2, 2)),
                             std::atan2(-R(2, 0), std::hypot(R(0, 0), R(1, 0))),
                             horizontalYaw(R));
    };
    const auto a = angles(x.R);
    const double c = std::cos(a[1]);
    if (c < 1e-8) {
      // The predicted horizontal heading is undefined at gimbal lock.
      o.residual[5] = std::numeric_limits<double>::quiet_NaN();
      return o;
    }
    o.residual.tail<3>() = (angles(z.R_base) - a).unaryExpr(&wrapAngle);
    const double sr = std::sin(a[0]), cr = std::cos(a[0]), t = std::tan(a[1]);
    Eigen::Matrix3d J;
    J << 1., sr * t, cr * t,
         0., cr, -sr,
         0., sr / c, cr / c;
    o.H.block<3, 3>(3, 6) = J;
    // Push the legacy right-chart noise into Euler coordinates before marginalizing.
    o.R.bottomRightCorner<3, 3>() = std::pow(kOrientationStdDevRad, 2) * J * J.transpose();
  } else if (z.horizontal_yaw_only) {
    const double observed = horizontalYaw(z.R_base);
    o.residual[5] = wrapAngle(observed - horizontalYaw(x.R));
    constexpr double eps = 1e-7;
    for (int j = 0; j < 3; ++j) {
      Eigen::Vector3d d = Eigen::Vector3d::Zero();
      d[j] = eps;
      o.H(5, 6 + j) =
          wrapAngle(horizontalYaw(x.R * so3Exp(d)) - horizontalYaw(x.R * so3Exp(-d))) / (2. * eps);
    }
  }
  // Frozen six-dimensional chi-square gate used by the validated baseline.
  o.nis_limit = 22.457744;
  return o;
}
} // namespace eskf_localizer
