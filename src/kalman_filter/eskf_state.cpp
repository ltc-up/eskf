#include <cmath>
#include <Eigen/Cholesky>

#include "eskf_localizer/kalman_filter/eskf_state.hpp"

namespace eskf_localizer {

/** @brief Build the skew matrix satisfying `skew(v) * w == v cross w`. */
Eigen::Matrix3d skew(const Eigen::Vector3d& v)
{
  Eigen::Matrix3d M;
  M << 0., -v.z(), v.y(), v.z(), 0., -v.x(), -v.y(), v.x(), 0.;
  return M;
}

/** @brief Map a radians-valued rotation vector to SO(3), using a small-angle series. */
Eigen::Matrix3d so3Exp(const Eigen::Vector3d& v)
{
  const double a = v.norm();
  const Eigen::Matrix3d S = skew(v);
  if (a < 1e-7) {
    return Eigen::Matrix3d::Identity() + S + 0.5 * S * S;
  }
  return Eigen::Matrix3d::Identity() + std::sin(a) / a * S + (1. - std::cos(a)) / (a * a) * S * S;
}

/** @brief Map a rotation matrix to its principal right-tangent rotation vector. */
Eigen::Vector3d so3Log(const Eigen::Matrix3d& R)
{
  return Eigen::AngleAxisd(Eigen::Quaterniond(R).normalized()).angle() *
         Eigen::AngleAxisd(Eigen::Quaterniond(R).normalized()).axis();
}

/** @brief Evaluate the SO(3) right Jacobian for the configured right perturbation. */
Eigen::Matrix3d rightJacobian(const Eigen::Vector3d& v)
{
  const double a = v.norm();
  const Eigen::Matrix3d S = skew(v);
  if (a < 1e-7) {
    return Eigen::Matrix3d::Identity() - 0.5 * S + S * S / 6.;
  }
  return Eigen::Matrix3d::Identity() - (1. - std::cos(a)) / (a * a) * S +
         (a - std::sin(a)) / (a * a * a) * S * S;
}

/** @brief Inject `[dp,dv,dtheta,dbg,dba]`; attitude correction multiplies on the right. */
void inject(EskfState& x, const Vector15& d)
{
  x.p += d.segment<3>(0);
  x.v += d.segment<3>(3);
  x.R = Eigen::Quaterniond(x.R * so3Exp(d.segment<3>(6))).normalized().toRotationMatrix();
  x.bg += d.segment<3>(9);
  x.ba += d.segment<3>(12);
}

/** @brief Reset the error covariance after rotation-error injection. */
Matrix15 resetJacobian(const Vector15& d)
{
  Matrix15 B = Matrix15::Identity();
  B.block<3, 3>(6, 6) = rightJacobian(d.segment<3>(6));
  return B;
}

/**
 * @brief Reject non-finite, asymmetric or non-positive-definite 15D covariance.
 * @param P Covariance ordered `[dp,dv,dtheta,dbg,dba]`.
 * @param reason Optional machine-readable failure reason.
 */
bool validCovariance(const Matrix15& P, std::string* reason)
{
  if (!P.allFinite() || (P - P.transpose()).cwiseAbs().maxCoeff() > 1e-8 ||
      P.llt().info() != Eigen::Success) {
    if (reason) {
      *reason = "COVARIANCE_INVALID";
    }
    return false;
  }
  return true;
}

/** @brief Return the frozen block-diagonal initial covariance in 15D error order. */
Matrix15 initialCovariance()
{
  Matrix15 P = Matrix15::Zero();
  // Isotropic standard deviations per error block: position (m), velocity
  // (m/s), attitude (rad), gyro bias (rad/s), accelerometer bias (m/s^2).
  const double stddev[] = {1., 2., 0.08726646259971647, 0.02, 0.5};
  for (int i = 0; i < 5; ++i) {
    P.block<3, 3>(i * 3, i * 3) = stddev[i] * stddev[i] * Eigen::Matrix3d::Identity();
  }
  return P;
}
} // namespace eskf_localizer
