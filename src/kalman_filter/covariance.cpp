#include <cmath>

#include <Eigen/Cholesky>

#include "eskf_localizer/kalman_filter/covariance.hpp"

namespace eskf_localizer {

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
