#pragma once

#include <cstdint>
#include <cmath>
#include <string>

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace eskf_localizer {
using Vector15 = Eigen::Matrix<double, 15, 1>;
using Matrix15 = Eigen::Matrix<double, 15, 15>;
using Matrix15x12 = Eigen::Matrix<double, 15, 12>;
using Matrix12 = Eigen::Matrix<double, 12, 12>;

/**
 * @brief Nominal state for the 15D right-error ESKF.
 *
 * Position and velocity refer to the Bosch IMU origin, expressed in map ENU.
 * The filter body axes align with base_link; IMU adapters rotate sensor axes
 * before propagation. R maps those body axes to map, and the biases use
 * those same body axes.
 * The tangent error order is `[dp, dv, dtheta, dbg, dba]`; `dtheta` is a right
 * perturbation of `R`.
 */
struct EskfState
{
  /// Map ENU position of the IMU origin, metres.
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
  /// Map ENU velocity of the IMU origin, metres per second.
  Eigen::Vector3d v = Eigen::Vector3d::Zero();
  /// Rotation from body/IMU axes into map ENU axes.
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  /// Gyroscope bias in body axes, radians per second.
  Eigen::Vector3d bg = Eigen::Vector3d::Zero();
  /// Accelerometer specific-force bias in body axes, metres per second squared.
  Eigen::Vector3d ba = Eigen::Vector3d::Zero();
  /// State time from the last propagated sensor Header, nanoseconds.
  int64_t stamp_ns = 0;
};

struct Estimate
{
  /// Nominal state and its 15 x 15 covariance in the documented tangent order.
  EskfState x;
  Matrix15 P = Matrix15::Identity();
};

/** @brief Return the 3 x 3 skew-symmetric matrix for a cross product. */
Eigen::Matrix3d skew(const Eigen::Vector3d& v);

/** @brief SO(3) exponential map, with the input angle-axis vector in radians. */
Eigen::Matrix3d so3Exp(const Eigen::Vector3d& v);

/** @brief SO(3) logarithm map, returning a right-tangent rotation vector in radians. */
Eigen::Vector3d so3Log(const Eigen::Matrix3d& R);

/** @brief Right Jacobian of SO(3), matching the right perturbation convention. */
Eigen::Matrix3d rightJacobian(const Eigen::Vector3d& v);

/**
 * @brief Inject a 15D tangent error into the nominal state.
 * @param x State in map/body convention above.
 * @param delta `[dp,dv,dtheta,dbg,dba]`, with rotation error on the right.
 */
void inject(EskfState& x, const Vector15& delta);

/** @brief Map covariance after error injection using the SO(3) reset Jacobian. */
Matrix15 resetJacobian(const Vector15& delta);

/** @brief Check symmetry, finiteness and positive definiteness of 15 x 15 P. */
bool validCovariance(const Matrix15& P, std::string* reason = nullptr);

/** @brief Build the frozen initial covariance for `[dp,dv,dtheta,dbg,dba]`. */
Matrix15 initialCovariance();

// Use the same SO(3) tolerance as the activation health check.
inline bool validNominal(const EskfState& x)
{
  return x.p.allFinite() && x.v.allFinite() && x.bg.allFinite() && x.ba.allFinite() &&
         x.R.allFinite() && (x.R.transpose() * x.R - Eigen::Matrix3d::Identity()).norm() < 1e-3 &&
         std::abs(x.R.determinant() - 1.0) < 1e-3;
}
} // namespace eskf_localizer
