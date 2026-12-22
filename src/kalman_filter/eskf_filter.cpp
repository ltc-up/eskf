#include "eskf_localizer/kalman_filter/nominal_validity.hpp"
#include <Eigen/Cholesky>

#include "eskf_localizer/kalman_filter/eskf_filter.hpp"
#include "eskf_localizer/kalman_filter/covariance.hpp"

namespace eskf_localizer {
namespace {

/// Existing correction-domain limits: attitude rad, gyro bias rad/s, accel bias m/s^2.
constexpr double kMaximumAttitudeCorrectionRad = 0.15;
constexpr double kMaximumGyroBiasCorrectionRadPerSec = 0.03;
constexpr double kMaximumAccelBiasCorrectionMps2 = 0.3;

} // namespace

/**
 * @brief Apply an innovation-gated 15D error update with Joseph covariance form.
 * @param e Nominal state and covariance; unchanged on a rejected update.
 * @param o Measurement residual, Jacobian, covariance and optional NIS limit.
 * @return Acceptance and a stable reason code; NIS is populated after a valid solve.
 */
UpdateResult
josephUpdate(Estimate& e, const LinearizedObservation& o, uint16_t research_zero_gain_rows)
{
  UpdateResult out;
  const auto n = o.residual.size();
  if (n < 1 || o.H.rows() != n || o.H.cols() != 15 || o.R.rows() != n || o.R.cols() != n ||
      !validNominal(e.x) || !std::isfinite(o.nis_limit) || !o.residual.allFinite() ||
      !o.H.allFinite() || !o.R.allFinite() ||
      (o.R - o.R.transpose()).cwiseAbs().maxCoeff() > 1e-8 || !validCovariance(e.P)) {
    out.reason = "INVALID_INPUT";
    return out;
  }
  if (o.R.llt().info() != Eigen::Success) {
    out.reason = "INVALID_R";
    return out;
  }

  // Factor once, then reuse the solve for the NIS gate and Kalman gain.
  out.innovation = o.residual;
  out.nis_limit = o.nis_limit;
  if (o.capture_update_matrices) {
    out.prior_state_covariance = e.P;
    out.observation_jacobian = o.H;
  }
  out.measurement_covariance = o.R;
  out.projected_state_covariance = o.H * e.P * o.H.transpose();
  const Eigen::MatrixXd S = out.projected_state_covariance + o.R;
  out.innovation_covariance = S;
  if (!S.allFinite()) {
    out.reason = "INVALID_S";
    return out;
  }
  Eigen::LDLT<Eigen::MatrixXd> ldlt(S);
  if (ldlt.info() != Eigen::Success || (ldlt.vectorD().array() <= 0).any()) {
    out.reason = "INVALID_S";
    return out;
  }
  out.nis = o.residual.dot(ldlt.solve(o.residual));
  if (!std::isfinite(out.nis) || out.nis < 0.) {
    out.reason = "INVALID_NIS";
    return out;
  }
  if (o.nis_limit > 0. && out.nis > o.nis_limit) {
    out.reason = "NIS_GATE";
    return out;
  }
  const Eigen::MatrixXd raw_kalman_gain = ldlt.solve(o.H * e.P).transpose();
  Eigen::MatrixXd kalman_gain = raw_kalman_gain;
  if (o.source == "KISTLER" && research_zero_gain_rows != 0) {
    for (int row = 0; row < 15; ++row) {
      if ((research_zero_gain_rows & (uint16_t{1} << row)) != 0) {
        kalman_gain.row(row).setZero();
      }
    }
  }
  if (research_zero_gain_rows != 0) {
    out.raw_kalman_gain = raw_kalman_gain;
  }
  out.kalman_gain = kalman_gain;
  const Vector15 error_correction = kalman_gain * o.residual;
  // Keep the established correction-domain guard: attitude rad, gyro bias
  // rad/s and accelerometer bias m/s^2 are bounded before any state mutation.
  if (!error_correction.allFinite() ||
      error_correction.segment<3>(6).norm() > kMaximumAttitudeCorrectionRad ||
      error_correction.segment<3>(9).norm() > kMaximumGyroBiasCorrectionRadPerSec ||
      error_correction.segment<3>(12).norm() > kMaximumAccelBiasCorrectionMps2) {
    out.reason = "UPDATE_DOMAIN";
    return out;
  }
  const Matrix15 residual_projection = Matrix15::Identity() - kalman_gain * o.H;
  // Joseph form preserves covariance symmetry/positivity; the reset Jacobian
  // transports it through the SO(3) error reset after injecting the correction.
  const Matrix15 reset_jacobian = resetJacobian(error_correction);
  Matrix15 posterior = reset_jacobian *
                       (residual_projection * e.P * residual_projection.transpose() +
                        kalman_gain * o.R * kalman_gain.transpose()) *
                       reset_jacobian.transpose();
  posterior = (0.5 * (posterior + posterior.transpose())).eval();
  if (!validCovariance(posterior)) {
    out.reason = "POSTERIOR_COVARIANCE";
    return out;
  }
  out.position_correction = error_correction.head<3>();
  out.body_position_correction = e.x.R.transpose() * out.position_correction;
  out.observation_dimension = static_cast<int>(n);
  EskfState corrected = e.x;
  inject(corrected, error_correction);
  if (!validNominal(corrected)) {
    out.reason = "INVALID_NOMINAL";
    return out;
  }
  e.x = corrected;
  e.P = posterior;
  out.accepted = true;
  out.reason = "ACCEPT";
  return out;
}
} // namespace eskf_localizer
