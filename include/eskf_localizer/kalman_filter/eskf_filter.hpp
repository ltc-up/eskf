#pragma once

#include <cstdint>
#include <string>

#include "eskf_localizer/kalman_filter/eskf_state.hpp"

namespace eskf_localizer {
/**
 * @brief Measurement residual and linearization for `residual = z - h(x)`.
 * `H` maps the 15D right-error state into measurement coordinates; `R` is the
 * measurement covariance in the same units and order as the residual.
 */
struct LinearizedObservation
{
  /// Measurement residual `z - h(x)` in the observation's declared units.
  Eigen::VectorXd residual;
  /// Jacobian with columns ordered `[dp,dv,dtheta,dbg,dba]`.
  Eigen::MatrixXd H;
  /// Observation covariance matching residual row order and units.
  Eigen::MatrixXd R;
  /// Stable source name used by replay diagnostics.
  std::string source;
  /// Maximum normalized innovation squared; zero disables this gate.
  double nis_limit = 0.;
  /// Enable expensive prior/H/S capture for offline research diagnostics only.
  bool capture_update_matrices = false;
};

/** @brief Joseph update outcome, including NIS when its solve is valid. */
struct UpdateResult
{
  bool accepted = false;
  std::string reason;
  double nis = 0.;
  double nis_limit = 0.;
  // Raw LiDAR innovation retained for physical-gate regression tests.
  Eigen::VectorXd raw_innovation;
  Eigen::MatrixXd measurement_covariance;
  // Populated only for explicitly requested offline matrix checks.
  Eigen::MatrixXd prior_state_covariance, observation_jacobian;
  Eigen::MatrixXd innovation_covariance, kalman_gain;
  /// Effective observation dimension after native directional map projection.
  int observation_dimension = 0;
  /// Actual fused Wheel/Kistler velocity rows (X=1, Y=2), zero for rejected/non-velocity events.
  uint8_t fused_velocity_axes = 0;
  Eigen::MatrixXd reliable_projection;
};

/**
 * @brief Apply a gated error-state update with Joseph covariance and SO(3) reset.
 * @param e Nominal state and 15 x 15 covariance, modified only on acceptance.
 * @param o Residual, Jacobian, covariance and optional NIS limit.
 * @return Acceptance flag, diagnostic reason and normalized innovation squared.
 */
UpdateResult
josephUpdate(Estimate& e, const LinearizedObservation& o);
} // namespace eskf_localizer
