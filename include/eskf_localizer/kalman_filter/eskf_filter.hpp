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
  Eigen::VectorXd innovation;
  /// Unmodified innovation when a candidate robust update changes it.
  Eigen::VectorXd raw_innovation;
  double raw_nis = 0.;
  double stationary_ndt_horizontal_variance_scale = 1.0;
  std::string stationary_ndt_scale_mode = "none";
  std::string stationary_state_at_observation;
  /// NIS under configured base R before any bounded robust inflation.
  double raw_model_nis = 0.;
  /// Bounded covariance multiplier applied to the map-XY covariance block.
  double inflation_multiplier = 1.;
  bool robust_applied = false;
  double robust_distance = 0.;
  Eigen::MatrixXd projected_state_covariance;
  Eigen::MatrixXd measurement_covariance;
  /// Populated only when LinearizedObservation::capture_update_matrices is true.
  Eigen::MatrixXd prior_state_covariance, observation_jacobian;
  /// R used for raw physical NIS where candidate gate and update R differ.
  Eigen::MatrixXd gate_measurement_covariance;
  Eigen::MatrixXd innovation_covariance;
  Eigen::MatrixXd kalman_gain;
  /// Unmodified gain before an opt-in research row constraint.
  Eigen::MatrixXd raw_kalman_gain;
  Eigen::Vector3d position_correction = Eigen::Vector3d::Zero();
  // I8-P2 lidar diagnostics at original Header state, never frontier deltas.
  std::string quality, quality_reason, fusion_state;
  bool recovery_requested = false;
  double full_reference_nis = std::numeric_limits<double>::quiet_NaN();
  bool full_physical_gate_pass = false;
  int observation_dimension = 0;
  /// Actual fused Wheel/Kistler velocity rows (X=1, Y=2), zero for rejected/non-velocity events.
  uint8_t fused_velocity_axes = 0;
  Eigen::MatrixXd base_measurement_covariance, input_measurement_covariance;
  Eigen::MatrixXd reliable_projection;
  Eigen::Vector3d body_position_correction = Eigen::Vector3d::Zero();
  /// Multi-frame innovation monitor diagnostics (NaN/0 when disabled).
  double monitor_statistic = std::numeric_limits<double>::quiet_NaN();
  bool monitor_faulted = false;
  /// SIM-8: full 6D NIS under the configured base R, before monitor scaling,
  /// isolation or bounded inflation. NaN when not evaluated.
  double base_nis = std::numeric_limits<double>::quiet_NaN();
};

/**
 * @brief Apply a gated error-state update with Joseph covariance and SO(3) reset.
 * @param e Nominal state and 15 x 15 covariance, modified only on acceptance.
 * @param o Residual, Jacobian, covariance and optional NIS limit.
 * @return Acceptance flag, diagnostic reason and normalized innovation squared.
 */
UpdateResult
josephUpdate(Estimate& e, const LinearizedObservation& o, uint16_t research_zero_gain_rows = 0);
} // namespace eskf_localizer
