#include "eskf_localizer/sim8_credibility_supervisor.hpp"

#include <cmath>
#include <stdexcept>

namespace eskf_localizer {
namespace {
bool positive(double x) { return std::isfinite(x) && x > 0.; }
bool nonnegative(double x) { return std::isfinite(x) && x >= 0.; }
}

void Sim8CredibilitySupervisor::Config::validate() const {
  const auto& m = motion;
  const auto& v = velocity;
  const auto& r = recovery;
  if (!positive(soft_nis) ||
      !positive(residual_gate_m) || !positive(residual_gate_ratio) ||
      !positive(residual_gate_tol_m) || !positive(residual_gate_jump_m) ||
      !positive(residual_gate_hold_max_s) ||
      (sentinel_policy != "reject" && sentinel_policy != "substitute_calibrated_r") ||
      !positive(m.k_sigma) || !nonnegative(m.wheel_sigma_scale) ||
      !nonnegative(m.sigma_floor_m) || !positive(m.max_dt_s) ||
      !positive(m.window_s) || !positive(m.window_tol_m) ||
      !nonnegative(m.window_order_margin_m) ||
      m.persistence_n == 0 || m.persistence_m < m.persistence_n ||
      !positive(v.window_s) || !positive(v.disagree_mps) ||
      !positive(v.severe_disagree_mps) ||
      v.severe_disagree_mps <= v.disagree_mps ||
      !positive(v.zero_eps_mps) || !positive(v.zero_other_mps) ||
      !positive(v.zero_dwell_s) ||
      !positive(r.min_dp_m) || !positive(r.max_dp_m) ||
      r.max_dp_m <= r.min_dp_m ||
      !(r.attribution_cos > 0. && r.attribution_cos < 1.) ||
      !positive(r.orth_tol_m) || !positive(r.magnitude_tol_m) ||
      !positive(r.lateral_tol_m) ||
      !(r.longitudinal_ratio > 0. && r.longitudinal_ratio <= 1.) ||
      !positive(r.cap_rate_mps) || !positive(r.cap_max_m) ||
      !nonnegative(r.beta_max_m2) || !positive(r.corr_max_m) ||
      !positive(r.max_recovery_s) || !positive(r.suppress_s) ||
      !positive(r.suppress_max_s) || r.suppress_max_s < r.suppress_s ||
      r.confirm_frames == 0) {
    throw std::invalid_argument("invalid sim8 configuration");
  }
}

Sim8CredibilitySupervisor::Sim8CredibilitySupervisor()
    : Sim8CredibilitySupervisor(Config{})
{
}

Sim8CredibilitySupervisor::Sim8CredibilitySupervisor(const Config& config)
    : config_(config)
{
  config_.validate();
}

} // namespace eskf_localizer
