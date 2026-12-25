#pragma once

#include <Eigen/Core>
#include <cmath>
#include <cstdint>
#include <string>

namespace eskf_localizer {

enum class SmootherState { BYPASS, ACTIVE, RELEASING, DEGRADED };

const char* smootherStateName(SmootherState state);

/** @brief Causal output-side residual smoother configuration. */
struct CorrectionSmootherConfig
{
  double time_constant_s = 0.3;
  double max_lateral_step_m = 0.002;
  double max_residual_m = 0.3;
  double low_speed_max_mps = 8.0;
  double braking_decel_mps2 = 3.0;
  double braking_max_speed_mps = 50.0;
  double reset_gap_s = 0.5;
  /// Bounded fade-out when the active regime ends with residual still pending.
  double release_speed_margin_mps = 2.0;
  double release_max_duration_s = 1.5;
  double release_time_constant_s = 0.05;

  bool valid(std::string& why) const;
};

struct CorrectionSmootherInput
{
  int64_t stamp_ns = 0;
  /// Raw C1 base_link position in map XY, metres.
  Eigen::Vector2d p_raw_map = Eigen::Vector2d::Zero();
  /// Raw C1 base_link velocity in map axes, metres per second.
  Eigen::Vector2d v_map = Eigen::Vector2d::Zero();
  /// Raw C1 base_link yaw in map axes, radians.
  double yaw_rad = 0.0;
};

struct CorrectionSmootherOutput
{
  Eigen::Vector2d p_smooth_map = Eigen::Vector2d::Zero();
  SmootherState state = SmootherState::BYPASS;
  bool active_regime = false;
  bool degraded = false;
  bool reset_now = false;
  double dt_s = 0.0;
  double speed_mps = 0.0;
  double residual_norm_m = 0.0;
  double residual_lateral_m = 0.0;
  double residual_longitudinal_m = 0.0;
  double step_total_m = 0.0;
  double step_lateral_m = 0.0;
  std::string degraded_reason;
};

/**
 * @brief Release C1 correction residual with motion-compensated first-order smoothing.
 *
 * The smoother tracks the true raw output and emits `p_smooth` only on a separate
 * topic. Prediction uses the raw output velocity so ordinary travel does not acquire
 * low-pass phase lag; `p_raw - p_pred` (the correction residual) is released with
 * tau (or capped laterally at max_lateral_step_m), never using future samples.
 * Outside low-speed/braking/stationary regimes output equals raw, except a bounded
 * RELEASING fade-out (speed <= max(low_speed_max, braking_max_speed) +
 * release_speed_margin, duration <= release_max_duration_s) that rate-limits any
 * remaining residual to max_lateral_step_m per sample so regime exit does not inject a
 * step, including high-speed braking exits. If the accumulated residual exceeds
 * max_residual_m or inputs are non-finite, smoothing latches DEGRADED and output equals
 * raw until reset().
 */
class CorrectionSmoother
{
public:
  explicit CorrectionSmoother(CorrectionSmootherConfig config = {}) : config_(config)
  {
  }

  CorrectionSmootherOutput update(const CorrectionSmootherInput& input);
  void reset();

  SmootherState state() const
  {
    return state_;
  }
  bool degraded() const
  {
    return degraded_;
  }
  const std::string& degradedReason() const
  {
    return degraded_reason_;
  }
  uint64_t resetCount() const
  {
    return reset_count_;
  }
  const CorrectionSmootherConfig& config() const
  {
    return config_;
  }

private:
  CorrectionSmootherConfig config_;
  SmootherState state_ = SmootherState::BYPASS;
  bool degraded_ = false;
  std::string degraded_reason_;
  bool have_last_sample_ = false;
  int64_t last_sample_ns_ = 0;
  double prev_speed_mps_ = 0.0;
  Eigen::Vector2d last_raw_map_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d last_v_map_ = Eigen::Vector2d::Zero();
  bool initialized_ = false;
  int64_t last_active_ns_ = 0;
  int64_t release_start_ns_ = 0;
  Eigen::Vector2d p_smooth_map_ = Eigen::Vector2d::Zero();
  uint64_t reset_count_ = 0;
};

} // namespace eskf_localizer
