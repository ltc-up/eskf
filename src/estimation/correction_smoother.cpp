#include "eskf_localizer/estimation/correction_smoother.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace eskf_localizer {

const char* smootherStateName(SmootherState state)
{
  switch (state) {
  case SmootherState::BYPASS:
    return "BYPASS";
  case SmootherState::ACTIVE:
    return "ACTIVE";
  case SmootherState::RELEASING:
    return "RELEASING";
  case SmootherState::DEGRADED:
    return "DEGRADED";
  }
  return "UNKNOWN";
}

bool CorrectionSmootherConfig::valid(std::string& why) const
{
  if (!std::isfinite(time_constant_s) || time_constant_s <= 0.0 || time_constant_s > 10.0) {
    why = "smoothing.time_constant_s must be in (0, 10]";
    return false;
  }
  if (!std::isfinite(max_lateral_step_m) || max_lateral_step_m < 0.0) {
    why = "smoothing.max_lateral_step_m must be nonnegative";
    return false;
  }
  if (!std::isfinite(max_residual_m) || max_residual_m <= 0.0) {
    why = "smoothing.max_residual_m must be positive";
    return false;
  }
  if (!std::isfinite(low_speed_max_mps) || low_speed_max_mps < 0.0) {
    why = "smoothing.low_speed_max_mps must be nonnegative";
    return false;
  }
  if (!std::isfinite(braking_decel_mps2) || braking_decel_mps2 <= 0.0) {
    why = "smoothing.braking_decel_mps2 must be positive";
    return false;
  }
  if (!std::isfinite(braking_max_speed_mps) || braking_max_speed_mps < 0.0) {
    why = "smoothing.braking_max_speed_mps must be nonnegative";
    return false;
  }
  if (!std::isfinite(reset_gap_s) || reset_gap_s <= 0.0) {
    why = "smoothing.reset_gap_s must be positive";
    return false;
  }
  if (!std::isfinite(release_speed_margin_mps) || release_speed_margin_mps < 0.0) {
    why = "smoothing.release_speed_margin_mps must be nonnegative";
    return false;
  }
  if (!std::isfinite(release_max_duration_s) || release_max_duration_s <= 0.0 ||
      release_max_duration_s > 10.0) {
    why = "smoothing.release_max_duration_s must be in (0, 10]";
    return false;
  }
  if (!std::isfinite(release_time_constant_s) || release_time_constant_s <= 0.0 ||
      release_time_constant_s > 10.0) {
    why = "smoothing.release_time_constant_s must be in (0, 10]";
    return false;
  }
  return true;
}

void CorrectionSmoother::reset()
{
  initialized_ = false;
  have_last_sample_ = false;
  last_sample_ns_ = 0;
  last_active_ns_ = 0;
  release_start_ns_ = 0;
  prev_speed_mps_ = 0.0;
  p_smooth_map_.setZero();
  degraded_ = false;
  degraded_reason_.clear();
  state_ = SmootherState::BYPASS;
  ++reset_count_;
}

CorrectionSmootherOutput CorrectionSmoother::update(const CorrectionSmootherInput& input)
{
  CorrectionSmootherOutput out;
  out.p_smooth_map = input.p_raw_map;
  out.state = state_;
  out.degraded = degraded_;

  const bool finite_input = input.p_raw_map.allFinite() && input.v_map.allFinite() &&
                            std::isfinite(input.yaw_rad) && input.stamp_ns > 0;
  if (!finite_input) {
    if (!degraded_) {
      degraded_ = true;
      degraded_reason_ = "NONFINITE_INPUT";
    }
    initialized_ = false;
    have_last_sample_ = false;
    state_ = SmootherState::DEGRADED;
    out.state = state_;
    out.degraded = true;
    out.degraded_reason = degraded_reason_;
    return out;
  }

  double dt = 0.0;
  bool gap = false;
  if (have_last_sample_) {
    dt = static_cast<double>(input.stamp_ns - last_sample_ns_) * 1e-9;
    gap = dt <= 0.0 || dt > config_.reset_gap_s;
  }
  if (gap) {
    initialized_ = false;
    last_active_ns_ = 0;
    release_start_ns_ = 0;
    prev_speed_mps_ = 0.0;
    out.reset_now = true;
  }
  const double speed = input.v_map.norm();
  out.speed_mps = speed;
  bool braking = false;
  if (have_last_sample_ && !gap && dt > 0.0) {
    const double accel = (speed - prev_speed_mps_) / dt;
    braking = speed <= config_.braking_max_speed_mps && accel <= -config_.braking_decel_mps2;
  }
  const bool active_regime = speed <= config_.low_speed_max_mps || braking;
  out.active_regime = active_regime;
  out.dt_s = dt;

  const double yaw = input.yaw_rad;
  const Eigen::Vector2d lateral_axis(-std::sin(yaw), std::cos(yaw));
  const Eigen::Vector2d forward_axis(std::cos(yaw), std::sin(yaw));

  if (degraded_) {
    state_ = SmootherState::DEGRADED;
    out.state = state_;
    out.degraded = true;
    out.degraded_reason = degraded_reason_;
    out.p_smooth_map = input.p_raw_map;
    initialized_ = false;
    release_start_ns_ = 0;
    out.residual_norm_m = 0.0;
    have_last_sample_ = true;
    last_sample_ns_ = input.stamp_ns;
    prev_speed_mps_ = speed;
    last_raw_map_ = input.p_raw_map;
    last_v_map_ = input.v_map;
    return out;
  }

  bool releasing = false;
  if (!active_regime) {
    const Eigen::Vector2d predicted_at_exit = p_smooth_map_ + input.v_map * dt;
    const double residual_to_raw = (input.p_raw_map - predicted_at_exit).norm();
    const double release_speed_limit =
        std::max(config_.low_speed_max_mps, config_.braking_max_speed_mps) +
        config_.release_speed_margin_mps;
    const bool can_release = initialized_ && last_active_ns_ > 0 && !gap && dt > 0.0 &&
                             speed <= release_speed_limit && residual_to_raw > 1e-4;
    if (can_release) {
      if (release_start_ns_ <= 0) {
        release_start_ns_ = input.stamp_ns;
      }
      const double elapsed = static_cast<double>(input.stamp_ns - release_start_ns_) * 1e-9;
      releasing = elapsed <= config_.release_max_duration_s;
    }
    if (!releasing) {
      state_ = SmootherState::BYPASS;
      initialized_ = false;
      last_active_ns_ = 0;
      release_start_ns_ = 0;
      out.state = state_;
      out.p_smooth_map = input.p_raw_map;
      out.step_total_m = 0.0;
      out.step_lateral_m = 0.0;
      out.residual_norm_m = 0.0;
      have_last_sample_ = true;
      last_sample_ns_ = input.stamp_ns;
      prev_speed_mps_ = speed;
      last_raw_map_ = input.p_raw_map;
      last_v_map_ = input.v_map;
      return out;
    }
    state_ = SmootherState::RELEASING;
    out.state = state_;
  } else {
    release_start_ns_ = 0;
    state_ = SmootherState::ACTIVE;
    out.state = state_;
  }
  if ((!initialized_ || last_active_ns_ <= 0) && have_last_sample_ && !gap) {
    p_smooth_map_ = last_raw_map_;
    last_active_ns_ = last_sample_ns_;
    initialized_ = true;
  }
  if (!initialized_ || last_active_ns_ <= 0) {
    p_smooth_map_ = input.p_raw_map;
    initialized_ = true;
    last_active_ns_ = input.stamp_ns;
    state_ = SmootherState::ACTIVE;
    out.state = state_;
    out.p_smooth_map = p_smooth_map_;
    out.step_total_m = 0.0;
    out.step_lateral_m = 0.0;
    out.residual_norm_m = 0.0;
    have_last_sample_ = true;
    last_sample_ns_ = input.stamp_ns;
    prev_speed_mps_ = speed;
    last_raw_map_ = input.p_raw_map;
    last_v_map_ = input.v_map;
    return out;
  }

  const double active_dt = static_cast<double>(input.stamp_ns - last_active_ns_) * 1e-9;
  if (!(active_dt > 0.0) || active_dt > config_.reset_gap_s) {
    p_smooth_map_ = input.p_raw_map;
    last_active_ns_ = input.stamp_ns;
    out.p_smooth_map = p_smooth_map_;
    out.reset_now = true;
    out.residual_norm_m = 0.0;
    have_last_sample_ = true;
    last_sample_ns_ = input.stamp_ns;
    prev_speed_mps_ = speed;
    last_raw_map_ = input.p_raw_map;
    last_v_map_ = input.v_map;
    return out;
  }

  const Eigen::Vector2d prediction = p_smooth_map_ + input.v_map * active_dt;
  const Eigen::Vector2d residual_before_release = input.p_raw_map - prediction;
  const double tau = releasing ? config_.release_time_constant_s : config_.time_constant_s;
  const double alpha = -std::expm1(-active_dt / tau);
  Eigen::Vector2d delta = alpha * residual_before_release;
  double lateral_out = 0.0;
  if (releasing) {
    if (config_.max_lateral_step_m > 0.0 && delta.norm() > config_.max_lateral_step_m) {
      delta *= config_.max_lateral_step_m / delta.norm();
    }
    lateral_out = delta.dot(lateral_axis);
  } else {
    const double lateral_delta = delta.dot(lateral_axis);
    const double longitudinal_delta = delta.dot(forward_axis);
    double lateral_clamped = lateral_delta;
    if (config_.max_lateral_step_m > 0.0) {
      lateral_clamped = std::clamp(
          lateral_delta, -config_.max_lateral_step_m, config_.max_lateral_step_m);
    }
    delta = forward_axis * longitudinal_delta + lateral_axis * lateral_clamped;
    lateral_out = lateral_clamped;
  }
  const Eigen::Vector2d candidate = prediction + delta;
  const Eigen::Vector2d accumulated_residual = input.p_raw_map - candidate;
  const double residual_norm = accumulated_residual.norm();
  if (!candidate.allFinite() || !std::isfinite(residual_norm) ||
      residual_norm > config_.max_residual_m) {
    degraded_ = true;
    degraded_reason_ = candidate.allFinite() && std::isfinite(residual_norm)
                           ? "RESIDUAL_EXCEEDED"
                           : "NONFINITE_RESIDUAL";
    initialized_ = false;
    release_start_ns_ = 0;
    p_smooth_map_ = input.p_raw_map;
    state_ = SmootherState::DEGRADED;
    out.state = state_;
    out.degraded = true;
    out.degraded_reason = degraded_reason_;
    out.p_smooth_map = input.p_raw_map;
    out.residual_norm_m = std::isfinite(residual_norm) ? residual_norm : 0.0;
    out.residual_lateral_m = accumulated_residual.dot(lateral_axis);
    out.residual_longitudinal_m = accumulated_residual.dot(forward_axis);
    out.step_total_m = (input.p_raw_map - input.p_raw_map).norm();
    out.step_lateral_m = 0.0;
    have_last_sample_ = true;
    last_sample_ns_ = input.stamp_ns;
    prev_speed_mps_ = speed;
    last_raw_map_ = input.p_raw_map;
    last_v_map_ = input.v_map;
    return out;
  }

  p_smooth_map_ = candidate;
  last_active_ns_ = input.stamp_ns;
  out.p_smooth_map = p_smooth_map_;
  out.residual_norm_m = residual_norm;
  out.residual_lateral_m = accumulated_residual.dot(lateral_axis);
  out.residual_longitudinal_m = accumulated_residual.dot(forward_axis);
  out.step_lateral_m = lateral_out;
  out.step_total_m = delta.norm();
  have_last_sample_ = true;
  last_sample_ns_ = input.stamp_ns;
  prev_speed_mps_ = speed;
  last_raw_map_ = input.p_raw_map;
  last_v_map_ = input.v_map;
  return out;
}

} // namespace eskf_localizer
