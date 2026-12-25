#include "eskf_localizer/estimation/ndt_stuck_gate.hpp"

#include <algorithm>
#include <cmath>

namespace eskf_localizer {

double NdtScanMetadata::corrBodyXYNorm() const
{
  if (!std::isfinite(corr_body_x) || !std::isfinite(corr_body_y)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  return std::hypot(corr_body_x, corr_body_y);
}

bool NdtStuckGateConfig::valid(std::string& why) const
{
  if (!std::isfinite(min_speed_mps) || min_speed_mps <= 0.0) {
    why = "lidar.stuck_gate.min_speed_mps must be positive";
    return false;
  }
  if (!std::isfinite(max_iterations) || max_iterations < 0.0) {
    why = "lidar.stuck_gate.max_iterations must be nonnegative";
    return false;
  }
  if (!std::isfinite(max_corr_xy_m) || max_corr_xy_m <= 0.0) {
    why = "lidar.stuck_gate.max_corr_xy_m must be positive";
    return false;
  }
  if (history_size < 2 || min_history < 2 || min_history > history_size) {
    why = "lidar.stuck_gate history requires 2 <= min_history <= history_size";
    return false;
  }
  if (!std::isfinite(max_residual_m) || max_residual_m <= 0.0) {
    why = "lidar.stuck_gate.max_residual_m must be positive";
    return false;
  }
  return true;
}

NdtStuckGateDecision NdtStuckGate::evaluate(const NdtStuckGateSample& sample)
{
  NdtStuckGateDecision d;
  d.speed_mps = sample.speed_mps;
  d.corr_xy_m = sample.corr_xy_m;
  d.iterations = sample.iterations;
  d.history_size = history_.size();
  if (!config_.enabled || !std::isfinite(sample.speed_mps) || !std::isfinite(sample.iterations) ||
      !std::isfinite(sample.corr_xy_m) || !sample.offset_xy.allFinite()) {
    return d;
  }
  if (last_stamp_ns_ > 0 && sample.stamp_ns < last_stamp_ns_) {
    history_.clear();
  }
  d.high_speed_valid = sample.measurement_valid && sample.speed_mps > config_.min_speed_mps;
  if (d.high_speed_valid && history_.size() >= config_.min_history) {
    std::vector<double> xs;
    std::vector<double> ys;
    xs.reserve(history_.size());
    ys.reserve(history_.size());
    for (const auto& h : history_) {
      xs.push_back(h.offset.x());
      ys.push_back(h.offset.y());
    }
    const size_t mid = size_t(xs.size() / 2);
    std::nth_element(xs.begin(), xs.begin() + mid, xs.end());
    double med_x = xs[mid];
    if (xs.size() % 2 == 0) {
      const double lower = *std::max_element(xs.begin(), xs.begin() + mid);
      med_x = 0.5 * (med_x + lower);
    }
    const size_t mid_y = size_t(ys.size() / 2);
    std::nth_element(ys.begin(), ys.begin() + mid_y, ys.end());
    double med_y = ys[mid_y];
    if (ys.size() % 2 == 0) {
      const double lower = *std::max_element(ys.begin(), ys.begin() + mid_y);
      med_y = 0.5 * (med_y + lower);
    }
    d.evaluated = true;
    d.median_offset_x_m = med_x;
    d.median_offset_y_m = med_y;
    d.residual_m = std::hypot(sample.offset_xy.x() - med_x, sample.offset_xy.y() - med_y);
    d.suspect = sample.iterations <= config_.max_iterations &&
                sample.corr_xy_m <= config_.max_corr_xy_m &&
                d.residual_m > config_.max_residual_m;
  }
  if (d.high_speed_valid && !d.suspect) {
    history_.push_back({sample.offset_xy, sample.stamp_ns});
    while (history_.size() > config_.history_size) {
      history_.pop_front();
    }
    last_stamp_ns_ = sample.stamp_ns;
  }
  d.history_size = history_.size();
  return d;
}

} // namespace eskf_localizer
