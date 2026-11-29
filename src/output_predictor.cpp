#include "eskf_localizer/output_predictor.hpp"

#include <algorithm>
#include <cmath>

namespace eskf_localizer {

namespace {
bool advanceHeld(Estimate& estimate, const ImuSample& held, int64_t target_ns,
                 const ImuNoise& noise)
{
  if (target_ns < estimate.x.stamp_ns) return false;
  const double total_s = (target_ns - estimate.x.stamp_ns) * 1e-9;
  if (total_s == 0.0) return true;
  if (!(noise.max_interval_s > 0.0)) return false;
  const size_t count = static_cast<size_t>(std::ceil(total_s / noise.max_interval_s));
  const double dt = total_s / static_cast<double>(count);
  for (size_t i = 0; i < count; ++i) {
    if (!propagate(estimate, held, dt, noise)) return false;
  }
  estimate.x.stamp_ns = target_ns;
  return true;
}

bool applyFeedback(Estimate& output, const Estimate& posterior, double dt_s,
                   double tau_s, OutputPredictor::TrackingError& error)
{
  if (!(dt_s > 0.0) || !(tau_s > 0.0) || !std::isfinite(tau_s)) return false;
  const Eigen::Vector3d dp = posterior.x.p - output.x.p;
  const Eigen::Vector3d dv = posterior.x.v - output.x.v;
  const Eigen::Vector3d dtheta = so3Log(output.x.R.transpose() * posterior.x.R);
  const double alpha = -std::expm1(-dt_s / tau_s);
  output.x.p += alpha * dp;
  output.x.v += alpha * dv;
  output.x.R = Eigen::Quaterniond(output.x.R * so3Exp(alpha * dtheta))
                   .normalized().toRotationMatrix();
  output.x.bg = posterior.x.bg;
  output.x.ba = posterior.x.ba;
  error = {dp.norm(), dv.norm(), dtheta.norm(),
           (alpha * dp).norm(), (alpha * dtheta).norm()};
  return true;
}
} // namespace

void OutputPredictor::reset(const Estimate& posterior, const ImuSample& imu)
{
  history_.clear();
  error_ = {};
  if (posterior.x.stamp_ns > 0 && imu.stamp_ns >= posterior.x.stamp_ns)
    history_.push_back({posterior, imu});
}

bool OutputPredictor::advance(const ImuSample& imu, const Estimate& posterior)
{
  if (posterior.x.stamp_ns != imu.stamp_ns || !posterior.x.p.allFinite() ||
      !posterior.x.v.allFinite() || !posterior.x.R.allFinite()) return false;
  if (history_.empty()) {
    reset(posterior, imu);
    return ready();
  }
  const int64_t previous_ns = history_.back().estimate.x.stamp_ns;
  const int64_t gap_ns = imu.stamp_ns - previous_ns;
  if (gap_ns <= 0 || gap_ns > kMaximumGapNs) {
    reset(posterior, imu);
    return ready();
  }
  Estimate output = history_.back().estimate;
  if (!advanceHeld(output, history_.back().held, imu.stamp_ns, noise_)) {
    reset(posterior, imu);
    return ready();
  }
  const double dt_s = gap_ns * 1e-9;
  if (!applyFeedback(output, posterior, dt_s, feedback_tau_s_, error_)) return false;
  history_.push_back({std::move(output), imu});
  while (history_.size() > 2 &&
         imu.stamp_ns - history_.front().estimate.x.stamp_ns > kHistoryNs)
    history_.pop_front();
  return true;
}

bool OutputPredictor::correctedAt(int64_t stamp_ns,
                                  const Estimate& aligned_posterior,
                                  Estimate& output, ImuSample& held) {
  if (aligned_posterior.x.stamp_ns != stamp_ns || history_.size() < 2 ||
      stamp_ns < history_.front().estimate.x.stamp_ns ||
      stamp_ns > history_.back().estimate.x.stamp_ns) return false;
  auto it = std::lower_bound(history_.begin(), history_.end(), stamp_ns,
      [](const Snapshot& snapshot, int64_t stamp) {
        return snapshot.estimate.x.stamp_ns < stamp;
      });
  if (it == history_.end()) return false;
  if (it->estimate.x.stamp_ns == stamp_ns) {
    if (it == history_.begin()) return false;
    --it;
  } else {
    if (it == history_.begin()) return false;
    --it;
  }
  output = it->estimate;
  held = it->held;
  if (!advanceHeld(output, held, stamp_ns, noise_)) return false;
  const double dt_s = (stamp_ns - it->estimate.x.stamp_ns) * 1e-9;
  return applyFeedback(output, aligned_posterior, dt_s, feedback_tau_s_, error_);
}

bool OutputPredictor::at(int64_t stamp_ns, Estimate& output, ImuSample& held) const
{
  if (history_.empty() || stamp_ns < history_.front().estimate.x.stamp_ns ||
      stamp_ns > history_.back().estimate.x.stamp_ns) return false;
  auto it = std::upper_bound(history_.begin(), history_.end(), stamp_ns,
      [](int64_t stamp, const Snapshot& snapshot) {
        return stamp < snapshot.estimate.x.stamp_ns;
      });
  if (it == history_.begin()) return false;
  --it;
  output = it->estimate;
  held = it->held;
  return advanceHeld(output, held, stamp_ns, noise_);
}

} // namespace eskf_localizer
