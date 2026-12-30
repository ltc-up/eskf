#include "eskf_localizer/kalman_filter/eskf_state.hpp"
#include "eskf_localizer/estimation/output_predictor.hpp"

#include <algorithm>
#include <cmath>

namespace eskf_localizer {

namespace {
bool advanceHeld(Estimate& estimate,
                 const ImuSample& held,
                 int64_t target_ns,
                 const ImuNoise& noise)
{
  if (target_ns < estimate.x.stamp_ns) {
    return false;
  }
  const double total_s = (target_ns - estimate.x.stamp_ns) * 1e-9;
  if (total_s == 0.0) {
    return true;
  }
  if (!(noise.max_interval_s > 0.0)) {
    return false;
  }
  const size_t count = static_cast<size_t>(std::ceil(total_s / noise.max_interval_s));
  const double dt = total_s / static_cast<double>(count);
  for (size_t i = 0; i < count; ++i) {
    if (!propagate(estimate, held, dt, noise)) {
      return false;
    }
  }
  estimate.x.stamp_ns = target_ns;
  return true;
}

bool applyFeedback(Estimate& output,
                   const Estimate& posterior,
                   double dt_s,
                   double tau_s,
                   OutputPredictor::TrackingError& error)
{
  if (!(dt_s > 0.0) || !(tau_s > 0.0) || !std::isfinite(tau_s)) {
    return false;
  }
  Eigen::Vector3d attitude_error;
  {
    const Eigen::Vector3d dp = posterior.x.p - output.x.p;
    const Eigen::Vector3d dv = posterior.x.v - output.x.v;
    const Eigen::Vector3d dtheta = so3Log(output.x.R.transpose() * posterior.x.R);
    const double alpha = -std::expm1(-dt_s / tau_s);
    output.x.p += alpha * dp;
    output.x.v += alpha * dv;
    output.x.R =
        Eigen::Quaterniond(output.x.R * so3Exp(alpha * dtheta)).normalized().toRotationMatrix();
    attitude_error = so3Log(posterior.x.R.transpose() * output.x.R);
    error = {dp.norm(), dv.norm(), dtheta.norm(), (alpha * dp).norm(), (alpha * dtheta).norm()};
  }
  output.x.bg = posterior.x.bg;
  output.x.ba = posterior.x.ba;
  return validNominal(output.x) && attitude_error.allFinite();
}
} // namespace

void OutputPredictor::reset(const Estimate& posterior, const ImuSample& imu)
{
  history_.clear();
  error_ = {};
  if (posterior.x.stamp_ns > 0 && imu.stamp_ns >= posterior.x.stamp_ns &&
      validNominal(posterior.x) && posterior.P.allFinite() && imu.omega.allFinite() &&
      imu.force.allFinite()) {
    history_.push_back({posterior, imu});
  }
}

bool OutputPredictor::advance(const ImuSample& imu, const Estimate& posterior)
{
  if (posterior.x.stamp_ns != imu.stamp_ns || !validNominal(posterior.x) ||
      !posterior.P.allFinite() || !imu.omega.allFinite() || !imu.force.allFinite()) {
    return false;
  }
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
  if (!applyFeedback(output, posterior, dt_s, feedback_tau_s_, error_)) {
    return false;
  }
  history_.push_back({std::move(output), imu});
  while (history_.size() > 2 && imu.stamp_ns - history_.front().estimate.x.stamp_ns > kHistoryNs) {
    history_.pop_front();
  }
  return true;
}

bool OutputPredictor::at(int64_t stamp_ns, Estimate& output, ImuSample& held) const
{
  if (history_.empty() || stamp_ns < history_.front().estimate.x.stamp_ns ||
      stamp_ns > history_.back().estimate.x.stamp_ns) {
    return false;
  }
  auto it = std::upper_bound(
      history_.begin(), history_.end(), stamp_ns, [](int64_t stamp, const Snapshot& snapshot) {
        return stamp < snapshot.estimate.x.stamp_ns;
      });
  if (it == history_.begin()) {
    return false;
  }
  --it;
  output = it->estimate;
  held = it->held;
  return advanceHeld(output, held, stamp_ns, noise_);
}

ContinuousRearOutput::Update ContinuousRearOutput::advance(const ImuSample& imu,
                                                           const Estimate* aligned,
                                                           const Estimate* formal,
                                                           int64_t pose_epoch,
                                                           bool switched,
                                                           bool active)
{
  const bool gap = last_imu_ns_ > 0 &&
                   (imu.stamp_ns <= last_imu_ns_ || imu.stamp_ns - last_imu_ns_ > 50000000LL);
  const bool pose_reset = pose_epoch > 0 && pose_epoch != pose_epoch_ns_;
  last_imu_ns_ = imu.stamp_ns;
  pose_epoch_ns_ = pose_epoch;
  if (pose_reset) {
    begin_ = true;
  }
  Update result;
  result.stamp_ns = imu.stamp_ns;
  if (!aligned) {
    result.status = RearTracker::BadInput;
    predictor_.reset(Estimate{}, ImuSample{});
    return result;
  }
  if (switched || gap || pose_reset || !predictor_.ready()) {
    predictor_.reset(*aligned, imu);
  } else if (!predictor_.advance(imu, *aligned)) {
    result.status = RearTracker::BadInput;
    predictor_.reset(Estimate{}, ImuSample{});
    return result;
  }
  if (!active) {
    if (tracker_.status != RearTracker::Inactive) {
      result.status = RearTracker::Inactive;
    }
    predictor_.reset(*aligned, imu);
    return result;
  }
  if (formal) {
    return track(imu, *formal, *aligned, switched);
  }
  return result;
}

ContinuousRearOutput::Update ContinuousRearOutput::track(const ImuSample& imu,
                                                         const Estimate& formal,
                                                         const Estimate& aligned,
                                                         bool switched)
{
  const auto t = imu.stamp_ns;
  const auto slot = formal.x.stamp_ns;
  Update result;
  result.stamp_ns = slot;
  Estimate shadow;
  ImuSample u;
  if (slot < t || slot - t > 50000000LL || !predictor_.at(t, shadow, u)) {
    result.status = RearTracker::BadInput;
    return result;
  }
  const auto rear = [&](const Estimate& e) -> Eigen::Vector2d {
    return (e.x.p - e.x.R * imu_in_base_).head<2>();
  };
  auto update = [&](const Estimate& e, bool begin) {
    const auto& x = shadow.x;
    const Eigen::Vector3d v = x.v - x.R * ((u.omega - x.bg).cross(imu_in_base_));
    return tracker_.update(
        e.x.stamp_ns, begin, true, rear(e), v.head<2>(), std::atan2(x.R(1, 0), x.R(0, 0)));
  };
  if (!begin_ && switched && slot - tracker_.last > 50000000LL && t > tracker_.last && t < slot) {
    update(aligned, false);
  }
  const int count = static_cast<int>(std::ceil((slot - t) * 1e-9 / .025));
  for (int i = 0; i < count; ++i) {
    if (!propagate(shadow, u, (slot - t) * 1e-9 / count, ImuNoise{})) {
      result.status = RearTracker::BadInput;
      return result;
    }
  }
  shadow.x.stamp_ns = slot;
  const auto status = update(formal, begin_);
  begin_ = false;
  result.track_attempt = true;
  result.status = status;
  result.residual = (rear(formal) - tracker_.p).norm();
  if (status == RearTracker::Valid) {
    shadow.x.p.head<2>() = tracker_.p + (shadow.x.R * imu_in_base_).head<2>();
    result.estimate = std::move(shadow);
    result.held = u;
  }
  return result;
}

ContinuousRearOutput::Delivery ContinuousRearOutput::delivery(int64_t t) const
{
  if (tracker_.status != RearTracker::Valid) {
    return Delivery::Ok;
  }
  if (t < input_ns_) {
    return Delivery::Rewind;
  }
  if (t - input_ns_ > 50000000LL) {
    return Delivery::Timeout;
  }
  return Delivery::Ok;
}

} // namespace eskf_localizer
