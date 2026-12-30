#include <algorithm>
#include <cmath>

#include "eskf_localizer/manager/velocity_input_manager.hpp"

namespace eskf_localizer {

void VelocityInputManager::reset()
{
  last_kistler_ns_ = 0;
  last_wheel_ns_ = 0;
  fused_wheel_stamps_.clear();
  last_wheel_speed_m_s_ = std::numeric_limits<double>::quiet_NaN();
  pending_optical_x_.clear();
  pending_wheel_.reset();
}

double VelocityInputManager::wheelSpeedAt(int64_t stamp_ns) const
{
  return last_wheel_ns_ > 0 && std::abs(stamp_ns - last_wheel_ns_) <= kWindowNs
             ? last_wheel_speed_m_s_
             : std::numeric_limits<double>::quiet_NaN();
}

VelocitySelection VelocityInputManager::ingestOptical(const OpticalVelocityMeasurement& z)
{
  VelocitySelection selected;
  last_kistler_ns_ = z.stamp_ns;
  if (!z.use_x) {
    if (z.use_y) {
      selected.events.emplace_back(z);
    }
    return selected;
  }
  if (z.xy.x() >= kKistlerLowSpeedMps) {
    // A pending wheel is retired only after replay confirms optical vx.
    selected.events.emplace_back(z);
  } else {
    auto y = z;
    y.use_x = false;
    if (y.use_y) {
      selected.events.emplace_back(y);
    }
    if (pending_wheel_ && pending_wheel_->suppressed) {
      // Only a low optical X at this same Header can undo prefix suppression.
      // Keep the normal wheel deadline, just as when optical arrived first.
      if (pending_wheel_->sample.stamp_ns == z.stamp_ns) {
        pending_wheel_->suppressed = false;
      }
    } else if (pending_wheel_ &&
               std::abs(pending_wheel_->sample.stamp_ns - z.stamp_ns) <= kWindowNs) {
      selected.events.emplace_back(pending_wheel_->sample);
      pending_wheel_.reset();
    }
    // Keep the fallback until its sensor-time arbitration deadline. A late
    // replay revision can revoke a previously accepted wheel before then.
    auto x = z;
    x.use_y = false;
    pending_optical_x_.push_back(x);
  }
  return selected;
}

VelocitySelection VelocityInputManager::ingestWheel(const WheelVelocityMeasurement& z,
                                                    std::optional<double> prior_optical_vx,
                                                    int64_t prior_optical_stamp)
{
  VelocitySelection selected;
  last_wheel_ns_ = z.stamp_ns;
  last_wheel_speed_m_s_ = z.speed_m_s;
  // A checked low-speed Kistler candidate is evidence for the existing wheel
  // priority policy, not a fused X measurement. Do not let the previous
  // high-speed optical owner mask braking wheels for the full freshness window.
  // A future/older candidate cannot release a historical wheel event.
  const bool low_speed_transition =
      prior_optical_stamp > 0 &&
      std::any_of(pending_optical_x_.begin(), pending_optical_x_.end(), [&](const auto& x) {
        return x.stamp_ns > prior_optical_stamp && x.stamp_ns <= z.stamp_ns &&
               z.stamp_ns - x.stamp_ns <= kWindowNs;
      });
  if (prior_optical_vx && !low_speed_transition && (*prior_optical_vx >= kKistlerLowSpeedMps)) {
    pending_wheel_ = PendingWheel{z, true};
    selected.wheel_suppressed_by_kistler = true;
    return selected;
  }
  if (!prior_optical_vx) {
    selected.events.emplace_back(z);
    // Retain optical fallback candidates until the wheel actually fuses.
  } else {
    pending_wheel_ = PendingWheel{z, false};
  }
  return selected;
}

bool VelocityInputManager::wheelCovers(int64_t stamp_ns) const
{
  const auto it = fused_wheel_stamps_.lower_bound(stamp_ns - kWindowNs);
  return it != fused_wheel_stamps_.end() && *it <= stamp_ns + kWindowNs;
}

void VelocityInputManager::confirmWheelX(int64_t stamp_ns)
{
  reviseWheelX(stamp_ns, true);
}

void VelocityInputManager::reviseWheelX(int64_t stamp_ns, bool fused)
{
  if (stamp_ns <= 0) {
    return;
  }
  if (fused) {
    fused_wheel_stamps_.insert(stamp_ns);
  } else {
    fused_wheel_stamps_.erase(stamp_ns);
  }
  if (!fused_wheel_stamps_.empty()) {
    // Candidates expire after one window; retain at least the two adjacent
    // windows for delayed candidates, bounded independently of replay history.
    const auto cutoff = *fused_wheel_stamps_.rbegin() - 3 * kWindowNs;
    fused_wheel_stamps_.erase(fused_wheel_stamps_.begin(), fused_wheel_stamps_.lower_bound(cutoff));
  }
}

VelocitySelection VelocityInputManager::drain(int64_t now_ns, bool use_kistler, bool use_wheel)
{
  VelocitySelection selected;
  if (!use_kistler) {
    pending_optical_x_.clear();
  }
  if (!use_wheel) {
    pending_wheel_.reset();
  }
  if (pending_wheel_ && now_ns - pending_wheel_->sample.stamp_ns >= kWindowNs) {
    if (!pending_wheel_->suppressed) {
      selected.events.emplace_back(pending_wheel_->sample);
    }
    pending_wheel_.reset();
  }
  while (!pending_optical_x_.empty() && now_ns - pending_optical_x_.front().stamp_ns >= kWindowNs) {
    auto x = pending_optical_x_.front();
    pending_optical_x_.pop_front();
    if (wheelCovers(x.stamp_ns)) {
      continue;
    }
    selected.events.emplace_back(x);
  }
  return selected;
}

} // namespace eskf_localizer
