#include <algorithm>
#include <cmath>

#include "eskf_localizer/manager/velocity_input_manager.hpp"

namespace eskf_localizer {

void VelocityInputManager::reset()
{
  last_kistler_ns_ = 0;
  last_wheel_ns_ = 0;
  last_wheel_selected_ns_ = 0;
  last_kistler_vx_ = 0.0;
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
    if (z.use_y) selected.events.emplace_back(z);
    return selected;
  }
  last_kistler_vx_ = z.xy.x();
  if (reliability_first_low_speed_ || z.xy.x() >= kKistlerLowSpeedMps) {
    // A pending wheel is retired only after replay confirms optical vx.
    selected.events.emplace_back(z);
  } else {
    auto y = z;
    y.use_x = false;
    if (y.use_y) selected.events.emplace_back(y);
    if (pending_wheel_ && std::abs(pending_wheel_->stamp_ns - z.stamp_ns) <= kWindowNs) {
      selected.events.emplace_back(*pending_wheel_);
      last_wheel_selected_ns_ = pending_wheel_->stamp_ns;
      pending_wheel_.reset();
    } else if (!last_wheel_selected_ns_ ||
               std::abs(z.stamp_ns - last_wheel_selected_ns_) > kWindowNs) {
      auto x = z;
      x.use_y = false;
      pending_optical_x_.push_back(x);
    }
  }
  return selected;
}

VelocitySelection VelocityInputManager::ingestWheel(const WheelVelocityMeasurement& z,
                                                    bool kistler_x_fused)
{
  VelocitySelection selected;
  last_wheel_ns_ = z.stamp_ns;
  last_wheel_speed_m_s_ = z.speed_m_s;
  // Wheel yields only while a Kistler vx observation is actually reaching the
  // filter; adapter status alone must never blank the wheel fallback.
  const bool comparable =
      kistler_x_fused &&
      (reliability_first_low_speed_ || last_kistler_vx_ >= kKistlerLowSpeedMps) &&
      last_kistler_ns_ > 0 && std::abs(z.stamp_ns - last_kistler_ns_) <= kWindowNs;
  if (comparable) {
    selected.wheel_suppressed_by_kistler = true;
    return selected;
  }
  if (!kistler_x_fused || last_kistler_ns_ <= 0 || z.stamp_ns - last_kistler_ns_ > kWindowNs) {
    selected.events.emplace_back(z);
    // Both native and validated legacy wheels own vx in this interval.
    // Keeping the optical fallback would replay a second vx 100 ms later.
    last_wheel_selected_ns_ = z.stamp_ns;
    pending_optical_x_.erase(std::remove_if(pending_optical_x_.begin(),
                                            pending_optical_x_.end(),
                                            [&](const auto& x) {
                                              return std::abs(x.stamp_ns - z.stamp_ns) <=
                                                     kWindowNs;
                                            }),
                             pending_optical_x_.end());
  } else {
    pending_wheel_ = z;
  }
  return selected;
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
  if (pending_wheel_ && now_ns - pending_wheel_->stamp_ns >= kWindowNs) {
    selected.events.emplace_back(*pending_wheel_);
    last_wheel_selected_ns_ = pending_wheel_->stamp_ns;
    pending_wheel_.reset();
  }
  while (!pending_optical_x_.empty() && now_ns - pending_optical_x_.front().stamp_ns >= kWindowNs) {
    auto x = pending_optical_x_.front();
    pending_optical_x_.pop_front();
    if (last_wheel_selected_ns_ && std::abs(x.stamp_ns - last_wheel_selected_ns_) <= kWindowNs) {
      continue;
    }
    selected.events.emplace_back(x);
  }
  return selected;
}

} // namespace eskf_localizer
