#pragma once

#include <cstdint>
#include <deque>
#include <limits>
#include <optional>
#include <set>
#include <variant>
#include <vector>

#include "eskf_localizer/measurements/optical_velocity.hpp"
#include "eskf_localizer/measurements/wheel_velocity.hpp"

namespace eskf_localizer {

using SelectedVelocity = std::variant<OpticalVelocityMeasurement, WheelVelocityMeasurement>;

struct VelocitySelection
{
  std::vector<SelectedVelocity> events;
  bool wheel_suppressed_by_kistler = false;
};

/** Sensor-time arbitration only; Replay remains the sole authority for fusion. */
class VelocityInputManager
{
public:
  static constexpr int64_t kWindowNs = 100000000LL;
  static constexpr double kKistlerLowSpeedMps = 1.0;

  /// Research option: a checked, actually fused Kistler sample may supply vx below 1 m/s.
  void setReliabilityFirstLowSpeed(bool enabled)
  {
    reliability_first_low_speed_ = enabled;
  }

  void reset();
  double wheelSpeedAt(int64_t stamp_ns) const;
  VelocitySelection ingestOptical(const OpticalVelocityMeasurement& sample);
  /// Only a preceding, still eligible optical X update can suppress a wheel event.
  VelocitySelection ingestWheel(const WheelVelocityMeasurement& sample,
                                std::optional<double> prior_optical_vx,
                                int64_t prior_optical_stamp = 0);
  void confirmOpticalX(const OpticalVelocityMeasurement& z)
  {
    if (z.use_x && (reliability_first_low_speed_ || z.xy.x() >= kKistlerLowSpeedMps) &&
        pending_wheel_ && std::abs(pending_wheel_->stamp_ns - z.stamp_ns) <= kWindowNs) {
      pending_wheel_.reset();
    }
  }
  /// A selected or deferred wheel does not own an axis until the replay commits it.
  void confirmWheelX(int64_t stamp_ns);
  void reviseWheelX(int64_t stamp_ns, bool fused);
  bool wheelCovers(int64_t stamp_ns) const;
  bool isLowSpeedFallback(const OpticalVelocityMeasurement& sample) const
  {
    return !reliability_first_low_speed_ && sample.use_x && !sample.use_y &&
           sample.xy.x() < kKistlerLowSpeedMps;
  }
  VelocitySelection drain(int64_t now_ns, bool use_kistler, bool use_wheel);

  int64_t lastKistlerStamp() const
  {
    return last_kistler_ns_;
  }

  int64_t lastWheelStamp() const
  {
    return last_wheel_ns_;
  }

  double lastWheelSpeed() const
  {
    return last_wheel_speed_m_s_;
  }

private:
  bool reliability_first_low_speed_ = false;
  int64_t last_kistler_ns_ = 0;
  int64_t last_wheel_ns_ = 0;
  std::set<int64_t> fused_wheel_stamps_;
  double last_wheel_speed_m_s_ = std::numeric_limits<double>::quiet_NaN();
  std::deque<OpticalVelocityMeasurement> pending_optical_x_;
  std::optional<WheelVelocityMeasurement> pending_wheel_;
};

} // namespace eskf_localizer
