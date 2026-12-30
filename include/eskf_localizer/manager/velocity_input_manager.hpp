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

  void reset();

  // EAV25 compatibility: raw CAN identity and converted twist must agree.
  // Return false only for a new invalid raw sample (caller retires eligibility).
  bool observeLegacyRaw(uint64_t stamp_ns, double left_rad_s,
                        std::chrono::steady_clock::time_point received);
  const char* legacyRejection(const WheelVelocityMeasurement& sample, bool frame_valid,
                              std::chrono::steady_clock::time_point received,
                              int64_t frontier_ns) const;
  void confirmLegacyInput(int64_t stamp_ns);
  void invalidateLegacyRaw() { legacy_raw_wheel_valid_ = false; }
  void resetLegacy();

  double wheelSpeedAt(int64_t stamp_ns) const;
  VelocitySelection ingestOptical(const OpticalVelocityMeasurement& sample);
  /// Only a preceding, still eligible optical X update can suppress a wheel event.
  VelocitySelection ingestWheel(const WheelVelocityMeasurement& sample,
                                std::optional<double> prior_optical_vx,
                                int64_t prior_optical_stamp = 0);
  void confirmOpticalX(const OpticalVelocityMeasurement& z)
  {
    if (z.use_x && (z.xy.x() >= kKistlerLowSpeedMps) &&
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
    return sample.use_x && !sample.use_y &&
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
  uint64_t latest_legacy_raw_wheel_ns_ = 0;
  uint64_t last_legacy_fused_raw_wheel_ns_ = 0;
  int64_t last_legacy_wheel_output_ns_ = 0;
  bool legacy_raw_wheel_valid_ = false;
  std::chrono::steady_clock::time_point last_legacy_raw_wheel_steady_{};
  int64_t last_kistler_ns_ = 0;
  int64_t last_wheel_ns_ = 0;
  std::set<int64_t> fused_wheel_stamps_;
  double last_wheel_speed_m_s_ = std::numeric_limits<double>::quiet_NaN();
  std::deque<OpticalVelocityMeasurement> pending_optical_x_;
  std::optional<WheelVelocityMeasurement> pending_wheel_;
};

} // namespace eskf_localizer
