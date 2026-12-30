#pragma once
#include <cmath>
#include <cstdint>

namespace eskf_localizer {
// This latch belongs to the localization epoch. Neither resuming publication
// nor regaining a speed observation bounds the integrated position error.
class OutputTrust {
public:
  void observe(double speed, bool optical_x, bool optical_y, bool imu_conflict,
               bool lost)
  {
    if (reason_) return;
    if (lost) reason_ = "TRACK_LOST_RELOCALIZE";
    else if (imu_conflict) reason_ = "IMU_DISAGREEMENT_RELOCALIZE";
    else if (!std::isfinite(speed)) reason_ = "NONFINITE_SPEED";
    else {
      // FA81 high-speed domain, with hysteresis through a braking transition.
      if (speed >= 25.) high_speed_ = true;
      if (speed < 20.) high_speed_ = false;
      if (high_speed_ && (!optical_x || !optical_y))
        reason_ = !optical_x && !optical_y ? "OPTICAL_XY_RELOCALIZE" :
                  !optical_x ? "OPTICAL_X_RELOCALIZE" : "OPTICAL_Y_RELOCALIZE";
    }
  }
  const char* reason() const { return reason_; }

private:
  bool high_speed_ = false;
  const char* reason_ = nullptr;
};
} // namespace eskf_localizer
