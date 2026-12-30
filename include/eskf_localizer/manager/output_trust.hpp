#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace eskf_localizer {
// Output trust is lost on actual input/position failure, not merely a lower
// map weight. A transient fault needs a newer accepted position observation
// and healthy continuous propagation before it can clear.
class OutputTrust {
public:
  void markLost(int64_t t)
  {
    if (reason_ && recovery_after_ns_ == 0) return; // numerical/IMU conflict
    reason_ = "TRACK_LOST_WAIT_POSITION";
    recovery_after_ns_ = std::max(recovery_after_ns_, t);
  }

  void observe(double speed, bool optical_x, bool optical_y, bool imu_conflict,
               bool lost, int64_t t, int64_t recovery_stamp = 0)
  {
    if (reason_ && recovery_after_ns_ == 0) return;
    if (imu_conflict || !std::isfinite(speed)) {
      reason_ = imu_conflict ? "IMU_DISAGREEMENT_RELOCALIZE" : "NONFINITE_SPEED";
      recovery_after_ns_ = 0;
      return;
    }
    if (speed >= 25.) high_speed_ = true;
    if (speed < 20.) high_speed_ = false;
    if (lost) {
      markLost(t);
    } else if (high_speed_ && (!optical_x || !optical_y)) {
      reason_ = !optical_x && !optical_y ? "OPTICAL_XY_WAIT_POSITION" :
                !optical_x ? "OPTICAL_X_WAIT_POSITION" : "OPTICAL_Y_WAIT_POSITION";
      recovery_after_ns_ = std::max(recovery_after_ns_, t);
    } else if (recovery_after_ns_ > 0 && recovery_stamp > recovery_after_ns_ && recovery_stamp <= t) {
      reason_ = nullptr;
      recovery_after_ns_ = 0;
    }
  }
  int64_t recoveryAfter() const { return recovery_after_ns_; }
  const char* reason() const { return reason_; }

private:
  bool high_speed_ = false;
  int64_t recovery_after_ns_ = 0;
  const char* reason_ = nullptr;
};
} // namespace eskf_localizer
