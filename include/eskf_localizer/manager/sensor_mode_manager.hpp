#pragma once

#include <mutex>
#include <string>

namespace eskf_localizer {
/** @brief Runtime measurement-source switches; IMU propagation remains active. */
struct SensorModes
{
  /// Apply map-frame LiDAR pose updates.
  bool use_lidar_pose = true;
  /// GNSS control: 0 off, 1 always on, 2 production-compatible AUTO.
  int use_gnss = 0;
  /// Apply raw Kistler planar velocity observations.
  bool use_kistler = true;
  /// Allow Wheel vx when Kistler is low-speed or unavailable.
  bool use_wheel_fallback = true;
};

/** @brief Thread-safe storage and production-compatible GNSS AUTO rule. */
class SensorModeManager
{
public:
  /** @brief Validate and atomically replace modes; returns a diagnostic reason. */
  bool set(const SensorModes& m, std::string& reason);

  /** @brief Return a consistent copy of current sensor modes. */
  SensorModes get() const;

  /** @brief Evaluate GNSS mode 0/1/2, road-section rule and fix health. */
  bool gnssEnabled(double traj, double s, bool fix_healthy) const;

private:
  mutable std::mutex mutex_;
  SensorModes modes_;
};
} // namespace eskf_localizer
