#pragma once
#include <cmath>
#include <stdexcept>

#include <mutex>
#include <optional>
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

/** Deployment-supplied route restriction for AUTO only. Both endpoints are inclusive. */
struct GnssAutoRegion
{
  double trajectory_id;
  double minimum_station_m;
  double maximum_station_m;
};

/** Thread-safe source switches; no map or vehicle identity is fixed in the core. */
class SensorModeManager
{
public:
  /** @brief Validate and atomically replace modes; returns a diagnostic reason. */
  bool set(const SensorModes& m, std::string& reason);

  /** @brief Return a consistent copy of current sensor modes. */
  SensorModes get() const;

  /** @brief Evaluate GNSS mode 0/1/2, road-section rule and fix health. */
  bool gnssEnabled(double traj, double s, bool fix_healthy) const;

  /** Set a deployment route restriction, or nullopt for health-only AUTO. */
  void configureGnssAutoRegion(std::optional<GnssAutoRegion> region);

private:
  mutable std::mutex mutex_;
  SensorModes modes_;
  std::optional<GnssAutoRegion> gnss_auto_region_;
};

/** @brief Validate GNSS mode range and atomically publish the source switches. */
inline bool SensorModeManager::set(const SensorModes& m, std::string& reason)
{
  if (m.use_gnss < 0 || m.use_gnss > 2) {
    reason = "use_gnss must be 0, 1 or 2";
    return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  modes_ = m;
  reason = "ACCEPT";
  return true;
}

/** @brief Return a mutex-protected snapshot for callback-local decisions. */
inline SensorModes SensorModeManager::get() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return modes_;
}

/**
 * @brief Apply OFF/ON/AUTO GNSS selection, including the configured track section.
 * @param traj Planner trajectory identifier.
 * @param s Along-track distance in metres.
 * @param fix_healthy Current GNSS validity result.
 */
inline bool SensorModeManager::gnssEnabled(double traj, double s, bool fix_healthy) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (modes_.use_gnss == 0 || !fix_healthy) {
    return false;
  }
  if (modes_.use_gnss == 1 || !gnss_auto_region_) {
    return true;
  }

  const auto& region = *gnss_auto_region_;
  return traj == region.trajectory_id && s >= region.minimum_station_m &&
         s <= region.maximum_station_m;
}

inline void SensorModeManager::configureGnssAutoRegion(std::optional<GnssAutoRegion> region)
{
  if (region &&
      (!std::isfinite(region->trajectory_id) || !std::isfinite(region->minimum_station_m) ||
       !std::isfinite(region->maximum_station_m) ||
       region->minimum_station_m > region->maximum_station_m)) {
    throw std::invalid_argument("GNSS AUTO route restriction requires finite, ordered bounds");
  }
  std::lock_guard<std::mutex> lock(mutex_);
  gnss_auto_region_ = region;
}
} // namespace eskf_localizer
