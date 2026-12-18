#include <cmath>
#include <stdexcept>

#include "eskf_localizer/manager/sensor_mode_manager.hpp"

namespace eskf_localizer {
/** @brief Validate GNSS mode range and atomically publish the source switches. */
bool SensorModeManager::set(const SensorModes& m, std::string& reason)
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
SensorModes SensorModeManager::get() const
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
bool SensorModeManager::gnssEnabled(double traj, double s, bool fix_healthy) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (modes_.use_gnss == 0 || !fix_healthy) {
    return false;
  }
  if (modes_.use_gnss == 1 || !gnss_auto_region_) {
    return true;
  }

  const auto& region = *gnss_auto_region_;
  return !(traj == region.trajectory_id &&
           (s < region.minimum_station_m || s > region.maximum_station_m));
}

void SensorModeManager::configureGnssAutoRegion(std::optional<GnssAutoRegion> region)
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
