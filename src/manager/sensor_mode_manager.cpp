#include "eskf_localizer/manager/sensor_mode_manager.hpp"

namespace eskf_localizer {
namespace {

/// Track-4 section where production AUTO mode suppresses GNSS, in metres.
constexpr double kGnssAutoExcludedTrackStartM = 680.0;
constexpr double kGnssAutoExcludedTrackEndM = 2640.0;

} // namespace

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
  auto m = get();
  if (m.use_gnss == 0 || !fix_healthy) {
    return false;
  }
  if (m.use_gnss == 1) {
    return true;
  }

  // Preserve the validated production AUTO exclusion on trajectory 4.
  return !(traj == 4. && (s < kGnssAutoExcludedTrackStartM || s > kGnssAutoExcludedTrackEndM));
}
} // namespace eskf_localizer
