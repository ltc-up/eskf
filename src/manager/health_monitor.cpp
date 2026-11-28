#include <algorithm>

#include "eskf_localizer/manager/health_monitor.hpp"

namespace eskf_localizer {

namespace {
constexpr int64_t kObservationDegradedAfterNs = 1000000000LL;
constexpr int64_t kObservationLostAfterNs = 3000000000LL;
} // namespace

/**
 * @brief Update counters and last-good time for one named event source.
 * @param source Sensor or aggregate diagnostic channel.
 * @param accepted Whether the event passed validity, gating and update checks.
 * @param t Sensor Header timestamp in nanoseconds; used for freshness decisions.
 * @param reason Final event result retained for diagnostics.
 */
void HealthMonitor::record(const std::string& source,
                           bool accepted,
                           int64_t t,
                           const std::string& reason)
{
  auto& h = sources_[source];
  if (accepted) {
    ++h.accepted;
    h.last_good_ns = std::max(h.last_good_ns, t);
    // Initialization is a prior, not a fused observation. Delayed replay can
    // commit an older observation after a newer one, so freshness is monotonic.
    if (source != "IMU" && source != "INITIALIZATION") {
      last_observation_ns_ = std::max(last_observation_ns_, t);
    }
  } else {
    ++h.rejected;
  }
  h.last_reason = reason;
}

/** @brief Keep diagnostic totals but prevent pre-reset observations implying TRACKING. */
void HealthMonitor::resetFreshness()
{
  last_observation_ns_ = 0;
  for (auto& item : sources_) {
    item.second.last_good_ns = 0;
    item.second.last_reason = "FILTER_RESET_WAITING_FOR_OBSERVATION";
  }
}

/**
 * @brief Derive filter health from initialization and accepted observation age.
 * @param now Current ROS clock time in nanoseconds.
 * @param initialized Whether a valid initial pose and IMU sample are available.
 * @return UNINITIALIZED, INITIALIZED, TRACKING, DEGRADED or LOST.
 */
TrackingState HealthMonitor::state(int64_t now, bool initialized) const
{
  if (!initialized) {
    return TrackingState::UNINITIALIZED;
  }
  if (!last_observation_ns_) {
    return TrackingState::INITIALIZED;
  }
  // These are the existing health timeout boundaries, not estimator dynamics.
  if (now - last_observation_ns_ > kObservationLostAfterNs) {
    return TrackingState::LOST;
  }
  if (now - last_observation_ns_ > kObservationDegradedAfterNs) {
    return TrackingState::DEGRADED;
  }
  return TrackingState::TRACKING;
}
} // namespace eskf_localizer
