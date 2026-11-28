#include <algorithm>

#include "eskf_localizer/manager/health_monitor.hpp"

namespace eskf_localizer {

namespace {
constexpr int64_t kObservationDegradedAfterNs = 1000000000LL;
constexpr int64_t kObservationLostAfterNs = 3000000000LL;
constexpr int64_t kFirstPositionDegradedAfterNs = 1000000000LL;
constexpr int64_t kFirstPositionLostAfterNs = 3000000000LL;
constexpr int64_t kHeaderFutureToleranceNs = 25000000LL;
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
  h.last_event_header_ns = std::max(h.last_event_header_ns, t);
  if (accepted) {
    ++h.accepted;
    h.last_good_ns = std::max(h.last_good_ns, t);
    // Initialization is a prior, not a fused observation. Delayed replay can
    // commit an older observation after a newer one, so freshness is monotonic.
    if (source == "LIDAR" || source == "GNSS") {
      last_observation_ns_ = std::max(last_observation_ns_, t);
    }
  } else {
    ++h.rejected;
  }
  h.last_reason = reason;
}

void HealthMonitor::recordReceived(const std::string& source,
                                   std::chrono::steady_clock::time_point received)
{
  std::lock_guard<std::mutex> lock(receive_mutex_);
  auto& h = received_[source];
  h.last_receive = received;
  ++h.received;
}

void HealthMonitor::expectSource(const std::string& source)
{
  std::lock_guard<std::mutex> lock(receive_mutex_);
  received_.try_emplace(source);
}

std::map<std::string, ReceiveHealth> HealthMonitor::receiveSnapshot() const
{
  std::lock_guard<std::mutex> lock(receive_mutex_);
  return received_;
}

bool HealthMonitor::hasAcceptedPosition(bool use_lidar_pose, bool use_gnss) const
{
  return (use_lidar_pose && sources_.count("LIDAR") && sources_.at("LIDAR").last_good_ns > 0) ||
         (use_gnss && sources_.count("GNSS") && sources_.at("GNSS").last_good_ns > 0);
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
TrackingState HealthMonitor::state(int64_t now, bool initialized,
                                   bool use_lidar_pose, bool use_gnss,
                                   bool active, int64_t active_elapsed_ns) const
{
  if (!initialized) {
    return TrackingState::UNINITIALIZED;
  }
  const auto fresh = [this, now](const char* key) {
    const auto it = sources_.find(key);
    return it != sources_.end() && it->second.last_good_ns > 0 &&
           now - it->second.last_good_ns >= -kHeaderFutureToleranceNs;
  };
  const bool lidar_fresh = fresh("LIDAR") && now - sources_.at("LIDAR").last_good_ns <=
                                                  kObservationLostAfterNs;
  const bool gnss_fresh = fresh("GNSS") && now - sources_.at("GNSS").last_good_ns <=
                                                 kObservationLostAfterNs;
  const bool position_fresh = (use_lidar_pose && lidar_fresh) || (use_gnss && gnss_fresh);
  const bool required_source_seen =
      (use_lidar_pose && sources_.count("LIDAR") && sources_.at("LIDAR").last_good_ns > 0) ||
      (use_gnss && sources_.count("GNSS") && sources_.at("GNSS").last_good_ns > 0);
  if (!required_source_seen) {
    // Manual initialization may wait without a timeout before activation. Once
    // activated, however, the filter must acquire its first position update.
    if (active && active_elapsed_ns >= kFirstPositionLostAfterNs) return TrackingState::LOST;
    if (active && active_elapsed_ns >= kFirstPositionDegradedAfterNs)
      return TrackingState::DEGRADED;
    return TrackingState::INITIALIZED;
  }
  if (!position_fresh || !last_observation_ns_) {
    int64_t latest_required_ns = 0;
    if (use_lidar_pose && sources_.count("LIDAR"))
      latest_required_ns = std::max(latest_required_ns, sources_.at("LIDAR").last_good_ns);
    if (use_gnss && sources_.count("GNSS"))
      latest_required_ns = std::max(latest_required_ns, sources_.at("GNSS").last_good_ns);
    const int64_t age = std::max<int64_t>(0, now - latest_required_ns);
    return age > kObservationLostAfterNs ? TrackingState::LOST : TrackingState::DEGRADED;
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
