#include <algorithm>
#include <limits>

#include "eskf_localizer/manager/state_machine.hpp"

namespace eskf_localizer {

const char* trackingStateName(TrackingState state)
{
  switch (state) {
  case TrackingState::UNINITIALIZED:
    return "UNINITIALIZED";
  case TrackingState::WAITING_IMU:
    return "WAITING_IMU";
  case TrackingState::INITIALIZED:
    return "INITIALIZED";
  case TrackingState::TRACKING:
    return "TRACKING";
  case TrackingState::DEGRADED:
    return "DEGRADED";
  case TrackingState::LOST:
    return "LOST";
  }
  return "UNKNOWN";
}

namespace {
constexpr int64_t kObservationDegradedAfterNs = 1000000000LL;
constexpr int64_t kObservationLostAfterNs = 3000000000LL;
constexpr int64_t kFirstPositionDegradedAfterNs = 1000000000LL;
constexpr int64_t kFirstPositionLostAfterNs = 3000000000LL;
constexpr int64_t kHeaderFutureToleranceNs = 25000000LL;
} // namespace

bool StateMachine::observeClock(int64_t now_ns,
                                bool use_sim_time,
                                std::chrono::steady_clock::time_point steady_now)
{
  if (!use_sim_time || now_ns <= 0) {
    last_clock_ros_ns_ = 0;
    last_clock_advance_steady_ = {};
    simulation_clock_paused_ = false;
  } else if (last_clock_ros_ns_ == 0 || now_ns != last_clock_ros_ns_) {
    last_clock_ros_ns_ = now_ns;
    last_clock_advance_steady_ = steady_now;
    simulation_clock_paused_ = false;
  } else if (last_clock_advance_steady_.time_since_epoch().count() > 0) {
    simulation_clock_paused_ =
        steady_now - last_clock_advance_steady_ >= std::chrono::milliseconds(200);
  }
  return simulation_clock_paused_;
}

StateMachine::ActivationDecision
StateMachine::activation(const ActivationInputs& input,
                         std::chrono::steady_clock::time_point steady_now) const
{
  ActivationDecision decision;
  decision.state = input.state;
  decision.simulation_clock_paused = input.simulation_clock_paused;
  decision.filter_valid = input.filter_valid;
  const int64_t imu_age_ns = input.selected_imu_ns > 0 ? input.now_ns - input.selected_imu_ns
                                                       : std::numeric_limits<int64_t>::max();
  const bool imu_header_fresh = imu_age_ns >= -25000000LL && imu_age_ns <= 100000000LL;
  const bool imu_steady_fresh =
      input.selected_imu_receive.time_since_epoch().count() > 0 &&
      steady_now - input.selected_imu_receive <= std::chrono::milliseconds(100);
  decision.imu_fresh = input.have_imu && input.imu_values_finite &&
                       (imu_steady_fresh || (input.simulation_clock_paused && imu_header_fresh));
  decision.velocity_fresh =
      (input.use_kistler && acceptedFresh("KISTLER_VX", input.now_ns, 100000000LL)) ||
      (input.use_wheel && acceptedFresh("WHEEL_VX", input.now_ns, 100000000LL));
  decision.allowed =
      input.initialized && decision.imu_fresh && decision.velocity_fresh && decision.filter_valid &&
      (input.state == TrackingState::INITIALIZED || input.state == TrackingState::TRACKING);
  return decision;
}

/**
 * @brief Update counters and last-good time for one named event source.
 * @param source Sensor or aggregate diagnostic channel.
 * @param accepted Whether the event passed validity, gating and update checks.
 * @param t Sensor Header timestamp in nanoseconds; used for freshness decisions.
 * @param reason Final event result retained for diagnostics.
 */
void StateMachine::record(const std::string& source,
                          bool accepted,
                          int64_t t,
                          const std::string& reason)
{
  auto& h = sources_[source];
  h.last_event_header_ns = std::max(h.last_event_header_ns, t);
  auto& stamps = accepted_stamps_[source];
  if (accepted) {
    ++h.accepted;
    stamps.insert(t);
    // Delayed replay can accept an older event; freshness stays monotonic.
  } else {
    ++h.rejected;
  }
  // Revisions only reach back across the replay horizon; bound the history.
  constexpr int64_t kRetentionNs = 10'000'000'000LL;
  while (stamps.size() > 1 && *stamps.begin() < h.last_event_header_ns - kRetentionNs) {
    stamps.erase(stamps.begin());
  }
  if (accepted) {
    h.last_good_ns = std::max(h.last_good_ns, *stamps.rbegin());
  }
  h.last_reason = reason;
}

void StateMachine::revise(const std::string& source,
                          bool was_accepted,
                          bool accepted,
                          int64_t t,
                          const std::string& reason)
{
  if (was_accepted == accepted) {
    return;
  }
  auto& h = sources_[source];
  auto& stamps = accepted_stamps_[source];
  if (was_accepted) {
    if (h.accepted > 0) {
      --h.accepted;
    }
    ++h.rejected;
    const auto it = stamps.find(t);
    if (it != stamps.end()) {
      stamps.erase(it);
    }
  } else {
    if (h.rejected > 0) {
      --h.rejected;
    }
    ++h.accepted;
    stamps.insert(t);
  }
  h.last_good_ns = stamps.empty() ? 0 : *stamps.rbegin();
  h.last_reason = reason;
}

void StateMachine::recordReceived(const std::string& source,
                                  std::chrono::steady_clock::time_point received)
{
  std::lock_guard<std::mutex> lock(receive_mutex_);
  auto& h = received_[source];
  h.last_receive = received;
  ++h.received;
}

void StateMachine::expectSource(const std::string& source)
{
  std::lock_guard<std::mutex> lock(receive_mutex_);
  received_.try_emplace(source);
}

std::map<std::string, ReceiveHealth> StateMachine::receiveSnapshot() const
{
  std::lock_guard<std::mutex> lock(receive_mutex_);
  return received_;
}

bool StateMachine::hasAcceptedPosition(bool use_lidar_pose, bool use_gnss) const
{
  return (use_lidar_pose && sources_.count("LIDAR") && sources_.at("LIDAR").last_good_ns > 0) ||
         (use_gnss && sources_.count("GNSS") && sources_.at("GNSS").last_good_ns > 0);
}

/** @brief Keep diagnostic totals but prevent pre-reset observations implying TRACKING. */
void StateMachine::resetFreshness()
{
  for (auto& item : sources_) {
    item.second.last_good_ns = 0;
    item.second.last_reason = "FILTER_RESET_WAITING_FOR_OBSERVATION";
  }
  accepted_stamps_.clear();
}

int64_t StateMachine::lastAccepted(const char* source) const
{
  const auto it = sources_.find(source);
  return it == sources_.end() ? 0 : it->second.last_good_ns;
}

bool StateMachine::acceptedFresh(const char* source, int64_t now_ns, int64_t max_age_ns) const
{
  const int64_t stamp = lastAccepted(source);
  if (stamp <= 0) {
    return false;
  }
  const int64_t age = now_ns - stamp;
  return age >= -kHeaderFutureToleranceNs && age <= max_age_ns;
}

/**
 * @brief Derive filter health from initialization and accepted observation age.
 * @param now Current ROS clock time in nanoseconds.
 * @param initialized Whether a valid initial pose and IMU sample are available.
 * @return UNINITIALIZED, INITIALIZED, TRACKING, DEGRADED or LOST.
 */
TrackingState StateMachine::state(int64_t now,
                                  bool initialized,
                                  bool use_lidar_pose,
                                  bool use_gnss,
                                  bool active,
                                  int64_t active_elapsed_ns) const
{
  if (!initialized) {
    return TrackingState::UNINITIALIZED;
  }
  const bool lidar_fresh = use_lidar_pose && acceptedFresh("LIDAR", now, kObservationLostAfterNs);
  const bool gnss_fresh = use_gnss && acceptedFresh("GNSS", now, kObservationLostAfterNs);
  const bool position_fresh = lidar_fresh || gnss_fresh;
  const int64_t latest_required_ns =
      std::max(use_lidar_pose ? lastAccepted("LIDAR") : 0, use_gnss ? lastAccepted("GNSS") : 0);
  const bool required_source_seen = latest_required_ns > 0;
  if (!required_source_seen) {
    // Manual initialization may wait without a timeout before activation. Once
    // activated, however, the filter must acquire its first position update.
    if (active && active_elapsed_ns >= kFirstPositionLostAfterNs) {
      return TrackingState::LOST;
    }
    if (active && active_elapsed_ns >= kFirstPositionDegradedAfterNs) {
      return TrackingState::DEGRADED;
    }
    return TrackingState::INITIALIZED;
  }
  if (!position_fresh) {
    const int64_t age = std::max<int64_t>(0, now - latest_required_ns);
    return age > kObservationLostAfterNs ? TrackingState::LOST : TrackingState::DEGRADED;
  }
  // These are the existing health timeout boundaries, not estimator dynamics.
  if (now - latest_required_ns > kObservationDegradedAfterNs) {
    return TrackingState::DEGRADED;
  }
  return TrackingState::TRACKING;
}

TrackingState StateMachine::trackingState(const TrackingInputs& input) const
{
  const auto severity = [](TrackingState value) {
    switch (value) {
    case TrackingState::UNINITIALIZED:
      return 5;
    case TrackingState::WAITING_IMU:
      return 4;
    case TrackingState::LOST:
      return 3;
    case TrackingState::DEGRADED:
      return 2;
    case TrackingState::INITIALIZED:
      return 1;
    case TrackingState::TRACKING:
      return 0;
    }
    return 5;
  };
  const auto observation = state(input.now_ns,
                                 input.initialized,
                                 input.use_lidar_pose,
                                 input.use_gnss,
                                 input.active,
                                 input.active_elapsed_ns);
  if (!input.initialized) {
    return input.waiting_for_imu ? TrackingState::WAITING_IMU : observation;
  }

  constexpr int64_t kImuLostAfterNs = 3000000000LL;
  constexpr int64_t kImuDegradedAfterNs = 100000000LL;
  TrackingState propagation = TrackingState::TRACKING;
  if (input.committed_imu_ns <= 0 || input.now_ns - input.committed_imu_ns > kImuLostAfterNs) {
    propagation = TrackingState::LOST;
  } else if (input.both_imu_unavailable ||
             input.now_ns - input.committed_imu_ns > kImuDegradedAfterNs) {
    propagation = TrackingState::DEGRADED;
  }
  auto aggregate = observation;
  if (severity(propagation) > severity(aggregate)) {
    aggregate = propagation;
  }
  return aggregate;
}

StateMachine::StatusSnapshot StateMachine::status(const StatusInputs& input) const
{
  StatusSnapshot out;
  out.steady_now = input.steady_now;
  out.state = trackingState(input.tracking);
  out.initialized = input.tracking.initialized;
  out.publication_active = input.publication_active;
  out.activation_requested = input.activation_requested;
  out.activation = input.publication_active     ? "ACTIVE"
                   : input.activation_requested ? "REQUESTED_WAITING"
                                                : "OFF";
  out.activation_wait_reason =
      input.publication_active ? std::string{} : input.activation_wait_reason;
  out.simulation_clock_paused = input.simulation_clock_paused;
  out.committed_imu_ns = input.tracking.committed_imu_ns;
  out.vectornav_calibration_pairs = input.vectornav_calibration_pairs;
  out.first_position_waiting =
      input.publication_active && !hasAcceptedPosition(input.lidar_enabled, input.gnss_enabled);
  out.imu_source = input.bosch_selected ? "Bosch" : input.vectornav_selected ? "VectorNav" : "none";
  out.sources = sources_;
  out.receives = receiveSnapshot();
  const auto accepted_fresh = [this, &input](const char* name, int64_t max_age_ns) {
    return acceptedFresh(name, input.tracking.now_ns, max_age_ns);
  };
  out.imu_fresh = accepted_fresh("IMU", 25000000LL);
  out.lidar_fresh = input.lidar_enabled && accepted_fresh("LIDAR", 3000000000LL);
  const bool position_fresh =
      out.lidar_fresh || (input.gnss_enabled && accepted_fresh("GNSS", 3000000000LL));
  const bool kistler_y_fresh = input.kistler_enabled && accepted_fresh("KISTLER_VY", 100000000LL);
  const auto radar_fresh=[&](int64_t t){
    const auto age=input.tracking.now_ns-t;
    return input.radar_enabled&&t>0&&age>=0&&age<=250000000LL;
  };
  const bool radar_y_fresh=radar_fresh(input.radar_y_ns);
  out.vy_fresh = kistler_y_fresh || radar_y_fresh;
  const auto vx_age = input.tracking.now_ns - input.fused_vx_ns;
  const bool vx_fresh = input.fused_vx_ns > 0 && vx_age >= -25000000LL && vx_age <= 100000000LL;
  const bool vx_enabled = input.fused_vx_from_wheel ? input.wheel_enabled : input.kistler_enabled;
  out.vx_source =
      vx_fresh && vx_enabled &&
              accepted_fresh(input.fused_vx_from_wheel ? "WHEEL_VX" : "KISTLER_VX", 100000000LL)
          ? (input.fused_vx_from_wheel ? "Wheel" : "Kistler")
          : "none";
  if(out.vx_source=="none"&&radar_fresh(input.radar_x_ns))out.vx_source="Radar";
  const auto vy_age = input.tracking.now_ns - input.fused_vy_ns;
  out.vy_source = kistler_y_fresh && input.fused_vy_ns > 0 &&
                          vy_age >= -25000000LL && vy_age <= 100000000LL
                      ? "Kistler"
                      : radar_y_fresh ? "Radar" : "none";
  out.sensor_message = input.simulation_clock_paused                 ? "SIM_CLOCK_PAUSED"
                       : !out.imu_fresh                              ? "IMU_UNAVAILABLE"
                       : !input.lidar_enabled && !input.gnss_enabled ? "POSITION_DISABLED"
                       : !position_fresh
                           ? (input.lidar_enabled ? "LIDAR_POSITION_STALE" : "GNSS_POSITION_STALE")
                       : out.vx_source == "none"                ? "VELOCITY_UNAVAILABLE"
                       : input.kistler_enabled && !out.vy_fresh ? "LATERAL_VELOCITY_UNAVAILABLE"
                                                                : "SENSORS_AVAILABLE";
  const auto timeout = [](const std::string& name) {
    if (name.rfind("IMU_", 0) == 0) {
      return 0.10;
    }
    if (name == "LIDAR" || name == "RADAR") {
      return 0.25;
    }
    if (name == "GNSS") {
      return 1.50;
    }
    if (name.find("WHEEL") != std::string::npos || name.find("KISTLER") != std::string::npos) {
      return 0.25;
    }
    return 1.0;
  };
  for (const auto& item : out.receives) {
    const auto age =
        item.second.received == 0
            ? std::numeric_limits<double>::infinity()
            : std::chrono::duration<double>(input.steady_now - item.second.last_receive).count();
    out.receive_status[item.first] = input.simulation_clock_paused ? "PAUSED"
                                     : item.second.received == 0   ? "NO_RX"
                                     : age > timeout(item.first)   ? "STALE"
                                                                   : "RX";
  }
  const auto receive_state = [&out](const std::string& name) {
    const auto it = out.receive_status.find(name);
    return it == out.receive_status.end() ? std::string("NO_RX") : it->second;
  };
  const auto source_state = [&](const char* name,
                                bool enabled,
                                bool selected,
                                bool standby,
                                int64_t fresh_ns,
                                const char* receive_name = nullptr) {
    if (!enabled) {
      return std::string("OFF");
    }
    if (input.simulation_clock_paused) {
      return std::string("PAUSED");
    }
    const auto reception = receive_state(receive_name ? receive_name : name);
    if (reception != "RX") {
      return reception;
    }
    if (selected) {
      return std::string("ACTIVE");
    }
    const auto it = sources_.find(name);
    if (it == sources_.end() || it->second.last_event_header_ns <= 0) {
      return standby ? std::string("STANDBY") : std::string("WAIT");
    }
    const auto& reason = it->second.last_reason;
    if (reason == "MODE_DISABLED" || reason == "AUTO_REGION_DISABLED") {
      return std::string("OFF");
    }
    if (reason == "KISTLER_VX_SELECTED") {
      return std::string("STANDBY");
    }
    if (reason.find("INVALID") != std::string::npos || reason.find("FRAME") != std::string::npos ||
        reason.find("NAN") != std::string::npos) {
      return std::string("INVALID");
    }
    if (reason.find("MISMATCH") != std::string::npos ||
        reason.find("REJECT") != std::string::npos || reason.find("GATE") != std::string::npos) {
      return std::string("REJECTED");
    }
    if (standby) {
      return std::string("STANDBY");
    }
    if (it->second.last_good_ns <= 0) {
      return std::string("WAIT");
    }
    const auto age = input.tracking.now_ns - it->second.last_good_ns;
    return age <= fresh_ns       ? std::string("WAIT")
           : age <= 3000000000LL ? std::string("WARN")
                                 : std::string("STALE");
  };
  out.source_status["IMU_BOSCH"] =
      source_state("IMU_BOSCH", true, input.bosch_selected, true, 25000000LL);
  out.source_status["IMU_VECTORNAV"] =
      source_state("IMU_VECTORNAV", true, input.vectornav_selected, true, 25000000LL);
  out.source_status["KISTLER"] =
      source_state("KISTLER",
                   input.kistler_enabled,
                   out.vx_source == "Kistler" || out.vy_source == "Kistler",
                   true,
                   100000000LL);
  out.source_status["WHEEL"] =
      source_state("WHEEL",
                   input.wheel_enabled,
                   out.vx_source == "Wheel",
                   true,
                   100000000LL,
                   input.legacy_wheel_input ? "LEGACY_WHEEL_TWIST" : "WHEEL");
  out.source_status["LIDAR"] = source_state(
      "LIDAR", input.lidar_enabled, accepted_fresh("LIDAR", 1000000000LL), false, 1000000000LL);
  if(input.radar_enabled) out.source_status["RADAR"] = source_state(
      "RADAR",true,out.vy_source=="Radar" || radar_fresh(input.radar_x_ns),true,250000000LL);
  out.source_status["GNSS"] = source_state(
      "GNSS", input.gnss_enabled, accepted_fresh("GNSS", 3000000000LL), false, 3000000000LL);
  for (const auto& item : sources_) {
    if (out.source_status.count(item.first)) {
      continue;
    }
    // Initialization is a one-shot decision; generic observation freshness
    // must not turn a successful initialization into STALE 100 ms later.
    if (item.first == "INITIALIZATION") {
      continue;
    }
    const auto age = item.second.last_good_ns > 0 ? input.tracking.now_ns - item.second.last_good_ns
                                                  : std::numeric_limits<int64_t>::max();
    const bool inactive = item.second.last_reason == "MODE_DISABLED" ||
                          item.second.last_reason == "AUTO_REGION_DISABLED" ||
                          item.second.last_reason == "KISTLER_VX_SELECTED";
    const bool accepted =
        item.second.last_reason == "IN_ORDER" || item.second.last_reason == "REPROPAGATED" ||
        item.second.last_reason == "INITIALIZED" || item.second.last_reason == "RELOCALIZED" ||
        item.second.last_reason.find("ACCEPT") != std::string::npos;
    out.source_status[item.first] =
        inactive                                ? "OFF"
        : item.second.last_event_header_ns <= 0 ? "WAIT"
        : age > 100000000LL                     ? "STALE"
        : accepted                              ? "ACTIVE"
        : item.second.last_reason.find("MISMATCH") != std::string::npos ||
                item.second.last_reason.find("REJECT") != std::string::npos
            ? "REJECTED"
            : "INVALID";
  }
  const auto init_it = sources_.find("INITIALIZATION");
  if (init_it != sources_.end()) {
    const auto& reason = init_it->second.last_reason;
    const bool accepted = reason == "INITIALIZED" || reason == "REPROPAGATED" ||
                          reason == "RELOCALIZED" || reason.find("ACCEPT") != std::string::npos;
    out.source_status["INITIALIZATION"] = accepted ? "ACTIVE" : "REJECTED";
  }
  for (const auto& item : out.source_status) {
    out.source_level[item.first] =
        item.second == "INVALID"                                                       ? 2
        : item.second == "PAUSED" || item.second == "NO_RX"                            ? 3
        : item.second == "STALE" || item.second == "WARN" || item.second == "REJECTED" ? 1
                                                                                       : 0;
    const auto health = out.sources.find(item.first);
    const bool rejected = health != out.sources.end() && health->second.last_event_header_ns > 0 &&
                          health->second.last_reason != "IN_ORDER" &&
                          health->second.last_reason != "REPROPAGATED" &&
                          health->second.last_reason != "INITIALIZED" &&
                          health->second.last_reason != "RELOCALIZED" &&
                          health->second.last_reason.find("ACCEPT") == std::string::npos &&
                          health->second.last_reason != "MODE_DISABLED" &&
                          health->second.last_reason != "AUTO_REGION_DISABLED" &&
                          health->second.last_reason != "KISTLER_VX_SELECTED";
    out.source_ros_level[item.first] =
        (item.second == "OFF" || item.second == "STANDBY")  ? 0
        : item.second == "NO_RX" || item.second == "PAUSED" ? 3
        : item.second == "STALE"                            ? 3
        : item.second == "WARN" || item.second == "INVALID" || item.second == "REJECTED" || rejected
            ? 2
        : item.second == "WAIT" ? 1
                                : 0;
  }
  for (const auto& item : out.receive_status) {
    out.receive_level[item.first] = item.second == "PAUSED" || item.second == "NO_RX" ? 3
                                    : item.second == "STALE"                          ? 1
                                                                                      : 0;
    const auto timeout = [](const std::string& name) {
      if (name.rfind("IMU_", 0) == 0) {
        return 0.10;
      }
      if (name == "LIDAR" || name == "RADAR") {
        return 0.25;
      }
      if (name == "GNSS") {
        return 1.50;
      }
      if (name.find("WHEEL") != std::string::npos || name.find("KISTLER") != std::string::npos) {
        return 0.25;
      }
      return 1.0;
    };
    out.receive_timeout_s[item.first] = timeout(item.first);
  }
  out.overall_level = out.state == TrackingState::TRACKING ? 0
                      : out.state == TrackingState::LOST   ? 2
                                                           : 1;
  out.sensor_level =
      out.sensor_message == "SIM_CLOCK_PAUSED" || out.sensor_message == "POSITION_DISABLED" ? 3
      : out.sensor_message == "SENSORS_AVAILABLE"                                           ? 0
      : !out.imu_fresh                                                                      ? 2
                                                                                            : 1;
  return out;
}
} // namespace eskf_localizer
