#include <algorithm>
#include <limits>

#include "eskf_localizer/manager/state_machine.hpp"
#include "eskf_localizer/estimation/delayed_replay.hpp"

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

bool StateMachine::recordReplay(const SensorEvent& event,
                                const std::string& source,
                                const ReplayResult& result)
{
  const bool fused = result.accepted && result.update.accepted;
  DecisionRecord decision;
  decision.id = event.id;
  decision.stamp_ns = event.stamp_ns;
  decision.source = source;
  decision.health_accepted =
      result.accepted && (result.reason == "IN_ORDER" || result.reason == "REPROPAGATED" || fused);
  decision.fused = fused;
  decision.fused_velocity_axes = result.update.fused_velocity_axes;
  if (source == "KISTLER") {
    const auto& measurement = std::get<OpticalVelocityMeasurement>(event.data);
    decision.xy = measurement.xy;
    decision.received = measurement.received;
    decision.variance = measurement.axisVariance(0);
    decision.lateral_variance = measurement.axisVariance(1);
    decision.use_x = measurement.use_x;
    decision.use_y = measurement.use_y;
  } else if (source == "WHEEL") {
    const auto& measurement = std::get<WheelVelocityMeasurement>(event.data);
    decision.speed_m_s = measurement.speed_m_s;
    decision.received = measurement.received;
    decision.variance = measurement.observationVariance();
  } else if (source == "LIDAR") {
    decision.lidar_nis = result.update.nis;
    const auto& A = result.update.reliable_projection;
    const bool full_axes =
        A.size() == 0 || (A.rows() == 6 && A.cols() == 6 &&
                          A.isApprox(Eigen::Matrix<double, 6, 6>::Identity(), 1e-12));
    if (full_axes && result.update.measurement_covariance.rows() == 6 &&
        result.update.measurement_covariance.cols() == 6) {
      decision.lidar_covariance << result.update.measurement_covariance(0, 0),
          result.update.measurement_covariance(1, 1), result.update.measurement_covariance(5, 5);
    }
  }
  this->record(source, decision.health_accepted, event.stamp_ns, result.reason);
  if (source == "KISTLER") {
    if (decision.use_x) {
      this->record(
          "KISTLER_VX", (decision.fused_velocity_axes & 1) != 0, event.stamp_ns, result.reason);
    }
    if (decision.use_y) {
      this->record(
          "KISTLER_VY", (decision.fused_velocity_axes & 2) != 0, event.stamp_ns, result.reason);
    }
  } else if (source == "WHEEL") {
    this->record("WHEEL_VX", fused, event.stamp_ns, result.reason);
  }
  if (fused) {
    if ((source == "WHEEL" || (source == "KISTLER" && (decision.fused_velocity_axes & 1))) &&
        event.stamp_ns >= fusion_.velocity_stamp_ns) {
      projectX(&decision);
    }
    if (source == "KISTLER" && (decision.fused_velocity_axes & 2) &&
        event.stamp_ns >= fusion_.lateral_stamp_ns) {
      projectY(&decision);
    }
    if (source == "LIDAR" && event.stamp_ns >= fusion_.lidar_stamp_ns) {
      projectLidar(&decision);
    }
  }
  decisions_.push_back(std::move(decision));
  if (decisions_.size() > 4096) {
    decisions_.pop_front();
  }
  return fused;
}

void StateMachine::projectX(const DecisionRecord* d)
{
  if (!d) {
    fusion_.have_velocity = false;
    fusion_.velocity_stamp_ns = 0;
    return;
  }
  fusion_.velocity.x() = d->source == "KISTLER" ? d->xy.x() : d->speed_m_s;
  fusion_.velocity_stamp_ns = d->stamp_ns;
  fusion_.velocity_receive = d->received;
  fusion_.velocity_from_wheel = d->source == "WHEEL";
  fusion_.velocity_variance = d->variance;
  fusion_.have_velocity = true;
}

void StateMachine::projectY(const DecisionRecord* d)
{
  if (!d) {
    fusion_.have_lateral = false;
    fusion_.lateral_stamp_ns = 0;
    return;
  }
  fusion_.velocity.y() = d->xy.y();
  fusion_.lateral_stamp_ns = d->stamp_ns;
  fusion_.lateral_variance = d->lateral_variance;
  fusion_.have_lateral = true;
}

void StateMachine::projectLidar(const DecisionRecord* d)
{
  if (!d) {
    fusion_.lidar_stamp_ns = 0;
    fusion_.lidar_nis = std::numeric_limits<double>::quiet_NaN();
    fusion_.lidar_covariance.setConstant(std::numeric_limits<double>::quiet_NaN());
    return;
  }
  fusion_.lidar_stamp_ns = d->stamp_ns;
  fusion_.lidar_nis = d->lidar_nis;
  fusion_.lidar_covariance = d->lidar_covariance;
}

StateMachine::RawMotionDecision StateMachine::rawMotion(int64_t t) const
{
  RawMotionDecision out;
  if (!fusion_.have_velocity || !fusion_.have_lateral) {
    return out;
  }
  if (fusion_.velocity_stamp_ns <= t && fusion_.lateral_stamp_ns <= t) {
    if (t - std::min(fusion_.velocity_stamp_ns, fusion_.lateral_stamp_ns) <= 100000000LL) {
      out.velocity = fusion_.velocity;
      out.variance << fusion_.velocity_variance, fusion_.lateral_variance;
      out.velocity_valid = true;
    }
    return out;
  }

  // Replay has advanced beyond this IMU. Resolve each axis against its
  // accepted prefix, including revisions, without changing the live cache.
  const auto x = std::max(recentAxisStamp("KISTLER_VX", t), recentAxisStamp("WHEEL_VX", t));
  const auto y = recentAxisStamp("KISTLER_VY", t);
  if (!x || !y) {
    return out;
  }
  bool have_x = false;
  bool have_y = false;
  for (auto it = decisions_.rbegin(); it != decisions_.rend(); ++it) {
    const auto& d = *it;
    if (!d.fused) {
      continue;
    }
    if (d.stamp_ns == x &&
        (d.source == "WHEEL" || (d.source == "KISTLER" && (d.fused_velocity_axes & 1)))) {
      out.velocity.x() = d.source == "WHEEL" ? d.speed_m_s : d.xy.x();
      out.variance.x() = d.variance;
      have_x = true;
    }
    if (d.stamp_ns == y && d.source == "KISTLER" && (d.fused_velocity_axes & 2)) {
      out.velocity.y() = d.xy.y();
      out.variance.y() = d.lateral_variance;
      have_y = true;
    }
    if (have_x && have_y) {
      out.velocity_valid = true;
      break;
    }
  }
  return out;
}

StateMachine::OpticalPrefix StateMachine::opticalPrefix(int64_t t) const
{
  const auto optical = recentAxisStamp("KISTLER_VX", t);
  OpticalPrefix prefix;
  if (optical > 0 && optical < t && optical > recentAxisStamp("WHEEL_VX", t)) {
    if (fusion_.have_velocity && !fusion_.velocity_from_wheel &&
        fusion_.velocity_stamp_ns == optical) {
      prefix.vx = fusion_.velocity.x();
    } else {
      const auto match = std::find_if(decisions_.rbegin(), decisions_.rend(), [&](const auto& d) {
        return d.stamp_ns == optical && d.source == "KISTLER" && (d.fused_velocity_axes & 1);
      });
      if (match != decisions_.rend()) {
        prefix.vx = match->xy.x();
      }
    }
  }
  if (prefix.vx) {
    prefix.stamp_ns = optical;
  }
  return prefix;
}

void StateMachine::retireVelocity(bool optical, bool wheel)
{
  decisions_.erase(std::remove_if(decisions_.begin(),
                                  decisions_.end(),
                                  [&](const auto& item) {
                                    return (optical && item.source == "KISTLER") ||
                                           (wheel && item.source == "WHEEL");
                                  }),
                   decisions_.end());
  if (optical) {
    retireSource("KISTLER");
    retireSource("KISTLER_VX");
    retireSource("KISTLER_VY");
    projectY(nullptr);
  }
  if (wheel) {
    retireSource("WHEEL");
    retireSource("WHEEL_VX");
  }
  if (fusion_.velocity_from_wheel ? wheel : optical) {
    projectX(nullptr);
  }
}

void StateMachine::resetObservationCache()
{
  decisions_.clear();
  fusion_ = FusionCache{};
}

/** @brief Repair health counts and fusion cache after late replay flips decisions. */
std::vector<StateMachine::WheelRevision>
StateMachine::reconcileReplay(const std::vector<ReplayDecision>& revised)
{
  // Replay decisions are authoritative: revise the existing cache/health entry,
  // rather than treating a changed result as a second sensor observation.
  std::vector<WheelRevision> wheels;
  bool velocity_touched = false;
  bool lateral_touched = false;
  bool lidar_touched = false;
  for (const auto& rev : revised) {
    auto it = std::find_if(decisions_.begin(), decisions_.end(), [&](const DecisionRecord& d) {
      return d.id == rev.id;
    });
    if (it == decisions_.end()) {
      continue;
    }
    const bool health_now = it->source == "IMU"
                                ? (rev.reason == "IN_ORDER" || rev.reason == "REPROPAGATED")
                                : rev.measurement_accepted;
    revise(it->source, it->health_accepted, health_now, rev.stamp_ns, rev.reason);
    // Activation reads the per-axis records created in complete(). Revise only
    // the axes carried by this event, before replacing its previous decision.
    if (it->source == "KISTLER") {
      if (it->use_x) {
        revise("KISTLER_VX",
               (it->fused_velocity_axes & 1) != 0,
               (rev.fused_velocity_axes & 1) != 0,
               rev.stamp_ns,
               rev.reason);
      }
      if (it->use_y) {
        revise("KISTLER_VY",
               (it->fused_velocity_axes & 2) != 0,
               (rev.fused_velocity_axes & 2) != 0,
               rev.stamp_ns,
               rev.reason);
      }
    } else if (it->source == "WHEEL") {
      revise("WHEEL_VX", it->fused, rev.measurement_accepted, rev.stamp_ns, rev.reason);
      wheels.emplace_back(rev.stamp_ns, rev.measurement_accepted);
    }
    it->health_accepted = health_now;
    it->fused = rev.measurement_accepted;
    it->fused_velocity_axes = rev.fused_velocity_axes;
    if (it->source == "LIDAR") {
      it->lidar_nis = rev.nis;
      it->lidar_covariance = rev.covariance_diagonal;
    }
    if (it->source == "KISTLER") {
      if (it->use_x && it->stamp_ns == fusion_.velocity_stamp_ns && !fusion_.velocity_from_wheel) {
        velocity_touched = true;
      }
      if (it->use_y && it->stamp_ns == fusion_.lateral_stamp_ns) {
        lateral_touched = true;
      }
      if ((rev.fused_velocity_axes & 1) && it->stamp_ns >= fusion_.velocity_stamp_ns) {
        velocity_touched = true;
      }
      if ((rev.fused_velocity_axes & 2) && it->stamp_ns >= fusion_.lateral_stamp_ns) {
        lateral_touched = true;
      }
    } else if (it->source == "WHEEL") {
      if (it->stamp_ns == fusion_.velocity_stamp_ns && fusion_.velocity_from_wheel) {
        velocity_touched = true;
      }
      if (rev.measurement_accepted && it->stamp_ns > fusion_.velocity_stamp_ns) {
        velocity_touched = true;
      }
    } else if (it->source == "LIDAR") {
      if (it->stamp_ns == fusion_.lidar_stamp_ns) {
        lidar_touched = true;
      }
      if (rev.measurement_accepted && it->stamp_ns > fusion_.lidar_stamp_ns) {
        lidar_touched = true;
      }
    }
  }
  const auto latest = [&](auto predicate) -> const DecisionRecord* {
    const DecisionRecord* best = nullptr;
    for (const auto& d : decisions_) {
      if (d.fused && predicate(d) && (!best || d.stamp_ns >= best->stamp_ns)) {
        best = &d;
      }
    }
    return best;
  };
  if (velocity_touched) {
    projectX(latest([](const auto& r) { return (r.fused_velocity_axes & 1) != 0; }));
  }
  if (lateral_touched) {
    projectY(latest([](const auto& r) { return (r.fused_velocity_axes & 2) != 0; }));
  }
  if (lidar_touched) {
    projectLidar(latest([](const auto& r) { return r.source == "LIDAR"; }));
  }
  return wheels;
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
  if (aggregate == TrackingState::TRACKING && input.use_lidar_pose && input.horizontal_limited &&
      !(input.use_gnss && acceptedFresh("GNSS", input.now_ns, kObservationDegradedAfterNs))) {
    aggregate = TrackingState::DEGRADED;
  }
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
  for (const auto& [name, events] : sources_) {
    auto& entry = out.sources[name];
    entry.events = events;
    entry.has_event_record = true;
  }
  const auto accepted_fresh = [this, &input](const char* name, int64_t max_age_ns) {
    return acceptedFresh(name, input.tracking.now_ns, max_age_ns);
  };
  out.imu_fresh = accepted_fresh("IMU", 25000000LL);
  out.lidar_fresh = input.lidar_enabled && accepted_fresh("LIDAR", 3000000000LL);
  const bool position_fresh =
      out.lidar_fresh || (input.gnss_enabled && accepted_fresh("GNSS", 3000000000LL));
  const auto now = input.tracking.now_ns;
  const auto optical_x = input.kistler_enabled ? recentAxisStamp("KISTLER_VX", now) : 0;
  const auto wheel_x = input.wheel_enabled ? recentAxisStamp("WHEEL_VX", now) : 0;
  const bool optical_y = input.kistler_enabled && recentAxisStamp("KISTLER_VY", now) != 0;
  const bool radar_y_fresh = input.radar_enabled && input.radar_y_ns > 0 &&
                             input.radar_y_ns <= now && now - input.radar_y_ns <= 120000000LL;
  out.vx_source = wheel_x > optical_x ? "Wheel" : optical_x ? "Kistler" : "none";
  out.vy_source = optical_y ? "Kistler" : radar_y_fresh ? "Radar" : "none";
  out.vy_fresh = out.vy_source != "none";
  out.sensor_message = input.simulation_clock_paused                 ? "SIM_CLOCK_PAUSED"
                       : !out.imu_fresh                              ? "IMU_UNAVAILABLE"
                       : !input.lidar_enabled && !input.gnss_enabled ? "POSITION_DISABLED"
                       : !position_fresh
                           ? (input.lidar_enabled ? "LIDAR_POSITION_STALE" : "GNSS_POSITION_STALE")
                       : out.vx_source == "none"                ? "VELOCITY_UNAVAILABLE"
                       : input.kistler_enabled && !out.vy_fresh ? "LATERAL_VELOCITY_UNAVAILABLE"
                       : out.state != TrackingState::TRACKING   ? "TRACKING_UNAVAILABLE"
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
  for (const auto& [name, packets] : receiveSnapshot()) {
    auto& entry = out.receives[name];
    entry.packets = packets;
    entry.timeout_s = timeout(name);
    const auto age =
        packets.received == 0
            ? std::numeric_limits<double>::infinity()
            : std::chrono::duration<double>(input.steady_now - packets.last_receive).count();
    entry.status = input.simulation_clock_paused ? "PAUSED"
                   : packets.received == 0       ? "NO_RX"
                   : age > entry.timeout_s       ? "STALE"
                                                 : "RX";
    entry.level = entry.status == "PAUSED" || entry.status == "NO_RX" ? 3
                  : entry.status == "STALE"                           ? 1
                                                                      : 0;
  }
  const auto receive_state = [&out](const std::string& name) {
    const auto it = out.receives.find(name);
    return it == out.receives.end() ? std::string("NO_RX") : it->second.status;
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
  out.sources["IMU_BOSCH"].status =
      source_state("IMU_BOSCH", true, input.bosch_selected, true, 25000000LL);
  out.sources["IMU_VECTORNAV"].status =
      source_state("IMU_VECTORNAV", true, input.vectornav_selected, true, 25000000LL);
  out.sources["KISTLER"].status =
      source_state("KISTLER",
                   input.kistler_enabled,
                   out.vx_source == "Kistler" || out.vy_source == "Kistler",
                   true,
                   100000000LL);
  out.sources["WHEEL"].status =
      source_state("WHEEL", input.wheel_enabled, out.vx_source == "Wheel", true, 100000000LL);
  out.sources["LIDAR"].status = source_state(
      "LIDAR", input.lidar_enabled, accepted_fresh("LIDAR", 1000000000LL), false, 1000000000LL);
  if (input.radar_enabled) {
    out.sources["RADAR"].status =
        source_state("RADAR", true, out.vy_source == "Radar", true, 250000000LL);
  }
  out.sources["GNSS"].status = source_state(
      "GNSS", input.gnss_enabled, accepted_fresh("GNSS", 3000000000LL), false, 3000000000LL);
  for (const auto& item : sources_) {
    if (!out.sources[item.first].status.empty()) {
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
    out.sources[item.first].status =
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
    out.sources["INITIALIZATION"].status = accepted ? "ACTIVE" : "REJECTED";
  }
  for (auto& [name, entry] : out.sources) {
    const auto& source_status = entry.status;
    entry.level =
        source_status == "INVALID"                                                           ? 2
        : source_status == "PAUSED" || source_status == "NO_RX"                              ? 3
        : source_status == "STALE" || source_status == "WARN" || source_status == "REJECTED" ? 1
                                                                                             : 0;
    const auto& event = entry.events;
    const bool rejected =
        entry.has_event_record && event.last_event_header_ns > 0 &&
        event.last_reason != "IN_ORDER" && event.last_reason != "REPROPAGATED" &&
        event.last_reason != "INITIALIZED" && event.last_reason != "RELOCALIZED" &&
        event.last_reason.find("ACCEPT") == std::string::npos &&
        event.last_reason != "MODE_DISABLED" && event.last_reason != "AUTO_REGION_DISABLED" &&
        event.last_reason != "KISTLER_VX_SELECTED";
    entry.ros_level =
        source_status == "OFF" || source_status == "STANDBY"                                ? 0
        : source_status == "NO_RX" || source_status == "PAUSED" || source_status == "STALE" ? 3
        : source_status == "WARN" || source_status == "INVALID" || source_status == "REJECTED" ||
                rejected
            ? 2
        : source_status == "WAIT" ? 1
                                  : 0;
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
