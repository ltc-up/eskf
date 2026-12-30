#include "eskf_localizer/kalman_filter/eskf_state.hpp"
#include "eskf_localizer/estimation/state_estimator.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>

namespace eskf_localizer {

StateEstimator::StateEstimator(const ImuInputManager::Config& imu_config,
                               const ImuNoise& noise,
                               const Eigen::Vector3d& imu_in_base,
                               const Eigen::Vector3d& gnss_in_imu,
                               const Eigen::Vector3d& optical_in_imu,
                               const Eigen::Matrix3d& R_imu_optical)
    : replay_(
          Estimate{}, ImuSample{}, noise, imu_in_base, gnss_in_imu, optical_in_imu, R_imu_optical),
      imu_input_(imu_config), imu_in_base_(imu_in_base), optical_in_imu_(optical_in_imu),
      R_imu_optical_(R_imu_optical)
{
}

namespace {
constexpr int64_t kPendingImuCatchupNs = 25000000LL;
constexpr int64_t kPendingGapRetryAdvanceNs = 25000000LL;
constexpr size_t kMaxPendingObservations = 200;
constexpr size_t kMaxPendingRetriesPerImu = 8;
constexpr auto kPendingRetryBudget = std::chrono::milliseconds(3);
} // namespace

/**
 * @brief Start the replay epoch from the latched pose and buffered IMU evidence.
 *
 * A current pose (or zero Header) starts at the newest IMU with an optional
 * velocity seed. A historical pose covered by the IMU ring replays from its own
 * Header time through the normal `submit` path; a pose older than the ring is
 * only accepted within the bounded alignment window. Anything else is rejected
 * with a concrete reason instead of being re-stamped as current.
 */
bool StateEstimator::initializeIfReady(std::string* rejection)
{
  if (rejection) {
    rejection->clear();
  }
  const auto now = SteadyClock::now();
  if (expireInitialPose(now)) {
    if (rejection) {
      *rejection = init_.report().rejection;
    }
    return false;
  }
  if (!init_.ready() || initialized() ||
      now - last_selected_imu_steady_ > std::chrono::milliseconds(100)) {
    return false;
  }
  const auto plan = init_.prepare(
      last_imu_, imu_in_base_, optical_in_imu_, R_imu_optical_, ImuInputManager::kMaximumImuGapNs);
  if (!plan.ready) {
    if (!plan.health_rejection.empty()) {
      health_.record("INITIALIZATION", false, init_.report().pose_stamp_ns, plan.health_rejection);
      if (rejection) {
        *rejection = init_.report().rejection;
      }
    }
    return false;
  }
  if (plan.timing.repropagate) {
    std::string reason;
    if (!repropagateFromPose(plan.timing, plan.estimate, plan.held, reason)) {
      init_.rejectAttempt(reason);
      health_.record("INITIALIZATION",
                     false,
                     init_.report().pose_stamp_ns,
                     "INITIALIZATION_REJECTED:" + reason);
      if (rejection) {
        *rejection = reason;
      }
      return false;
    }
  } else {
    replay_.reset(plan.estimate, plan.held);
  }
  health_.record("INITIALIZATION",
                 true,
                 plan.estimate.x.stamp_ns,
                 plan.timing.repropagate ? "REPROPAGATED" : "INITIALIZED");
  init_.finish(plan, replay_.current().x.stamp_ns);
  return true;
}

/** @brief Replay buffered IMU samples from the pose checkpoint through `submit`. */
bool StateEstimator::repropagateFromPose(const InitializationManager::InitTiming& timing,
                                         const Estimate& initial,
                                         const ImuSample& held,
                                         std::string& reason)
{
  replay_.reset(initial, held);
  for (size_t i = timing.first_replay_index; i < init_.imuHistory().size(); ++i) {
    const auto result =
        submit({init_.imuHistory()[i].stamp_ns, nextEventId(), init_.imuHistory()[i]}, "IMU");
    if (!result.accepted) {
      reason = "INITIALIZATION_IMU_HISTORY_GAP";
      replay_.reset(Estimate{}, ImuSample{});
      return false;
    }
  }
  return true;
}

StateEstimator::Submission StateEstimator::submit(const SensorEvent& event,
                                                  const std::string& source)
{
  Submission report;
  if (!initialized()) {
    return report;
  }
  const auto started = std::chrono::steady_clock::now();
  const auto result = replay_.ingest(event);
  report.max_replay_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
  if (source != "IMU" && source != "RADAR" &&
      (result.reason == "DEFERRED_IMU_GAP" || result.reason == "FORWARD_HORIZON")) {
    const bool duplicate = std::any_of(
        pending_observations_.begin(), pending_observations_.end(), [&](const auto& pending) {
          if (pending.event.stamp_ns != event.stamp_ns ||
              pending.event.data.index() != event.data.index() || pending.source != source) {
            return false;
          }
          const auto* previous = std::get_if<OpticalVelocityMeasurement>(&pending.event.data);
          const auto* incoming = std::get_if<OpticalVelocityMeasurement>(&event.data);
          return !previous || previous->sharesAxis(*incoming);
        });
    if (!duplicate) {
      pending_observations_.push_back({event, source});
      report.lidar_deferred = source == "LIDAR";
      report.deferred_reason = result.reason;
      if (pending_observations_.size() > kMaxPendingObservations) {
        auto expired = pending_observations_.front();
        pending_observations_.pop_front();
        complete(
            report, expired.event, expired.source, {false, "PENDING_CAPACITY_EXCEEDED", 0, {}});
      }
    }
    report.pending_count = pending_observations_.size();
    return report;
  }
  report.accepted = result.accepted;
  complete(report, event, source, result);
  report.pending_count = pending_observations_.size();
  return report;
}

StateEstimator::Submission StateEstimator::retryDeferredAfterImu()
{
  Submission report;
  retryPending(report);
  report.pending_count = pending_observations_.size();
  return report;
}

void StateEstimator::dispatchVelocity(const VelocitySelection& selection, VelocityReports& reports)
{
  for (const auto& event : selection.events) {
    if (const auto* optical = std::get_if<OpticalVelocityMeasurement>(&event)) {
      const auto& selected = *optical;
      // A wheel and a low-speed X fallback may be returned by one drain.
      // Its actual result is now known; do not interpret selection as fusion.
      if (velocity_input_.isLowSpeedFallback(selected) &&
          velocity_input_.wheelCovers(selected.stamp_ns)) {
        continue;
      }
      if (!selected.use_x && !selected.use_y) {
        continue;
      }
      reports.reports.push_back(submit({selected.stamp_ns, nextEventId(), selected}, "KISTLER"));
    } else if (const auto* wheel = std::get_if<WheelVelocityMeasurement>(&event)) {
      reports.reports.push_back(submit({wheel->stamp_ns, nextEventId(), *wheel}, "WHEEL"));
    }
  }
}

StateEstimator::VelocityReports StateEstimator::drainVelocity(int64_t now_ns)
{
  VelocityReports reports;
  const auto sensor_modes = modes_.get();
  const auto selected =
      velocity_input_.drain(now_ns, sensor_modes.use_kistler, sensor_modes.use_wheel_fallback);
  if (!velocity_input_.lastKistlerStamp() ||
      now_ns - velocity_input_.lastKistlerStamp() > VelocityInputManager::kWindowNs) {
    for (const auto& event : selected.events) {
      if (std::holds_alternative<WheelVelocityMeasurement>(event)) {
        health_.clearLateral();
      }
    }
  }
  dispatchVelocity(selected, reports);
  return reports;
}

StateEstimator::VelocityReports
StateEstimator::processOptical(const OpticalVelocityMeasurement& sample)
{
  if (!modes_.get().use_kistler) {
    return {};
  }
  if (replay_.current().x.stamp_ns == 0) {
    init_.recordSeedCandidate(sample);
  }
  VelocityReports reports;
  // The replay snapshot owns exact-time row arbitration: keep the requested
  // axes so a late replay can reevaluate a previously accepted wheel decision.
  const auto selected = velocity_input_.ingestOptical(sample);
  updateStationaryEvidence();
  dispatchVelocity(selected, reports);
  reports.should_drain = true;
  return reports;
}

StateEstimator::VelocityReports StateEstimator::processWheel(const WheelVelocityMeasurement& sample)
{
  if (!modes_.get().use_wheel_fallback) {
    return {};
  }
  if (replay_.current().x.stamp_ns == 0) {
    init_.recordSeedCandidate(sample);
  }
  // Query the accepted prefix even if a newer optical sample has arrived.
  // Equal headers must enter replay together so a revised gate can release X.
  const auto prefix = health_.opticalPrefix(sample.stamp_ns);
  VelocityReports reports;
  const auto selected = velocity_input_.ingestWheel(sample, prefix.vx, prefix.stamp_ns);
  reports.wheel_suppressed_by_kistler = selected.wheel_suppressed_by_kistler;
  if (reports.wheel_suppressed_by_kistler) {
    health_.record("WHEEL_VX", false, sample.stamp_ns, "KISTLER_VX_SELECTED");
    return reports;
  }
  dispatchVelocity(selected, reports);
  reports.should_drain = true;
  return reports;
}

ImuSelection StateEstimator::selectImuSource(const ImuSample& sample, bool bosch)
{
  return bosch ? imu_input_.ingestBosch(sample) : imu_input_.ingestVectorNav(sample);
}

StateEstimator::ImuStep
StateEstimator::processSelectedImu(const ImuSample& selected,
                                   std::chrono::steady_clock::time_point received)
{
  const ImuSample previous_imu = last_imu_;
  const bool previous_have_imu = have_imu_;
  const auto previous_receive = last_selected_imu_steady_;
  const bool was_initialized = replay_.current().x.stamp_ns > 0;
  if (received.time_since_epoch().count() == 0) {
    received = std::chrono::steady_clock::now();
  }
  selectImu(selected, received);
  ImuStep step;
  step.selected = selected;
  step.initialized_now = initializeIfReady();
  if (initialized() && was_initialized) {
    auto report = submit({selected.stamp_ns, nextEventId(), selected}, "IMU");
    const bool accepted = report.accepted;
    step.submissions.push_back(std::move(report));
    if (!accepted) {
      restoreSelectedImu(previous_imu, previous_have_imu);
      last_selected_imu_steady_ = previous_receive;
      return step;
    }
  }
  if (initialized()) {
    imu_input_.confirmCommitted(selected.stamp_ns);
  }
  step.processed = true;
  return step;
}

StateEstimator::RawMotionDecision StateEstimator::rawMotion(int64_t imu_stamp_ns) const
{
  RawMotionDecision output;
  const auto recent = [imu_stamp_ns](int64_t stamp) {
    return stamp > 0 && std::abs(imu_stamp_ns - stamp) <= VelocityInputManager::kWindowNs;
  };
  output.velocity_valid = fusion().have_velocity && fusion().have_lateral &&
                          recent(fusion().velocity_stamp_ns) && recent(fusion().lateral_stamp_ns);
  if (output.velocity_valid) {
    output.velocity = fusion().velocity;
    output.variance << fusion().velocity_variance, fusion().lateral_variance;
  }
  return output;
}

void StateEstimator::retryPending(Submission& report)
{
  const auto retry_begin = std::chrono::steady_clock::now();
  const int64_t initial_frontier_ns = replay_.current().x.stamp_ns;
  size_t retry_count = 0;
  for (auto it = pending_observations_.begin(); it != pending_observations_.end();) {
    const auto sensor_modes = modes_.get();
    const bool disabled = (it->source == "LIDAR" && !sensor_modes.use_lidar_pose) ||
                          (it->source == "KISTLER" && !sensor_modes.use_kistler) ||
                          (it->source == "WHEEL" && !sensor_modes.use_wheel_fallback) ||
                          (it->source == "GNSS" && sensor_modes.use_gnss == 0);
    if (disabled) {
      complete(report, it->event, it->source, {false, "MODE_DISABLED", 0, {}});
      it = pending_observations_.erase(it);
      continue;
    }
    if (it->event.stamp_ns > replay_.current().x.stamp_ns + kPendingImuCatchupNs ||
        (it->last_retry_frontier_ns > 0 &&
         initial_frontier_ns - it->last_retry_frontier_ns < kPendingGapRetryAdvanceNs)) {
      ++it;
      continue;
    }
    if (retry_count >= kMaxPendingRetriesPerImu ||
        (retry_count > 0 &&
         std::chrono::steady_clock::now() - retry_begin >= kPendingRetryBudget)) {
      break;
    }
    const auto started = std::chrono::steady_clock::now();
    const auto result = replay_.ingest(it->event);
    ++retry_count;
    report.max_replay_ms = std::max(
        report.max_replay_ms,
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started)
            .count());
    if (result.reason == "DEFERRED_IMU_GAP" || result.reason == "FORWARD_HORIZON") {
      it->last_retry_frontier_ns = replay_.current().x.stamp_ns;
      ++it;
      continue;
    }
    complete(report, it->event, it->source, result);
    it = pending_observations_.erase(it);
  }
}

bool StateEstimator::setModes(const SensorModes& modes, std::string& reason)
{
  const auto old = modes_.get();
  if (!modes_.set(modes, reason)) {
    return false;
  }
  const bool optical = old.use_kistler != modes.use_kistler;
  const bool wheel = old.use_wheel_fallback != modes.use_wheel_fallback;
  if (!optical && !wheel) {
    return true;
  }

  // Keep the posterior and physical replay events. Retire only live eligibility
  // and decision records that could resurrect it on a later replay revision.
  const auto retired = [&](const auto& item) {
    return (optical && item.source == "KISTLER") || (wheel && item.source == "WHEEL");
  };
  health_.retireVelocity(optical, wheel);
  pending_observations_.erase(
      std::remove_if(pending_observations_.begin(), pending_observations_.end(), retired),
      pending_observations_.end());
  velocity_input_.reset();
  clearStationaryEvidence();
  if (optical) {
    init_.clearOpticalHistory();
  }
  if (wheel) {
    init_.clearWheelHistory();
  }
  return true;
}

void StateEstimator::resetFusionCache()
{
  // Replay revisions must never resurrect a velocity or LiDAR decision from
  // the preceding epoch, even if all new measurements have been rejected.
  health_.resetObservationCache();
  clearStationaryEvidence();
}

void StateEstimator::complete(Submission& report,
                              const SensorEvent& event,
                              const std::string& source,
                              const ReplayResult& result)
{
  if (!result.revised_decisions.empty()) {
    for (const auto& [stamp, accepted] : health_.reconcileReplay(result.revised_decisions)) {
      velocity_input_.reviseWheelX(stamp, accepted);
    }
  }
  CompletedEvent completed{event, source, result, replay_.current(), replay_.currentImu()};
  completed.fused = health_.recordReplay(event, source, result);
  completed.publish_estimate = result.accepted && have_imu_;
  completed.imu_gap = source == "IMU" && !result.accepted && result.reason == "DEFERRED_IMU_GAP";
  if (completed.fused && source == "KISTLER" && (result.update.fused_velocity_axes & 1)) {
    velocity_input_.confirmOpticalX(std::get<OpticalVelocityMeasurement>(event.data));
  } else if (completed.fused && source == "WHEEL") {
    velocity_input_.confirmWheelX(event.stamp_ns);
  }
  completed.fused_velocity = completed.fused && (source == "KISTLER" || source == "WHEEL");
  if (completed.fused_velocity) {
    updateStationaryEvidence();
  }
  report.completed.push_back(std::move(completed));
}

void StateEstimator::selectImu(const ImuSample& sample,
                               std::chrono::steady_clock::time_point received)
{
  last_imu_ = sample;
  have_imu_ = true;
  last_selected_imu_steady_ = received;
  updateStationaryEvidence();
  init_.setImu(sample);
  if (replay_.current().x.stamp_ns == 0) {
    init_.recordImuHistory(sample);
  }
}

void StateEstimator::restoreSelectedImu(const ImuSample& sample, bool had_imu)
{
  last_imu_ = sample;
  have_imu_ = had_imu;
}

void StateEstimator::clearStationaryEvidence()
{
  init_.clearStationaryEvidence();
}

void StateEstimator::updateStationaryEvidence()
{
  init_.updateStationaryEvidence(last_imu_, have_imu_, fusion());
}

void StateEstimator::observeGlobalInitScan(int64_t stamp_ns,
                                           const Eigen::Vector3d& position,
                                           const Eigen::Matrix3d& rotation)
{
  init_.observeGlobalInitScan(stamp_ns, position, rotation);
}

bool StateEstimator::expireInitialPose(SteadyClock::time_point now, bool rewind)
{
  if (initialized()) {
    return false;
  }
  const bool expired = init_.expirePose(now, rewind);
  if (expired) {
    health_.record("INITIALIZATION", false, init_.report().pose_stamp_ns, init_.report().rejection);
  }
  if (rewind) {
    init_.resetEpoch();
    imu_input_.resetEpoch();
    velocity_input_.reset();
    resetFusionCache();
    have_imu_ = false;
    last_imu_ = {};
    last_selected_imu_steady_ = {};
  }
  return expired;
}

bool StateEstimator::acceptInitialPose(const Eigen::Vector3d& p_base,
                                       const Eigen::Matrix3d& R,
                                       int64_t pose_stamp_ns,
                                       SteadyClock::time_point received)
{
  if (initialized() || !init_.acceptPose(p_base, R, pose_stamp_ns, received, have_imu_)) {
    return false;
  }
  replay_.reset(Estimate{}, ImuSample{});
  pending_observations_.clear();
  return true;
}

bool StateEstimator::relocalize(const RelocalizationRequest& request, std::string& reason)
{
  if (!initialized()) {
    reason = "FILTER_NOT_INITIALIZED";
    return false;
  }
  const auto estimate = init_.prepareRelocalization(
      request, last_imu_, have_imu_, last_selected_imu_steady_, fusion(), imu_in_base_, reason);
  if (!estimate) {
    return false;
  }
  replay_.reset(*estimate, last_imu_);
  imu_input_.confirmCommitted(last_imu_.stamp_ns);
  init_.commitRelocalization(request.pose_stamp_ns);
  pending_observations_.clear();
  velocity_input_.reset();
  resetFusionCache();
  init_.clearHistory();
  health_.resetFreshness();
  health_.record("INITIALIZATION", true, estimate->x.stamp_ns, "RELOCALIZED");
  reason = "RELOCALIZED";
  return true;
}

bool StateEstimator::gnssEnabled(double planner_traj, double planner_s) const
{
  const auto sensor_modes = modes_.get();
  return sensor_modes.use_gnss == 1 ||
         (sensor_modes.use_gnss == 2 && modes_.gnssEnabled(planner_traj, planner_s, true));
}

StateMachine::TrackingInputs StateEstimator::trackingInputs(int64_t now_ns,
                                                            bool active,
                                                            int64_t active_elapsed_ns,
                                                            double planner_traj,
                                                            double planner_s) const
{
  const auto sensor_modes = modes_.get();
  return {now_ns,
          initialized(),
          sensor_modes.use_lidar_pose,
          gnssEnabled(planner_traj, planner_s),
          active,
          active_elapsed_ns,
          replay_.currentImu().stamp_ns,
          imu_input_.bothUnavailable(now_ns),
          init_.poseReady() && !initialized(),
          replay_.horizontalLimited()};
}

int64_t StateEstimator::recoveryPositionStamp(int64_t t, int64_t after) const
{
  if (after <= 0 || !initialized() || bridgeLost() || imuDisagreement()) {
    return 0;
  }
  const auto sensor_modes = modes_.get();
  const auto accepted = [&](const char* source) {
    const auto stamp = health_.lastAccepted(source);
    return stamp > after && stamp <= t && t - stamp <= 100000000LL ? stamp : int64_t{0};
  };
  const auto lidar = sensor_modes.use_lidar_pose && replay_.mapHealth().horizontalObserved()
                         ? accepted("LIDAR")
                         : int64_t{0};
  const auto gnss = sensor_modes.use_gnss ? accepted("GNSS") : int64_t{0};
  const auto stamp = std::max(lidar, gnss);
  if (!stamp) {
    return 0;
  }
  const auto& e = replay_.current();
  if (!validNominal(e.x) || !validCovariance(e.P) || e.P.topLeftCorner<2, 2>().trace() > .5) {
    return 0;
  }
  return stamp;
}

TrackingState StateEstimator::trackingState(int64_t now_ns,
                                            bool active,
                                            int64_t active_elapsed_ns,
                                            double planner_traj,
                                            double planner_s) const
{
  return health_.trackingState(
      trackingInputs(now_ns, active, active_elapsed_ns, planner_traj, planner_s));
}

StateMachine::StatusSnapshot
StateEstimator::status(int64_t now_ns,
                       std::chrono::steady_clock::time_point steady_now,
                       bool active,
                       int64_t active_elapsed_ns,
                       bool sim_paused,
                       double planner_traj,
                       double planner_s,
                       bool activation_requested,
                       const std::string& activation_wait_reason) const
{
  const auto sensor_modes = modes_.get();
  const bool gnss_enabled = gnssEnabled(planner_traj, planner_s);
  StateMachine::StatusInputs input;
  input.tracking = trackingInputs(now_ns, active, active_elapsed_ns, planner_traj, planner_s);
  input.steady_now = steady_now;
  input.simulation_clock_paused = sim_paused;
  input.publication_active = active;
  input.activation_requested = activation_requested;
  input.activation_wait_reason = activation_wait_reason;
  input.kistler_enabled = sensor_modes.use_kistler;
  input.radar_enabled = radar_enabled_;
  if (radar_enabled_ && replay_.ownershipState().radarOwnsVy(now_ns)) {
    input.radar_y_ns = replay_.radarStamps().second;
  }
  input.wheel_enabled = sensor_modes.use_wheel_fallback;
  input.gnss_enabled = gnss_enabled;
  input.lidar_enabled = sensor_modes.use_lidar_pose;
  input.bosch_selected = imu_input_.source() == ImuSource::BOSCH;
  input.vectornav_selected = imu_input_.source() == ImuSource::VECTORNAV;
  input.vectornav_calibration_pairs = imu_input_.calibrationPairs();
  return health_.status(input);
}

StateMachine::ActivationDecision
StateEstimator::activationDecision(int64_t now_ns,
                                   std::chrono::steady_clock::time_point steady_now,
                                   bool active,
                                   int64_t active_elapsed_ns,
                                   bool sim_paused,
                                   double planner_traj,
                                   double planner_s) const
{
  const auto sensor_modes = modes_.get();
  const auto state = trackingState(now_ns, active, active_elapsed_ns, planner_traj, planner_s);
  const auto estimate = replay_.current();
  const bool time_fresh =
      estimate.x.stamp_ns > 0 && std::abs(now_ns - estimate.x.stamp_ns) <= 100000000LL;
  const bool filter_finite = time_fresh && validNominal(estimate.x) && estimate.P.allFinite() &&
                             estimate.P.diagonal().minCoeff() >= 0.0;
  return health_.activation(
      {state,
       now_ns,
       initialized(),
       have_imu_,
       last_imu_.stamp_ns > 0 && last_imu_.omega.allFinite() && last_imu_.force.allFinite(),
       last_imu_.stamp_ns,
       last_selected_imu_steady_,
       sim_paused,
       sensor_modes.use_kistler,
       sensor_modes.use_wheel_fallback,
       filter_finite},
      steady_now);
}

std::string StateEstimator::gnssRejection(const GnssMeasurement& sample,
                                          double planner_traj,
                                          double planner_s) const
{
  if (modes_.get().use_gnss == 0) {
    return "MODE_DISABLED";
  }
  if (!sample.fix_valid) {
    return "FIX_OR_FIELDS_INVALID";
  }
  if (!modes_.gnssEnabled(planner_traj, planner_s, true)) {
    return "AUTO_REGION_DISABLED";
  }
  if (!initialized()) {
    return "FILTER_NOT_INITIALIZED";
  }
  return {};
}

} // namespace eskf_localizer
