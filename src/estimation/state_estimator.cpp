#include "eskf_localizer/kalman_filter/nominal_validity.hpp"
#include "eskf_localizer/kalman_filter/covariance.hpp"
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
constexpr int64_t kInitializationHistoryNs = 6000000000LL;
constexpr size_t kMaxInitializationImuHistory = 4096;
constexpr int64_t kSeedImuMaxAgeNs = 50000000LL;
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
      *rejection = init_report_.rejection;
    }
    return false;
  }
  if (!init_.ready() || initialized() ||
      now - last_selected_imu_steady_ > std::chrono::milliseconds(100)) {
    return false;
  }
  const auto timing = init_.resolveTiming(imu_history_);
  // A scheduling lead of at most one bridgeable IMU gap is recoverable.
  // Keep the original 5 ms alignment decision and wait for another Header.
  if (timing.pose_age_ns < -InitializationManager::kCurrentPoseToleranceNs &&
      timing.pose_age_ns >= -ImuInputManager::kMaximumImuGapNs) {
    return false;
  }
  if (!timing.decided) {
    return false;
  }

  init_report_ = InitializationReport{};
  init_report_.serial = ++init_serial_;
  init_report_.pose_stamp_ns = init_.poseStamp();
  init_report_.pose_age_ns = timing.pose_age_ns;

  if (timing.reject) {
    init_report_.rejection = timing.reason;
    health_.record(
        "INITIALIZATION", false, init_.poseStamp(), "INITIALIZATION_REJECTED:" + timing.reason);
    init_.clearPose();
    if (rejection) {
      *rejection = timing.reason;
    }
    return false;
  }

  // A historical replay must know the speed at the pose time; a zero seed in
  // high-speed motion would make the first observations fail their gates.
  const int64_t seed_target_ns = timing.repropagate ? init_.poseStamp() : timing.state_stamp_ns;
  const VelocitySeed seed = velocitySeedAt(seed_target_ns);
  if (timing.repropagate && !seed.valid) {
    init_report_.rejection = "INITIALIZATION_VELOCITY_SEED_MISSING";
    health_.record("INITIALIZATION",
                   false,
                   init_.poseStamp(),
                   "INITIALIZATION_REJECTED:VELOCITY_SEED_MISSING");
    init_.clearPose();
    if (rejection) {
      *rejection = init_report_.rejection;
    }
    return false;
  }

  const Eigen::Vector3d v_map = seed.valid ? seed.v_map : Eigen::Vector3d::Zero();
  Eigen::Vector3d position_offset = Eigen::Vector3d::Zero();
  if (timing.aligned) {
    const double age_s = static_cast<double>(timing.pose_age_ns) * 1e-9;
    position_offset = v_map * age_s;
  }
  Estimate initial = init_.initial(imu_in_base_, timing.state_stamp_ns, v_map, position_offset);
  if (!validNominal(initial.x)) {
    init_report_.rejection = "INVALID_INITIAL_STATE";
    health_.record("INITIALIZATION", false, init_.poseStamp(), init_report_.rejection);
    init_.clearPose();
    if (rejection) {
      *rejection = init_report_.rejection;
    }
    return false;
  }
  if (timing.aligned) {
    const double age_s = static_cast<double>(timing.pose_age_ns) * 1e-9;
    const double sigma_m = 2.0 * age_s;
    initial.P.block<3, 3>(0, 0).diagonal().array() += sigma_m * sigma_m;
  }

  if (timing.repropagate) {
    ImuSample held = imu_history_[timing.first_replay_index - 1];
    std::string reason;
    if (!repropagateFromPose(timing, initial, held, reason)) {
      init_report_.rejection = reason;
      health_.record(
          "INITIALIZATION", false, init_.poseStamp(), "INITIALIZATION_REJECTED:" + reason);
      init_.clearPose();
      if (rejection) {
        *rejection = reason;
      }
      return false;
    }
  } else {
    ImuSample held = last_imu_;
    held.stamp_ns = initial.x.stamp_ns;
    replay_.reset(initial, held);
  }

  health_.record("INITIALIZATION",
                 true,
                 initial.x.stamp_ns,
                 timing.repropagate ? "REPROPAGATED" : "INITIALIZED");
  init_report_.accepted = true;
  init_report_.state_stamp_ns = replay_.current().x.stamp_ns;
  init_report_.repropagated = timing.repropagate;
  init_report_.aligned = timing.aligned;
  init_report_.seed_source = seed.valid ? seed.source : "none";
  init_report_.seed_vx = seed.vx;
  clearInitializationHistory();
  return true;
}

/** @brief Replay buffered IMU samples from the pose checkpoint through `submit`. */
bool StateEstimator::repropagateFromPose(const InitializationManager::InitTiming& timing,
                                         const Estimate& initial,
                                         const ImuSample& held,
                                         std::string& reason)
{
  replay_.reset(initial, held);
  for (size_t i = timing.first_replay_index; i < imu_history_.size(); ++i) {
    const auto result = submit({imu_history_[i].stamp_ns, nextEventId(), imu_history_[i]}, "IMU");
    if (!result.accepted) {
      reason = "INITIALIZATION_IMU_HISTORY_GAP";
      replay_.reset(Estimate{}, ImuSample{});
      return false;
    }
  }
  return true;
}

/** @brief Nearest valid IMU sample for a seed time, within 50 ms. */
const ImuSample* StateEstimator::imuNear(int64_t target_ns) const
{
  const ImuSample* best = have_imu_ ? &last_imu_ : nullptr;
  int64_t best_dt =
      best ? std::abs(best->stamp_ns - target_ns) : std::numeric_limits<int64_t>::max();
  for (const auto& sample : imu_history_) {
    const int64_t dt = std::abs(sample.stamp_ns - target_ns);
    if (dt < best_dt) {
      best = &sample;
      best_dt = dt;
    }
  }
  return best_dt <= kSeedImuMaxAgeNs ? best : nullptr;
}

/**
 * @brief Select a planar velocity seed at the initialization time.
 *
 * The nearest adapter-valid Kistler sample is preferred, with Wheel as the
 * fallback. Seeds use the same lever-arm physics and observation variance as
 * the running filter; no synthetic lateral velocity is introduced.
 */
StateEstimator::VelocitySeed StateEstimator::velocitySeedAt(int64_t target_ns) const
{
  const OpticalVelocityMeasurement* optical = nullptr;
  int64_t optical_dt = std::numeric_limits<int64_t>::max();
  for (const auto& sample : optical_history_) {
    if (!sample.use_x) {
      continue;
    }
    const int64_t dt = std::abs(sample.stamp_ns - target_ns);
    if (dt < optical_dt) {
      optical = &sample;
      optical_dt = dt;
    }
  }
  const WheelVelocityMeasurement* wheel = nullptr;
  int64_t wheel_dt = std::numeric_limits<int64_t>::max();
  for (const auto& sample : wheel_history_) {
    const int64_t dt = std::abs(sample.stamp_ns - target_ns);
    if (dt < wheel_dt) {
      wheel = &sample;
      wheel_dt = dt;
    }
  }
  const bool use_optical = optical && optical_dt <= InitializationManager::kVelocitySeedWindowNs;
  const bool use_wheel = wheel && wheel_dt <= InitializationManager::kVelocitySeedWindowNs;
  if (!use_optical && !use_wheel) {
    return {};
  }

  const ImuSample* imu = imuNear(target_ns);
  if (!imu) {
    return {};
  }

  const Eigen::Vector3d omega = imu->omega;
  VelocitySeed seed;
  // Kistler is the primary vx source; Wheel only seeds when no usable Kistler
  // sample covers the window, matching the running Fx arbitration.
  if (use_optical) {
    const Eigen::Vector3d v_body =
        R_imu_optical_ * Eigen::Vector3d(optical->xy.x(), optical->xy.y(), 0.0) -
        omega.cross(optical_in_imu_);
    seed.v_map = init_.rotation() * v_body;
    seed.variance = optical->variance;
    seed.stamp_ns = optical->stamp_ns;
    seed.source = "kistler";
    seed.vx = optical->xy.x();
  } else {
    const Eigen::Vector3d v_body =
        Eigen::Vector3d(wheel->speed_m_s, 0.0, 0.0) + omega.cross(imu_in_base_);
    seed.v_map = init_.rotation() * v_body;
    seed.variance = wheel->variance + 0.25;
    seed.stamp_ns = wheel->stamp_ns;
    seed.source = "wheel";
    seed.vx = wheel->speed_m_s;
  }
  seed.valid = true;
  return seed;
}

/** @brief Retain adapter-valid Kistler samples for later seed selection. */
void StateEstimator::recordSeedCandidate(const OpticalVelocityMeasurement& sample)
{
  if (!sample.status_good || !sample.xy.allFinite() || sample.stamp_ns <= 0 || !sample.use_x) {
    return;
  }
  if (!optical_history_.empty() && sample.stamp_ns < optical_history_.back().stamp_ns) {
    return;
  }
  optical_history_.push_back(sample);
  const int64_t cutoff = sample.stamp_ns - kInitializationHistoryNs;
  while (!optical_history_.empty() && optical_history_.front().stamp_ns < cutoff) {
    optical_history_.pop_front();
  }
}

/** @brief Retain valid Wheel samples for later seed selection. */
void StateEstimator::recordSeedCandidate(const WheelVelocityMeasurement& sample)
{
  if (!sample.valid || !std::isfinite(sample.speed_m_s) || sample.stamp_ns <= 0) {
    return;
  }
  if (!wheel_history_.empty() && sample.stamp_ns < wheel_history_.back().stamp_ns) {
    return;
  }
  wheel_history_.push_back(sample);
  const int64_t cutoff = sample.stamp_ns - kInitializationHistoryNs;
  while (!wheel_history_.empty() && wheel_history_.front().stamp_ns < cutoff) {
    wheel_history_.pop_front();
  }
}

/** @brief Release pre-initialization history once an epoch exists. */
void StateEstimator::clearInitializationHistory()
{
  imu_history_.clear();
  optical_history_.clear();
  wheel_history_.clear();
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
        complete(report,
                 expired.event,
                 expired.source,
                 {false, "PENDING_CAPACITY_EXCEEDED", 0, {}});
      }
    }
    report.pending_count = pending_observations_.size();
    return report;
  }
  report.accepted = result.accepted;
  complete(report,
           event,
           source,
           result);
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
  const auto modes = modes_.get();
  const auto selected = velocity_input_.drain(now_ns, modes.use_kistler, modes.use_wheel_fallback);
  if (!velocity_input_.lastKistlerStamp() ||
      now_ns - velocity_input_.lastKistlerStamp() > VelocityInputManager::kWindowNs) {
    for (const auto& event : selected.events) {
      if (std::holds_alternative<WheelVelocityMeasurement>(event)) {
        clearLateral();
      }
    }
  }
  dispatchVelocity(selected, reports);
  return reports;
}

StateEstimator::VelocityReports
StateEstimator::processOptical(const OpticalVelocityMeasurement& sample)
{
  if (!modes_.get().use_kistler) return {};
  if (replay_.current().x.stamp_ns == 0) {
    recordSeedCandidate(sample);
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

StateEstimator::VelocityReports StateEstimator::processWheel(const WheelVelocityMeasurement& sample,
                                                             bool native_wheel)
{
  if (!modes_.get().use_wheel_fallback) return {};
  if (replay_.current().x.stamp_ns == 0) {
    recordSeedCandidate(sample);
  }
  // Query the accepted prefix even if a newer optical sample has arrived.
  // Equal headers must enter replay together so a revised gate can release X.
  const auto t = sample.stamp_ns;
  const auto optical = health_.recentAxisStamp("KISTLER_VX", t);
  std::optional<double> prior_vx;
  if (optical > 0 && optical < t && optical > health_.recentAxisStamp("WHEEL_VX", t)) {
    if (fusion_.have_velocity && !fusion_.velocity_from_wheel &&
        fusion_.velocity_stamp_ns == optical) {
      prior_vx = fusion_.velocity.x();
    } else {
      const auto match = std::find_if(decisions_.rbegin(), decisions_.rend(), [&](const auto& d) {
        return d.stamp_ns == optical && d.source == "KISTLER" && (d.fused_velocity_axes & 1);
      });
      if (match != decisions_.rend()) prior_vx = match->xy.x();
    }
  }
  VelocityReports reports;
  const auto selected = velocity_input_.ingestWheel(sample, prior_vx);
  reports.wheel_suppressed_by_kistler = selected.wheel_suppressed_by_kistler;
  if (reports.wheel_suppressed_by_kistler) {
    if (native_wheel) {
      health_.record("WHEEL_VX", false, sample.stamp_ns, "KISTLER_VX_SELECTED");
    }
    return reports;
  }
  dispatchVelocity(selected, reports);
  reports.should_drain = true;
  return reports;
}

void StateEstimator::observeLegacyWheelRaw(uint64_t source_stamp_ns,
                                           double left_rad_s,
                                           std::chrono::steady_clock::time_point received)
{
  if (source_stamp_ns <= latest_legacy_raw_wheel_ns_) {
    return;
  }
  latest_legacy_raw_wheel_ns_ = source_stamp_ns;
  last_legacy_raw_wheel_steady_ = received;
  legacy_raw_wheel_valid_ = std::isfinite(left_rad_s) && left_rad_s >= 0.0 && left_rad_s <= 409.5;
  if (!legacy_raw_wheel_valid_ && fusion_.velocity_from_wheel) {
    invalidateWheelVelocity();
    clearStationaryEvidence();
  }
}

StateEstimator::VelocityReports
StateEstimator::processLegacyWheel(const WheelVelocityMeasurement& sample,
                                   bool frame_valid,
                                   std::chrono::steady_clock::time_point received)
{
  constexpr int64_t kToleranceNs = 250000000LL;
  constexpr int64_t kRawFreshNs = 100000000LL;
  VelocityReports empty;
  const auto reject = [this, &sample](const char* reason) {
    health_.record("WHEEL", false, sample.stamp_ns, reason);
  };
  if (!frame_valid) {
    reject("LEGACY_FRAME_INVALID");
    return empty;
  }
  if (!sample.valid) {
    reject("LEGACY_FIELDS_INVALID");
    return empty;
  }
  if (sample.stamp_ns <= last_legacy_wheel_output_ns_) {
    reject("LEGACY_OUTPUT_DUPLICATE");
    return empty;
  }
  if (latest_legacy_raw_wheel_ns_ == 0 || !legacy_raw_wheel_valid_ ||
      last_legacy_raw_wheel_steady_.time_since_epoch().count() == 0 ||
      received - last_legacy_raw_wheel_steady_ > std::chrono::nanoseconds(kRawFreshNs)) {
    reject("LEGACY_RAW_SOURCE_UNSEEN");
    return empty;
  }
  if (latest_legacy_raw_wheel_ns_ <= last_legacy_fused_raw_wheel_ns_) {
    reject("LEGACY_RAW_SAMPLE_DUPLICATE");
    return empty;
  }
  const int64_t raw_delta_ns = static_cast<int64_t>(latest_legacy_raw_wheel_ns_) - sample.stamp_ns;
  if (std::abs(raw_delta_ns) > kToleranceNs) {
    reject("LEGACY_CLOCK_OR_SOURCE_SKEW");
    return empty;
  }
  // Keep a validated Wheel sample available for the initial velocity seed.
  // The legacy publisher already provides the production-converted base_link vx;
  // waiting for an initialized filter before recording it makes Wheel-only
  // initialization impossible when Kistler is temporarily unavailable.
  if (!initialized()) {
    recordSeedCandidate(sample);
  }
  if (!initialized()) {
    return empty;
  }
  if (std::abs(sample.stamp_ns - replay_.current().x.stamp_ns) > kToleranceNs) {
    reject("LEGACY_FILTER_TIME_SKEW");
    return empty;
  }
  last_legacy_wheel_output_ns_ = sample.stamp_ns;
  last_legacy_fused_raw_wheel_ns_ = latest_legacy_raw_wheel_ns_;
  auto timed = sample;
  timed.received = received;
  auto reports = processWheel(timed, false);
  if (reports.wheel_suppressed_by_kistler) {
    reject("KISTLER_VX_SELECTED");
  }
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
  output.velocity_valid = fusion_.have_velocity && fusion_.have_lateral &&
                          recent(fusion_.velocity_stamp_ns) && recent(fusion_.lateral_stamp_ns);
  if (output.velocity_valid) {
    output.velocity = fusion_.velocity;
    output.variance << fusion_.velocity_variance, fusion_.lateral_variance;
  }
  return output;
}

void StateEstimator::retryPending(Submission& report)
{
  const auto retry_begin = std::chrono::steady_clock::now();
  const int64_t initial_frontier_ns = replay_.current().x.stamp_ns;
  size_t retry_count = 0;
  for (auto it = pending_observations_.begin(); it != pending_observations_.end();) {
    const auto modes = modes_.get();
    const bool disabled = (it->source == "LIDAR" && !modes.use_lidar_pose) ||
                          (it->source == "KISTLER" && !modes.use_kistler) ||
                          (it->source == "WHEEL" && !modes.use_wheel_fallback) ||
                          (it->source == "GNSS" && modes.use_gnss == 0);
    if (disabled) {
      complete(report,
               it->event,
               it->source,
               {false, "MODE_DISABLED", 0, {}});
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
    complete(report,
             it->event,
             it->source,
             result);
    it = pending_observations_.erase(it);
  }
}

bool StateEstimator::setModes(const SensorModes& modes, std::string& reason)
{
  const auto old = modes_.get();
  if (!modes_.set(modes, reason)) return false;
  const bool optical = old.use_kistler != modes.use_kistler;
  const bool wheel = old.use_wheel_fallback != modes.use_wheel_fallback;
  if (!optical && !wheel) return true;

  // Keep the posterior and physical replay events. Retire only live eligibility
  // and decision records that could resurrect it on a later replay revision.
  const auto retired = [&](const auto& item) {
    return (optical && item.source == "KISTLER") || (wheel && item.source == "WHEEL");
  };
  decisions_.erase(std::remove_if(decisions_.begin(), decisions_.end(), retired), decisions_.end());
  pending_observations_.erase(
      std::remove_if(pending_observations_.begin(), pending_observations_.end(), retired),
      pending_observations_.end());
  velocity_input_.reset();
  clearStationaryEvidence();
  if (optical) {
    optical_history_.clear();
    health_.retireSource("KISTLER");
    health_.retireSource("KISTLER_VX");
    health_.retireSource("KISTLER_VY");
    fusion_.have_lateral = false;
    fusion_.lateral_stamp_ns = 0;
  }
  if (wheel) {
    wheel_history_.clear();
    legacy_raw_wheel_valid_ = false;
    health_.retireSource("WHEEL");
    health_.retireSource("WHEEL_VX");
  }
  if (fusion_.velocity_from_wheel ? wheel : optical) {
    fusion_.have_velocity = false;
    fusion_.velocity_stamp_ns = 0;
  }
  return true;
}

void StateEstimator::resetFusionCache()
{
  // Replay revisions must never resurrect a velocity or LiDAR decision from
  // the preceding epoch, even if all new measurements have been rejected.
  decisions_.clear();
  clearStationaryEvidence();
  latest_legacy_raw_wheel_ns_ = 0;
  last_legacy_fused_raw_wheel_ns_ = 0;
  last_legacy_wheel_output_ns_ = 0;
  last_legacy_raw_wheel_steady_ = {};
  legacy_raw_wheel_valid_ = false;
  fusion_ = FusionCache{};
}

void StateEstimator::invalidateWheelVelocity()
{
  if (fusion_.velocity_from_wheel) {
    fusion_.have_velocity = false;
  }
}

/** @brief Repair health counts and fusion cache after late replay flips decisions. */
void StateEstimator::reconcileRevisions(const std::vector<ReplayDecision>& revised)
{
  // Replay decisions are authoritative: revise the existing cache/health entry,
  // rather than treating a changed result as a second sensor observation.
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
    health_.revise(it->source, it->health_accepted, health_now, rev.stamp_ns, rev.reason);
    // Activation reads the per-axis records created in complete(). Revise only
    // the axes carried by this event, before replacing its previous decision.
    if (it->source == "KISTLER") {
      if (it->use_x) {
        health_.revise("KISTLER_VX", (it->fused_velocity_axes & 1) != 0,
                       (rev.fused_velocity_axes & 1) != 0, rev.stamp_ns, rev.reason);
      }
      if (it->use_y) {
        health_.revise("KISTLER_VY", (it->fused_velocity_axes & 2) != 0,
                       (rev.fused_velocity_axes & 2) != 0, rev.stamp_ns, rev.reason);
      }
    } else if (it->source == "WHEEL") {
      health_.revise("WHEEL_VX", it->fused, rev.measurement_accepted, rev.stamp_ns, rev.reason);
      velocity_input_.reviseWheelX(rev.stamp_ns,rev.measurement_accepted);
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
    const auto* d = latest([](const DecisionRecord& r) {
      return (r.fused_velocity_axes & 1) != 0;
    });
    if (d) {
      fusion_.velocity.x() = d->source == "KISTLER" ? d->xy.x() : d->speed_m_s;
      fusion_.velocity_stamp_ns = d->stamp_ns;
      fusion_.velocity_receive = d->received;
      fusion_.velocity_from_wheel = d->source == "WHEEL";
      fusion_.velocity_variance = d->variance;
      fusion_.have_velocity = true;
    } else {
      fusion_.have_velocity = false;
      fusion_.velocity_stamp_ns = 0;
    }
  }
  if (lateral_touched) {
    const auto* d =
        latest([](const DecisionRecord& r) { return (r.fused_velocity_axes & 2) != 0; });
    if (d) {
      fusion_.velocity.y() = d->xy.y();
      fusion_.lateral_stamp_ns = d->stamp_ns;
      fusion_.lateral_variance = d->lateral_variance;
      fusion_.have_lateral = true;
    } else {
      fusion_.have_lateral = false;
      fusion_.lateral_stamp_ns = 0;
    }
  }
  if (lidar_touched) {
    const auto* d = latest([](const DecisionRecord& r) { return r.source == "LIDAR"; });
    if (d) {
      fusion_.lidar_stamp_ns = d->stamp_ns;
      fusion_.lidar_nis = d->lidar_nis;
      fusion_.lidar_covariance = d->lidar_covariance;
    } else {
      fusion_.lidar_stamp_ns = 0;
      fusion_.lidar_nis = std::numeric_limits<double>::quiet_NaN();
      fusion_.lidar_covariance.setConstant(std::numeric_limits<double>::quiet_NaN());
    }
  }
}

void StateEstimator::complete(Submission& report,
                              const SensorEvent& event,
                              const std::string& source,
                              const ReplayResult& result)
{
  if (!result.revised_decisions.empty()) {
    reconcileRevisions(result.revised_decisions);
  }
  CompletedEvent completed{event, source, result, replay_.current(), replay_.currentImu()};
  completed.fused = result.accepted && result.update.accepted;
  completed.publish_estimate = result.accepted && have_imu_;
  completed.imu_gap = source == "IMU" && !result.accepted && result.reason == "DEFERRED_IMU_GAP";
  health_.record(source,
                 result.accepted && (result.reason == "IN_ORDER" ||
                                     result.reason == "REPROPAGATED" || completed.fused),
                 event.stamp_ns,
                 result.reason);
  if (source == "KISTLER") {
    const auto& measurement = std::get<OpticalVelocityMeasurement>(event.data);
    if (measurement.use_x) {
      health_.record("KISTLER_VX", (result.update.fused_velocity_axes & 1) != 0, event.stamp_ns, result.reason);
    }
    if (measurement.use_y) {
      health_.record("KISTLER_VY", (result.update.fused_velocity_axes & 2) != 0, event.stamp_ns, result.reason);
    }
  } else if (source == "WHEEL") {
    health_.record("WHEEL_VX", completed.fused, event.stamp_ns, result.reason);
  }
  if (completed.fused && source == "KISTLER") {
    const auto& measurement = std::get<OpticalVelocityMeasurement>(event.data);
    if (result.update.fused_velocity_axes & 1) velocity_input_.confirmOpticalX(measurement);
    if ((result.update.fused_velocity_axes & 1) && event.stamp_ns >= fusion_.velocity_stamp_ns) {
      fusion_.velocity.x() = measurement.xy.x();
      fusion_.velocity_stamp_ns = event.stamp_ns;
      fusion_.velocity_receive = measurement.received;
      fusion_.velocity_from_wheel = false;
      fusion_.velocity_variance = measurement.axisVariance(0);
      fusion_.have_velocity = true;
    }
    if ((result.update.fused_velocity_axes & 2) && event.stamp_ns >= fusion_.lateral_stamp_ns) {
      fusion_.velocity.y() = measurement.xy.y();
      fusion_.lateral_stamp_ns = event.stamp_ns;
      fusion_.lateral_variance = measurement.axisVariance(1);
      fusion_.have_lateral = true;
    }
  } else if (completed.fused && source == "WHEEL") {
    const auto& measurement = std::get<WheelVelocityMeasurement>(event.data);
    velocity_input_.confirmWheelX(event.stamp_ns);
    if (event.stamp_ns >= fusion_.velocity_stamp_ns) {
      fusion_.velocity.x() = measurement.speed_m_s;
      fusion_.velocity_stamp_ns = event.stamp_ns;
      fusion_.velocity_receive = measurement.received;
      fusion_.velocity_from_wheel = true;
      fusion_.velocity_variance = measurement.observationVariance();
      fusion_.have_velocity = true;
    }
  }
  completed.fused_velocity = completed.fused && (source == "KISTLER" || source == "WHEEL");
  if (completed.fused && source == "LIDAR" && event.stamp_ns >= fusion_.lidar_stamp_ns) {
    fusion_.lidar_stamp_ns = event.stamp_ns;
    fusion_.lidar_nis = result.update.nis;
    const auto& A = result.update.reliable_projection;
    const bool full_axes =
        A.size() == 0 || (A.rows() == 6 && A.cols() == 6 &&
                          A.isApprox(Eigen::Matrix<double, 6, 6>::Identity(), 1e-12));
    if (full_axes && result.update.measurement_covariance.rows() == 6 &&
        result.update.measurement_covariance.cols() == 6) {
      fusion_.lidar_covariance << result.update.measurement_covariance(0, 0),
          result.update.measurement_covariance(1, 1), result.update.measurement_covariance(5, 5);
    } else {
      fusion_.lidar_covariance.setConstant(std::numeric_limits<double>::quiet_NaN());
    }
  }
  if (completed.fused_velocity) {
    updateStationaryEvidence();
  }
  DecisionRecord record;
  record.id = event.id;
  record.stamp_ns = event.stamp_ns;
  record.source = source;
  record.health_accepted = result.accepted && (result.reason == "IN_ORDER" ||
                                               result.reason == "REPROPAGATED" || completed.fused);
  record.fused = completed.fused;
  record.fused_velocity_axes = result.update.fused_velocity_axes;
  if (source == "KISTLER") {
    const auto& measurement = std::get<OpticalVelocityMeasurement>(event.data);
    record.xy = measurement.xy;
    record.received = measurement.received;
    record.variance = measurement.axisVariance(0);
    record.lateral_variance = measurement.axisVariance(1);
    record.use_x = measurement.use_x;
    record.use_y = measurement.use_y;
  } else if (source == "WHEEL") {
    const auto& measurement = std::get<WheelVelocityMeasurement>(event.data);
    record.speed_m_s = measurement.speed_m_s;
    record.received = measurement.received;
    record.variance = measurement.observationVariance();
  } else if (source == "LIDAR") {
    record.lidar_nis = result.update.nis;
    const auto& A = result.update.reliable_projection;
    const bool full_axes =
        A.size() == 0 || (A.rows() == 6 && A.cols() == 6 &&
                          A.isApprox(Eigen::Matrix<double, 6, 6>::Identity(), 1e-12));
    if (full_axes && result.update.measurement_covariance.rows() == 6 &&
        result.update.measurement_covariance.cols() == 6) {
      record.lidar_covariance << result.update.measurement_covariance(0, 0),
          result.update.measurement_covariance(1, 1), result.update.measurement_covariance(5, 5);
    }
  }
  decisions_.push_back(std::move(record));
  if (decisions_.size() > 4096) {
    decisions_.pop_front();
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
  if (replay_.current().x.stamp_ns == 0 && sample.stamp_ns > 0 &&
      (imu_history_.empty() || sample.stamp_ns > imu_history_.back().stamp_ns)) {
    imu_history_.push_back(sample);
    const int64_t cutoff = sample.stamp_ns - kInitializationHistoryNs;
    while (!imu_history_.empty() && imu_history_.front().stamp_ns < cutoff) {
      imu_history_.erase(imu_history_.begin());
    }
    if (imu_history_.size() > kMaxInitializationImuHistory) {
      imu_history_.erase(imu_history_.begin(),
                         imu_history_.begin() +
                             (imu_history_.size() - kMaxInitializationImuHistory));
    }
  }
}

void StateEstimator::restoreSelectedImu(const ImuSample& sample, bool had_imu)
{
  last_imu_ = sample;
  have_imu_ = had_imu;
}

void StateEstimator::clearStationaryEvidence()
{
  stationary_since_ns_ = 0;
  stationary_evidence_ns_ = 0;
}

void StateEstimator::updateStationaryEvidence()
{
  constexpr int64_t freshness_ns = 100000000LL;
  constexpr double max_speed_m_s = 0.2;
  constexpr double max_gyro_rad_s = 0.05;
  const bool selected_speed_valid = fusion_.have_velocity && fusion_.velocity_stamp_ns > 0 &&
                                    fusion_.velocity_receive.time_since_epoch().count() > 0 &&
                                    std::chrono::steady_clock::now() - fusion_.velocity_receive <=
                                        std::chrono::nanoseconds(freshness_ns);
  const bool lateral_recent =
      fusion_.have_lateral && fusion_.lateral_stamp_ns > 0 && last_imu_.stamp_ns > 0 &&
      std::abs(last_imu_.stamp_ns - fusion_.lateral_stamp_ns) <= freshness_ns;
  if (!have_imu_ || !selected_speed_valid || last_imu_.stamp_ns <= 0 ||
      std::abs(last_imu_.stamp_ns - fusion_.velocity_stamp_ns) > freshness_ns ||
      std::abs(fusion_.velocity.x()) > max_speed_m_s ||
      (lateral_recent && std::abs(fusion_.velocity.y()) > max_speed_m_s) ||
      last_imu_.omega.norm() > max_gyro_rad_s) {
    clearStationaryEvidence();
    return;
  }
  const int64_t evidence_ns = std::max(last_imu_.stamp_ns, fusion_.velocity_stamp_ns);
  if (stationary_since_ns_ <= 0 || stationary_evidence_ns_ <= 0 ||
      evidence_ns - stationary_evidence_ns_ > freshness_ns ||
      evidence_ns < stationary_evidence_ns_) {
    stationary_since_ns_ = evidence_ns;
  }
  stationary_evidence_ns_ = evidence_ns;
}

void StateEstimator::observeGlobalInitScan(int64_t stamp_ns, const Eigen::Vector3d& position,
                                           const Eigen::Matrix3d& rotation)
{
  if (stamp_ns > last_global_init_scan_ns_ && position.allFinite() && rotation.allFinite()) {
    scan_position_ = position;
    scan_rotation_ = rotation;
    last_global_init_scan_ns_ = stamp_ns;
  }
}

bool StateEstimator::expireInitialPose(SteadyClock::time_point now, bool rewind)
{
  if (initialized()) {
    return false;
  }
  const bool expired = init_.poseReady() && (rewind || now >= pose_deadline_);
  if (expired) {
    init_report_ = {};
    init_report_.serial = ++init_serial_;
    init_report_.pose_stamp_ns = init_.poseStamp();
    init_report_.rejection = rewind ? "INITIALIZATION_CLOCK_REWIND" : "INITIALIZATION_IMU_TIMEOUT";
    health_.record("INITIALIZATION", false, init_.poseStamp(), init_report_.rejection);
    init_.clearPose();
  }
  if (rewind) {
    clearInitializationHistory();
    init_ = {};
    imu_input_.resetEpoch();
    velocity_input_.reset();
    resetFusionCache();
    have_imu_ = false;
    last_imu_ = {};
    last_selected_imu_steady_ = {};
    last_relocalized_pose_ns_ = last_global_init_scan_ns_ = last_used_global_init_scan_ns_ = 0;
  }
  return expired;
}

bool StateEstimator::acceptInitialPose(const Eigen::Vector3d& p_base,
                                       const Eigen::Matrix3d& R,
                                       int64_t pose_stamp_ns,
                                       SteadyClock::time_point received)
{
  if (initialized() || pose_stamp_ns < 0 || !p_base.allFinite() || !R.allFinite()) {
    return false;
  }
  if (pose_stamp_ns > 0 && pose_stamp_ns <= last_relocalized_pose_ns_) {
    return false;
  }
  // Allow discovery before the first IMU, then use the activation freshness budget.
  pose_deadline_ =
      received + (have_imu_ ? std::chrono::milliseconds(100) : std::chrono::milliseconds(5000));
  init_.setPose(p_base, R, pose_stamp_ns);
  if (pose_stamp_ns > 0) {
    last_relocalized_pose_ns_ = pose_stamp_ns;
  }
  last_used_global_init_scan_ns_ = last_global_init_scan_ns_;
  replay_.reset(Estimate{}, ImuSample{});
  pending_observations_.clear();
  return true;
}

bool StateEstimator::relocalize(const RelocalizationRequest& request, std::string& reason)
{
  constexpr int64_t input_fresh_ns = 100000000LL;
  constexpr int64_t pose_fresh_ns = 5000000000LL;
  if (!initialized()) {
    reason = "FILTER_NOT_INITIALIZED";
    return false;
  }
  if (!request.stationary_confirmed) {
    reason = "STATIONARY_CONFIRMATION_REQUIRED";
    return false;
  }
  const bool imu_recent =
      last_selected_imu_steady_.time_since_epoch().count() > 0 &&
      request.steady_now - last_selected_imu_steady_ <= std::chrono::nanoseconds(input_fresh_ns);
  if (!have_imu_ || !imu_recent || last_imu_.stamp_ns <= 0 || !last_imu_.omega.allFinite() ||
      !last_imu_.force.allFinite()) {
    reason = "NO_FRESH_VALID_IMU";
    return false;
  }
  const bool speed_recent =
      fusion_.have_velocity && fusion_.velocity_stamp_ns > 0 &&
      fusion_.velocity_receive.time_since_epoch().count() > 0 &&
      request.steady_now - fusion_.velocity_receive <= std::chrono::nanoseconds(input_fresh_ns);
  if (!speed_recent || std::abs(fusion_.velocity_stamp_ns - last_imu_.stamp_ns) > input_fresh_ns) {
    reason = "NO_FRESH_VALID_PLANAR_SPEED";
    return false;
  }
  const bool lateral_recent =
      fusion_.have_lateral && fusion_.lateral_stamp_ns > 0 &&
      std::abs(fusion_.lateral_stamp_ns - last_imu_.stamp_ns) <= input_fresh_ns;
  if (std::abs(fusion_.velocity.x()) > 0.2 ||
      (lateral_recent && std::abs(fusion_.velocity.y()) > 0.2) || last_imu_.omega.norm() > 0.05) {
    reason = "MOTION_DETECTED";
    return false;
  }
  if (request.pose_stamp_ns <= 0 || request.pose_stamp_ns > request.now_ns ||
      request.now_ns - request.pose_stamp_ns > pose_fresh_ns ||
      request.pose_stamp_ns <= last_relocalized_pose_ns_) {
    reason = "INITIALIZATION_RESULT_STALE_OR_NOT_NEW";
    return false;
  }
  if (last_global_init_scan_ns_ <= last_used_global_init_scan_ns_ ||
      last_global_init_scan_ns_ <= last_relocalized_pose_ns_ ||
      request.now_ns - last_global_init_scan_ns_ > pose_fresh_ns ||
      last_global_init_scan_ns_ <= 0 || last_global_init_scan_ns_ > request.pose_stamp_ns ||
      request.pose_stamp_ns - last_global_init_scan_ns_ > pose_fresh_ns) {
    reason = "NO_NEW_GLOBAL_INIT_SCAN_RESULT";
    return false;
  }
  // Both messages encode the same ENU transform. This tolerance is for
  // serialization only, not a spatial search radius.
  if (!((request.p_base - scan_position_).norm() <= 1e-6 &&
        (request.R - scan_rotation_).norm() <= 1e-6)) {
    reason = "GLOBAL_INIT_POSE_MISMATCH";
    return false;
  }
  if (stationary_since_ns_ <= 0 ||
      stationary_since_ns_ > last_global_init_scan_ns_ + input_fresh_ns ||
      last_imu_.stamp_ns < request.pose_stamp_ns - input_fresh_ns ||
      fusion_.velocity_stamp_ns < request.pose_stamp_ns - input_fresh_ns) {
    reason = "NOT_STATIONARY_FROM_SCAN_TO_COMMIT";
    return false;
  }
  auto candidate = init_;
  candidate.setImu(last_imu_);
  candidate.setPose(request.p_base, request.R, request.pose_stamp_ns);
  const Estimate estimate =
      candidate.initial(imu_in_base_, last_imu_.stamp_ns, Eigen::Vector3d::Zero());
  if (!validNominal(estimate.x)) {
    reason = "INVALID_RELOCALIZATION_STATE";
    return false;
  }
  init_ = candidate;
  replay_.reset(estimate, last_imu_);
  imu_input_.confirmCommitted(last_imu_.stamp_ns);
  last_relocalized_pose_ns_ = request.pose_stamp_ns;
  last_used_global_init_scan_ns_ = last_global_init_scan_ns_;
  pending_observations_.clear();
  velocity_input_.reset();
  resetFusionCache();
  clearInitializationHistory();
  health_.resetFreshness();
  health_.record("INITIALIZATION", true, estimate.x.stamp_ns, "RELOCALIZED");
  reason = "RELOCALIZED";
  return true;
}

bool StateEstimator::gnssEnabled(double planner_traj, double planner_s) const
{
  const auto modes = modes_.get();
  return modes.use_gnss == 1 ||
         (modes.use_gnss == 2 && modes_.gnssEnabled(planner_traj, planner_s, true));
}

StateMachine::TrackingInputs StateEstimator::trackingInputs(int64_t now_ns,
                                                            bool active,
                                                            int64_t active_elapsed_ns,
                                                            double planner_traj,
                                                            double planner_s) const
{
  const auto modes = modes_.get();
  return {now_ns,
          initialized(),
          modes.use_lidar_pose,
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
  if (after <= 0 || !initialized() || bridgeLost() || imuDisagreement()) return 0;
  const auto modes = modes_.get();
  const auto accepted = [&](const char* source) {
    const auto stamp = health_.lastAccepted(source);
    return stamp > after && stamp <= t && t - stamp <= 100000000LL ? stamp : int64_t{0};
  };
  const auto lidar = modes.use_lidar_pose && replay_.mapHealth().horizontalObserved()
      ? accepted("LIDAR") : int64_t{0};
  const auto gnss = modes.use_gnss ? accepted("GNSS") : int64_t{0};
  const auto stamp = std::max(lidar, gnss);
  if (!stamp) return 0;
  const auto& e = replay_.current();
  if (!validNominal(e.x) || !validCovariance(e.P) ||
      e.P.topLeftCorner<2, 2>().trace() > .5) return 0;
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
                       bool legacy_wheel_input,
                       double planner_traj,
                       double planner_s,
                       bool activation_requested,
                       const std::string& activation_wait_reason) const
{
  const auto modes = modes_.get();
  const bool gnss_enabled = gnssEnabled(planner_traj, planner_s);
  StateMachine::StatusInputs input;
  input.tracking = trackingInputs(now_ns, active, active_elapsed_ns, planner_traj, planner_s);
  input.steady_now = steady_now;
  input.simulation_clock_paused = sim_paused;
  input.publication_active = active;
  input.activation_requested = activation_requested;
  input.activation_wait_reason = activation_wait_reason;
  input.kistler_enabled = modes.use_kistler;
  input.radar_enabled = radar_enabled_;
  if (radar_enabled_ && replay_.ownershipState().radarOwnsVy(now_ns))
    input.radar_y_ns = replay_.radarStamps().second;
  input.wheel_enabled = modes.use_wheel_fallback;
  input.legacy_wheel_input = legacy_wheel_input;
  input.gnss_enabled = gnss_enabled;
  input.lidar_enabled = modes.use_lidar_pose;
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
  const auto modes = modes_.get();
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
       modes.use_kistler,
       modes.use_wheel_fallback,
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
