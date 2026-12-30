#include <algorithm>
#include <limits>
#include <cmath>

#include "eskf_localizer/manager/initialization_manager.hpp"

namespace eskf_localizer {
namespace {
constexpr int64_t kInitializationHistoryNs = 6000000000LL;
constexpr size_t kMaxInitializationImuHistory = 4096;
constexpr int64_t kSeedImuMaxAgeNs = 50000000LL;
} // namespace

/** @brief Cache a map-to-base pose and preserve the pose message Header time. */
void InitializationManager::setPose(const Eigen::Vector3d& p, const Eigen::Matrix3d& R, int64_t t)
{
  p_base_ = p;
  R_ = R;
  stamp_ns_ = t;
  pose_ready_ = true;
}

/** @brief Record first-IMU readiness using the sample's sensor Header timestamp. */
void InitializationManager::setImu(const ImuSample& imu)
{
  imu_stamp_ns_ = imu.stamp_ns;
  imu_ready_ = imu.stamp_ns > 0;
}

/** @brief Drop a rejected pose so a later global-init result can replace it. */
void InitializationManager::clearPose()
{
  pose_ready_ = false;
  stamp_ns_ = 0;
}

/**
 * @brief Decide how the latched pose transfers into the current IMU epoch.
 *
 * A zero Header or a Header within `kCurrentPoseToleranceNs` of the newest IMU
 * is the manual "current pose" mode. An older pose is only transferred at its
 * own time, by replaying buffered IMU samples from that time; if the ring no
 * longer covers it, at most `kMaxAlignmentNs` of bounded alignment is allowed.
 * Otherwise the pose is rejected instead of being stamped as current.
 */
InitializationManager::InitTiming
InitializationManager::resolveTiming(const std::vector<ImuSample>& imu_history) const
{
  InitTiming t;
  if (!pose_ready_ || !imu_ready_) {
    return t;
  }
  t.decided = true;
  t.state_stamp_ns = imu_stamp_ns_;
  // A zero Header means "current pose"; there is no source time to age against.
  t.pose_age_ns = stamp_ns_ == 0 ? 0 : imu_stamp_ns_ - stamp_ns_;

  if (stamp_ns_ == 0) {
    t.current = true;
    return t;
  }
  if (t.pose_age_ns <= kCurrentPoseToleranceNs) {
    if (t.pose_age_ns < -kCurrentPoseToleranceNs) {
      t.reject = true;
      t.reason = "INITIALIZATION_POSE_IN_FUTURE";
      return t;
    }
    t.current = true;
    return t;
  }

  // Historical pose: replay from the last sample at or before the pose time.
  size_t first_after = imu_history.size();
  size_t last_before = imu_history.size();
  for (size_t i = 0; i < imu_history.size(); ++i) {
    if (imu_history[i].stamp_ns <= stamp_ns_) {
      last_before = i;
    } else {
      first_after = i;
      break;
    }
  }
  if (last_before != imu_history.size() && first_after < imu_history.size()) {
    // The replay checkpoint is the pose Header time; the buffered suffix is
    // submitted in order and catches the state up to the newest IMU.
    t.repropagate = true;
    t.state_stamp_ns = stamp_ns_;
    t.first_replay_index = first_after;
    return t;
  }
  if (t.pose_age_ns > 0 && t.pose_age_ns <= kMaxAlignmentNs) {
    t.aligned = true;
    return t;
  }
  t.reject = true;
  t.reason = "INITIALIZATION_HISTORY_INSUFFICIENT";
  return t;
}

/**
 * @brief Construct the nominal state at the IMU origin from the cached base pose.
 * @param lever IMU origin in base_link coordinates, metres.
 * @param state_stamp_ns State time chosen by `resolveTiming`, nanoseconds.
 * @param v_map Initial map-frame velocity of the IMU origin, metres/second.
 * @param position_offset_map Bounded-alignment displacement, metres.
 * @return Initial map-frame state with the frozen initial covariance.
 */
Estimate InitializationManager::initial(const Eigen::Vector3d& lever,
                                        int64_t state_stamp_ns,
                                        const Eigen::Vector3d& v_map,
                                        const Eigen::Vector3d& position_offset_map) const
{
  Estimate e;
  e.x.p = p_base_ + R_ * lever + position_offset_map;
  e.x.v = v_map;
  e.x.R = R_;
  e.x.stamp_ns = state_stamp_ns;
  e.P = initialCovariance();
  return e;
}

void InitializationManager::recordImuHistory(const ImuSample& sample)
{
  if (sample.stamp_ns > 0 &&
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

/** @brief Nearest valid IMU sample for a seed time, within 50 ms. */
const ImuSample* InitializationManager::imuNear(int64_t target_ns, const ImuSample* latest) const
{
  const ImuSample* best = latest;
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
InitializationManager::VelocitySeed
InitializationManager::velocitySeedAt(int64_t target_ns,
                                      const ImuSample* latest,
                                      const Eigen::Vector3d& imu_in_base,
                                      const Eigen::Vector3d& optical_in_imu,
                                      const Eigen::Matrix3d& R_imu_optical) const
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

  const ImuSample* imu = imuNear(target_ns, latest);
  if (!imu) {
    return {};
  }

  const Eigen::Vector3d omega = imu->omega;
  VelocitySeed seed;
  // Kistler is the primary vx source; Wheel only seeds when no usable Kistler
  // sample covers the window, matching the running Fx arbitration.
  if (use_optical) {
    const Eigen::Vector3d v_body =
        R_imu_optical * Eigen::Vector3d(optical->xy.x(), optical->xy.y(), 0.0) -
        omega.cross(optical_in_imu);
    seed.v_map = rotation() * v_body;
    seed.source = "kistler";
    seed.vx = optical->xy.x();
  } else {
    const Eigen::Vector3d v_body =
        Eigen::Vector3d(wheel->speed_m_s, 0.0, 0.0) + omega.cross(imu_in_base);
    seed.v_map = rotation() * v_body;
    seed.source = "wheel";
    seed.vx = wheel->speed_m_s;
  }
  seed.valid = true;
  return seed;
}

/** @brief Retain adapter-valid Kistler samples for later seed selection. */
void InitializationManager::recordSeedCandidate(const OpticalVelocityMeasurement& sample)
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
void InitializationManager::recordSeedCandidate(const WheelVelocityMeasurement& sample)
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
void InitializationManager::clearHistory()
{
  imu_history_.clear();
  optical_history_.clear();
  wheel_history_.clear();
}

InitializationManager::Plan InitializationManager::prepare(const ImuSample& latest,
                                                           const Eigen::Vector3d& imu_in_base,
                                                           const Eigen::Vector3d& optical_in_imu,
                                                           const Eigen::Matrix3d& R_imu_optical,
                                                           int64_t max_future_ns)
{
  Plan plan;
  plan.timing = resolveTiming();
  const auto& timing = plan.timing;
  // Wait for the next physical IMU Header within one bridgeable gap.
  if ((timing.pose_age_ns < -kCurrentPoseToleranceNs && timing.pose_age_ns >= -max_future_ns) ||
      !timing.decided) {
    return plan;
  }
  report_ = {};
  report_.serial = ++serial_;
  report_.pose_stamp_ns = poseStamp();
  report_.pose_age_ns = timing.pose_age_ns;
  const auto reject = [&](const std::string& reason, const std::string& health_reason) {
    rejectAttempt(reason);
    plan.health_rejection = health_reason;
  };
  if (timing.reject) {
    reject(timing.reason, "INITIALIZATION_REJECTED:" + timing.reason);
    return plan;
  }
  const auto seed_target_ns = timing.repropagate ? poseStamp() : timing.state_stamp_ns;
  plan.seed = velocitySeedAt(seed_target_ns, &latest, imu_in_base, optical_in_imu, R_imu_optical);
  if (timing.repropagate && !plan.seed.valid) {
    reject("INITIALIZATION_VELOCITY_SEED_MISSING", "INITIALIZATION_REJECTED:VELOCITY_SEED_MISSING");
    return plan;
  }
  const Eigen::Vector3d v_map = plan.seed.valid ? plan.seed.v_map : Eigen::Vector3d::Zero();
  Eigen::Vector3d position_offset = Eigen::Vector3d::Zero();
  if (timing.aligned) {
    const double age_s = static_cast<double>(timing.pose_age_ns) * 1e-9;
    position_offset = v_map * age_s;
  }
  plan.estimate = initial(imu_in_base, timing.state_stamp_ns, v_map, position_offset);
  if (!validNominal(plan.estimate.x)) {
    reject("INVALID_INITIAL_STATE", "INVALID_INITIAL_STATE");
    return plan;
  }
  if (timing.aligned) {
    const double age_s = static_cast<double>(timing.pose_age_ns) * 1e-9;
    const double sigma_m = 2.0 * age_s;
    plan.estimate.P.block<3, 3>(0, 0).diagonal().array() += sigma_m * sigma_m;
  }
  if (timing.repropagate) {
    plan.held = imu_history_[timing.first_replay_index - 1];
  } else {
    plan.held = latest;
    plan.held.stamp_ns = plan.estimate.x.stamp_ns;
  }
  plan.ready = true;
  return plan;
}

void InitializationManager::rejectAttempt(const std::string& reason)
{
  report_.rejection = reason;
  clearPose();
}

void InitializationManager::finish(const Plan& plan, int64_t frontier_ns)
{
  report_.accepted = true;
  report_.state_stamp_ns = frontier_ns;
  report_.repropagated = plan.timing.repropagate;
  report_.aligned = plan.timing.aligned;
  report_.seed_source = plan.seed.valid ? plan.seed.source : "none";
  report_.seed_vx = plan.seed.vx;
  clearHistory();
}

bool InitializationManager::expirePose(SteadyClock::time_point now, bool rewind)
{
  const bool expired = poseReady() && (rewind || now >= pose_deadline_);
  if (expired) {
    report_ = {};
    report_.serial = ++serial_;
    report_.pose_stamp_ns = poseStamp();
    rejectAttempt(rewind ? "INITIALIZATION_CLOCK_REWIND" : "INITIALIZATION_IMU_TIMEOUT");
  }
  return expired;
}

void InitializationManager::resetEpoch()
{
  // Keep the last decision report and its monotonically increasing serial.
  InitializationManager next;
  next.report_ = report_;
  next.serial_ = serial_;
  *this = std::move(next);
}

void InitializationManager::clearStationaryEvidence()
{
  stationary_since_ns_ = 0;
  stationary_evidence_ns_ = 0;
}

void InitializationManager::updateStationaryEvidence(const ImuSample& imu,
                                                     bool have_imu,
                                                     const StateMachine::FusionCache& motion)
{
  constexpr int64_t freshness_ns = 100000000LL;
  constexpr double max_speed_m_s = 0.2;
  constexpr double max_gyro_rad_s = 0.05;
  const bool selected_speed_valid = motion.have_velocity && motion.velocity_stamp_ns > 0 &&
                                    motion.velocity_receive.time_since_epoch().count() > 0 &&
                                    std::chrono::steady_clock::now() - motion.velocity_receive <=
                                        std::chrono::nanoseconds(freshness_ns);
  const bool lateral_recent = motion.have_lateral && motion.lateral_stamp_ns > 0 &&
                              imu.stamp_ns > 0 &&
                              std::abs(imu.stamp_ns - motion.lateral_stamp_ns) <= freshness_ns;
  if (!have_imu || !selected_speed_valid || imu.stamp_ns <= 0 ||
      std::abs(imu.stamp_ns - motion.velocity_stamp_ns) > freshness_ns ||
      std::abs(motion.velocity.x()) > max_speed_m_s ||
      (lateral_recent && std::abs(motion.velocity.y()) > max_speed_m_s) ||
      imu.omega.norm() > max_gyro_rad_s) {
    clearStationaryEvidence();
    return;
  }
  const int64_t evidence_ns = std::max(imu.stamp_ns, motion.velocity_stamp_ns);
  if (stationary_since_ns_ <= 0 || stationary_evidence_ns_ <= 0 ||
      evidence_ns - stationary_evidence_ns_ > freshness_ns ||
      evidence_ns < stationary_evidence_ns_) {
    stationary_since_ns_ = evidence_ns;
  }
  stationary_evidence_ns_ = evidence_ns;
}

void InitializationManager::observeGlobalInitScan(int64_t stamp_ns,
                                                  const Eigen::Vector3d& position,
                                                  const Eigen::Matrix3d& rotation)
{
  if (stamp_ns > last_global_init_scan_ns_ && position.allFinite() && rotation.allFinite()) {
    scan_position_ = position;
    scan_rotation_ = rotation;
    last_global_init_scan_ns_ = stamp_ns;
  }
}

bool InitializationManager::acceptPose(const Eigen::Vector3d& p_base,
                                       const Eigen::Matrix3d& R,
                                       int64_t pose_stamp_ns,
                                       SteadyClock::time_point received,
                                       bool have_imu)
{
  if (pose_stamp_ns < 0 || !p_base.allFinite() || !R.allFinite()) {
    return false;
  }
  if (pose_stamp_ns > 0 && pose_stamp_ns <= last_relocalized_pose_ns_) {
    return false;
  }
  // Allow discovery before the first IMU, then use the activation freshness budget.
  pose_deadline_ =
      received + (have_imu ? std::chrono::milliseconds(100) : std::chrono::milliseconds(5000));
  setPose(p_base, R, pose_stamp_ns);
  if (pose_stamp_ns > 0) {
    last_relocalized_pose_ns_ = pose_stamp_ns;
  }
  last_used_global_init_scan_ns_ = last_global_init_scan_ns_;
  return true;
}

std::optional<Estimate>
InitializationManager::prepareRelocalization(const RelocalizationRequest& request,
                                             const ImuSample& imu,
                                             bool have_imu,
                                             SteadyClock::time_point imu_receive,
                                             const StateMachine::FusionCache& motion,
                                             const Eigen::Vector3d& imu_in_base,
                                             std::string& reason)
{
  constexpr int64_t input_fresh_ns = 100000000LL;
  constexpr int64_t pose_fresh_ns = 5000000000LL;
  if (!request.stationary_confirmed) {
    reason = "STATIONARY_CONFIRMATION_REQUIRED";
    return std::nullopt;
  }
  const bool imu_recent =
      imu_receive.time_since_epoch().count() > 0 &&
      request.steady_now - imu_receive <= std::chrono::nanoseconds(input_fresh_ns);
  if (!have_imu || !imu_recent || imu.stamp_ns <= 0 || !imu.omega.allFinite() ||
      !imu.force.allFinite()) {
    reason = "NO_FRESH_VALID_IMU";
    return std::nullopt;
  }
  const bool speed_recent =
      motion.have_velocity && motion.velocity_stamp_ns > 0 &&
      motion.velocity_receive.time_since_epoch().count() > 0 &&
      request.steady_now - motion.velocity_receive <= std::chrono::nanoseconds(input_fresh_ns);
  if (!speed_recent || std::abs(motion.velocity_stamp_ns - imu.stamp_ns) > input_fresh_ns) {
    reason = "NO_FRESH_VALID_PLANAR_SPEED";
    return std::nullopt;
  }
  const bool lateral_recent = motion.have_lateral && motion.lateral_stamp_ns > 0 &&
                              std::abs(motion.lateral_stamp_ns - imu.stamp_ns) <= input_fresh_ns;
  if (std::abs(motion.velocity.x()) > 0.2 ||
      (lateral_recent && std::abs(motion.velocity.y()) > 0.2) || imu.omega.norm() > 0.05) {
    reason = "MOTION_DETECTED";
    return std::nullopt;
  }
  if (request.pose_stamp_ns <= 0 || request.pose_stamp_ns > request.now_ns ||
      request.now_ns - request.pose_stamp_ns > pose_fresh_ns ||
      request.pose_stamp_ns <= last_relocalized_pose_ns_) {
    reason = "INITIALIZATION_RESULT_STALE_OR_NOT_NEW";
    return std::nullopt;
  }
  if (last_global_init_scan_ns_ <= last_used_global_init_scan_ns_ ||
      last_global_init_scan_ns_ <= last_relocalized_pose_ns_ ||
      request.now_ns - last_global_init_scan_ns_ > pose_fresh_ns ||
      last_global_init_scan_ns_ <= 0 || last_global_init_scan_ns_ > request.pose_stamp_ns ||
      request.pose_stamp_ns - last_global_init_scan_ns_ > pose_fresh_ns) {
    reason = "NO_NEW_GLOBAL_INIT_SCAN_RESULT";
    return std::nullopt;
  }
  // Both messages encode the same ENU transform. This tolerance is for
  // serialization only, not a spatial search radius.
  if (!((request.p_base - scan_position_).norm() <= 1e-6 &&
        (request.R - scan_rotation_).norm() <= 1e-6)) {
    reason = "GLOBAL_INIT_POSE_MISMATCH";
    return std::nullopt;
  }
  if (stationary_since_ns_ <= 0 ||
      stationary_since_ns_ > last_global_init_scan_ns_ + input_fresh_ns ||
      imu.stamp_ns < request.pose_stamp_ns - input_fresh_ns ||
      motion.velocity_stamp_ns < request.pose_stamp_ns - input_fresh_ns) {
    reason = "NOT_STATIONARY_FROM_SCAN_TO_COMMIT";
    return std::nullopt;
  }
  auto candidate = *this;
  candidate.setImu(imu);
  candidate.setPose(request.p_base, request.R, request.pose_stamp_ns);
  const auto estimate = candidate.initial(imu_in_base, imu.stamp_ns, Eigen::Vector3d::Zero());
  if (!validNominal(estimate.x)) {
    reason = "INVALID_RELOCALIZATION_STATE";
    return std::nullopt;
  }
  *this = std::move(candidate);
  return estimate;
}

void InitializationManager::commitRelocalization(int64_t pose_stamp_ns)
{
  last_relocalized_pose_ns_ = pose_stamp_ns;
  last_used_global_init_scan_ns_ = last_global_init_scan_ns_;
}

} // namespace eskf_localizer
