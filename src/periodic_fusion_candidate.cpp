#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

#include "eskf_localizer/periodic_fusion_candidate.hpp"

namespace eskf_localizer {

PeriodicFusionCandidate::PeriodicFusionCandidate(
    const Estimate& initial, const ImuSample& held, const ImuNoise& noise,
    const Eigen::Vector3d& imu_in_base, const Eigen::Vector3d& gnss_in_imu,
    const Eigen::Vector3d& optical_in_imu, const Eigen::Matrix3d& R_imu_optical)
    : PeriodicFusionCandidate(initial, held, noise, imu_in_base, gnss_in_imu,
                              optical_in_imu, R_imu_optical, Config{}) {}

PeriodicFusionCandidate::PeriodicFusionCandidate(
    const Estimate& initial, const ImuSample& held, const ImuNoise& noise,
    const Eigen::Vector3d& imu_in_base, const Eigen::Vector3d& gnss_in_imu,
    const Eigen::Vector3d& optical_in_imu, const Eigen::Matrix3d& R_imu_optical,
    Config config)
    : config_(config),
      replay_(initial, held, noise, imu_in_base, gnss_in_imu, optical_in_imu, R_imu_optical),
      imu_in_base_(imu_in_base), optical_model_(optical_in_imu, R_imu_optical),
      wheel_model_(imu_in_base), last_tick_ns_(initial.x.stamp_ns),
      next_tick_ns_(initial.x.stamp_ns + config.period_ns),
      last_accepted_imu_ns_(held.stamp_ns)
{
  if (config_.period_ns <= 0 || config_.lidar_timeout_ns <= 0 ||
      config_.velocity_timeout_ns <= 0 || config_.imu_fresh_ns <= 0 ||
      config_.tick_phase_ns < 0 || config_.tick_phase_ns >= config_.period_ns ||
      config_.age_covariance_gain_per_s < 0 ||
      !std::isfinite(config_.age_covariance_gain_per_s)) {
    throw std::invalid_argument("invalid periodic candidate configuration");
  }
  const int64_t period_index =
      (initial.x.stamp_ns - config_.tick_phase_ns) / config_.period_ns;
  next_tick_ns_ = period_index * config_.period_ns + config_.tick_phase_ns;
  if (next_tick_ns_ <= initial.x.stamp_ns) next_tick_ns_ += config_.period_ns;
  // FAR-LIO's delay-compensation FIFO spans one second. A slightly longer
  // replay horizon retains the original Header for the candidate's SE(3) delta.
  replay_.setHorizon(config_.lidar_timeout_ns + 2 * config_.period_ns);
  adaptive_pose_variance_ = {0.25, 0.25, 0.25, 0.00030461741978670857,
                             0.00030461741978670857, 0.00030461741978670857};
}

ReplayResult PeriodicFusionCandidate::ingestImu(const ImuSample& sample)
{
  if (sample.stamp_ns <= last_tick_ns_)
    return {false, "VIRTUAL_HISTORY_REBUILD_REQUIRED", 0, {}};
  SensorEvent event;
  event.stamp_ns = sample.stamp_ns;
  event.id = nextId();
  event.data = sample;
  const ReplayResult result = replay_.ingest(event);
  if (result.accepted) last_accepted_imu_ns_ = std::max(last_accepted_imu_ns_, sample.stamp_ns);
  return result;
}

ReplayResult PeriodicFusionCandidate::ingestGnss(const GnssMeasurement& measurement)
{
  if (measurement.stamp_ns <= last_tick_ns_)
    return {false, "VIRTUAL_HISTORY_REBUILD_REQUIRED", 0, {}};
  SensorEvent event;
  event.stamp_ns = measurement.stamp_ns;
  event.id = nextId();
  event.data = measurement;
  return replay_.ingest(event);
}

ReplayResult PeriodicFusionCandidate::ingestOpticalHeader(
    const OpticalVelocityMeasurement& velocity)
{
  if (config_.velocity_mode != Config::VelocityMode::RawHeaderSingleUse)
    return {false, "RAW_HEADER_VELOCITY_MODE_DISABLED", 0, {}};

  if (!optical_model_.valid(velocity) || (!velocity.use_x && !velocity.use_y)) {
    if (velocity.use_x && velocity.stamp_ns > optical_x_identity_.last_header_ns)
      optical_x_identity_ = {velocity.stamp_ns, 0, 0.};
    if (velocity.use_y && velocity.stamp_ns > optical_y_identity_.last_header_ns)
      optical_y_identity_ = {velocity.stamp_ns, 0, 0.};
    return {false, "KISTLER_INVALID", 0, {}};
  }

  OpticalVelocityMeasurement selected = velocity;
  selected.use_x = velocity.use_x &&
      velocity.stamp_ns > optical_x_identity_.last_header_ns &&
      (velocity.stamp_ns > selected_vx_stamp_ns_ ||
       (velocity.stamp_ns == selected_vx_stamp_ns_ &&
        selected_vx_source_ != VxSource::Wheel));
  selected.use_y = velocity.use_y &&
      velocity.stamp_ns > optical_y_identity_.last_header_ns;
  if (!selected.use_x && !selected.use_y)
    return {false, "KISTLER_VX_STANDBY_OR_DUPLICATE", 0, {}};

  // Consume the physical identity before attempting replay. A late refusal
  // must remain visible and must not be retried as a fresh measurement.
  if (selected.use_x) {
    optical_x_identity_ = {velocity.stamp_ns, 0, 0.};
    selected_vx_stamp_ns_ = velocity.stamp_ns;
    selected_vx_source_ = VxSource::Optical;
    wheel_.reset();
  }
  if (selected.use_y) optical_y_identity_ = {velocity.stamp_ns, 0, 0.};
  if (velocity.stamp_ns <= last_tick_ns_)
    return {false, "VIRTUAL_HISTORY_REBUILD_REQUIRED", 0, {}};

  SensorEvent event;
  event.stamp_ns = velocity.stamp_ns;
  event.id = nextId();
  event.data = selected;
  // Preserve the original Header velocity model, physical residual bound and
  // model R. Virtual-observation residual scaling applies only at periodic ticks.
  ReplayResult result = replay_.ingest(event);
  if (result.accepted && result.update.accepted) {
    if (selected.use_x) {
      ++optical_x_identity_.accepted_uses;
      optical_x_identity_.nominal_precision_used += 1.0;
    }
    if (selected.use_y) {
      ++optical_y_identity_.accepted_uses;
      optical_y_identity_.nominal_precision_used += 1.0;
    }
  }
  return result;
}

ReplayResult PeriodicFusionCandidate::ingestWheelHeader(
    const WheelVelocityMeasurement& velocity)
{
  if (config_.velocity_mode != Config::VelocityMode::RawHeaderSingleUse)
    return {false, "RAW_HEADER_VELOCITY_MODE_DISABLED", 0, {}};
  if (velocity.stamp_ns <= wheel_identity_.last_header_ns)
    return {false, "WHEEL_DUPLICATE_OR_OLD_HEADER", 0, {}};
  if (!velocity.valid || !std::isfinite(velocity.speed_m_s) ||
      !std::isfinite(velocity.variance) || velocity.variance < 0.) {
    wheel_.reset();
    wheel_identity_ = {velocity.stamp_ns, 0, 0.};
    return {false, "WHEEL_INVALID", 0, {}};
  }
  if (velocity.stamp_ns < selected_vx_stamp_ns_ ||
      (velocity.stamp_ns == selected_vx_stamp_ns_ &&
       selected_vx_source_ == VxSource::Optical))
    return {false, "WHEEL_VX_STANDBY", 0, {}};

  wheel_identity_ = {velocity.stamp_ns, 0, 0.};
  selected_vx_stamp_ns_ = velocity.stamp_ns;
  selected_vx_source_ = VxSource::Wheel;
  optical_x_.reset();
  if (velocity.stamp_ns <= last_tick_ns_)
    return {false, "VIRTUAL_HISTORY_REBUILD_REQUIRED", 0, {}};

  SensorEvent event;
  event.stamp_ns = velocity.stamp_ns;
  event.id = nextId();
  event.data = velocity;
  ReplayResult result = replay_.ingest(event);
  if (result.accepted && result.update.accepted) {
    ++wheel_identity_.accepted_uses;
    wheel_identity_.nominal_precision_used += 1.0;
  }
  return result;
}

bool PeriodicFusionCandidate::cacheLidar(const LidarPoseMeasurement& pose,
                                         const std::array<double, 6>& variance)
{
  if (pose.stamp_ns <= 0 || pose.stamp_ns <= lidar_identity_.last_header_ns) return false;
  if (!pose.p_base.allFinite() || !pose.R_base.allFinite() ||
      !std::all_of(variance.begin(), variance.end(),
                   [](double x) { return std::isfinite(x) && x > 0.; })) {
    lidar_.reset();
    lidar_identity_ = {pose.stamp_ns, 0};
    return false;
  }
  // FAR-LIO lifts R on a validity transition, then lets it decay. The NDT
  // measured covariance remains the lower bound where available.
  if (!lidar_ || pose.stamp_ns - last_physical_lidar_ns_ > config_.lidar_timeout_ns) {
    for (size_t i = 0; i < 3; ++i) adaptive_pose_variance_[i] = std::max(0.60, variance[i]);
    for (size_t i = 3; i < 6; ++i) adaptive_pose_variance_[i] = std::max(0.006, variance[i]);
  }
  lidar_ = LidarCache{pose, variance};
  lidar_identity_ = {pose.stamp_ns, 0, 0.};
  last_physical_lidar_ns_ = pose.stamp_ns;
  return true;
}

bool PeriodicFusionCandidate::cacheOptical(const OpticalVelocityMeasurement& velocity)
{
  if (!optical_model_.valid(velocity) || (!velocity.use_x && !velocity.use_y)) {
    if (velocity.use_x && velocity.stamp_ns > optical_x_identity_.last_header_ns) {
      optical_x_.reset();
      optical_x_identity_ = {velocity.stamp_ns, 0};
    }
    if (velocity.use_y && velocity.stamp_ns > optical_y_identity_.last_header_ns) {
      optical_y_.reset();
      optical_y_identity_ = {velocity.stamp_ns, 0};
    }
    return false;
  }
  const bool take_x = velocity.use_x &&
      velocity.stamp_ns > optical_x_identity_.last_header_ns &&
      (velocity.stamp_ns > selected_vx_stamp_ns_ ||
       (velocity.stamp_ns == selected_vx_stamp_ns_ &&
        selected_vx_source_ != VxSource::Wheel));
  const bool take_y = velocity.use_y &&
      velocity.stamp_ns > optical_y_identity_.last_header_ns;
  if (take_x) {
    optical_x_ = velocity;
    optical_x_->use_y = false;
    optical_x_identity_ = {velocity.stamp_ns, 0, 0.};
    wheel_.reset();
    selected_vx_stamp_ns_ = velocity.stamp_ns;
    selected_vx_source_ = VxSource::Optical;
  }
  if (take_y) {
    optical_y_ = velocity;
    optical_y_->use_x = false;
    optical_y_identity_ = {velocity.stamp_ns, 0, 0.};
  }
  return take_x || take_y;
}

bool PeriodicFusionCandidate::cacheWheel(const WheelVelocityMeasurement& velocity)
{
  if (velocity.stamp_ns <= wheel_identity_.last_header_ns) return false;
  if (!velocity.valid || !std::isfinite(velocity.speed_m_s) ||
      !std::isfinite(velocity.variance) || velocity.variance < 0) {
    wheel_.reset();
    wheel_identity_ = {velocity.stamp_ns, 0};
    return false;
  }
  if (velocity.stamp_ns < selected_vx_stamp_ns_ ||
      (velocity.stamp_ns == selected_vx_stamp_ns_ &&
       selected_vx_source_ == VxSource::Optical)) return false;
  wheel_ = velocity;
  wheel_identity_ = {velocity.stamp_ns, 0, 0.};
  selected_vx_stamp_ns_ = velocity.stamp_ns;
  selected_vx_source_ = VxSource::Wheel;
  // Preserve Kistler vy but prevent a stale selected Kistler vx from being
  // fused together with newly selected Wheel vx.
  optical_x_.reset();
  return true;
}

void PeriodicFusionCandidate::invalidateLidar() { lidar_.reset(); }
void PeriodicFusionCandidate::invalidateOptical() { optical_x_.reset(); optical_y_.reset(); }
void PeriodicFusionCandidate::invalidateWheel() { wheel_.reset(); }

void PeriodicFusionCandidate::reset(const Estimate& initial, const ImuSample& held)
{
  replay_.reset(initial, held);
  lidar_.reset();
  optical_x_.reset();
  optical_y_.reset();
  wheel_.reset();
  last_tick_ns_ = initial.x.stamp_ns;
  last_accepted_imu_ns_ = held.stamp_ns;
  const int64_t period_index = (initial.x.stamp_ns - config_.tick_phase_ns) /
                               config_.period_ns;
  next_tick_ns_ = period_index * config_.period_ns + config_.tick_phase_ns;
  if (next_tick_ns_ <= initial.x.stamp_ns) next_tick_ns_ += config_.period_ns;
  selected_vx_stamp_ns_ = 0;
  lidar_identity_ = {};
  optical_x_identity_ = {};
  optical_y_identity_ = {};
  wheel_identity_ = {};
  selected_vx_source_ = VxSource::None;
  ++epoch_;
  last_physical_lidar_ns_ = 0;
  adaptive_pose_variance_ = {0.25, 0.25, 0.25, 0.00030461741978670857,
                             0.00030461741978670857, 0.00030461741978670857};
  // Event identities remain monotone across epochs to simplify provenance.
}

bool PeriodicFusionCandidate::statesFor(int64_t origin_ns, int64_t tick_ns,
                                        Estimate& origin, Estimate& tick,
                                        ImuSample& origin_imu, ImuSample& tick_imu) const
{
  if (origin_ns > tick_ns || tick_ns - origin_ns > config_.lidar_timeout_ns) return false;
  return replay_.atAfterEvents(origin_ns, origin, &origin_imu) &&
         replay_.atAfterEvents(tick_ns, tick, &tick_imu);
}

PeriodicFusionCandidate::TickResult PeriodicFusionCandidate::tick(int64_t stamp_ns)
{
  TickResult result;
  result.real_imu_frontier_ns = last_accepted_imu_ns_;
  if (stamp_ns != next_tick_ns_ ||
      stamp_ns > last_accepted_imu_ns_) return result;
  Estimate x_origin, x_tick;
  ImuSample imu_origin, imu_tick;
  if (!replay_.atAfterEvents(stamp_ns, x_tick, &imu_tick) ||
      stamp_ns - imu_tick.stamp_ns > config_.imu_fresh_ns) return result;
  // Old cached observations must not silently become valid again when a
  // source recovers. An explicit new physical sample is required.
  if (lidar_ && stamp_ns - lidar_->pose.stamp_ns > config_.lidar_timeout_ns) {
    result.cache_drops.push_back({"LIDAR", lidar_->pose.stamp_ns, "CACHE_EXPIRED_TIMEOUT"});
    lidar_.reset();
    ++result.expired_lidar;
  }
  if (optical_x_ && stamp_ns - optical_x_->stamp_ns > config_.velocity_timeout_ns) {
    result.cache_drops.push_back({"KISTLER_VX", optical_x_->stamp_ns, "CACHE_EXPIRED_TIMEOUT"});
    optical_x_.reset();
    ++result.expired_velocity;
  }
  if (optical_y_ && stamp_ns - optical_y_->stamp_ns > config_.velocity_timeout_ns) {
    result.cache_drops.push_back({"KISTLER_VY", optical_y_->stamp_ns, "CACHE_EXPIRED_TIMEOUT"});
    optical_y_.reset();
    ++result.expired_velocity;
  }
  if (wheel_ && stamp_ns - wheel_->stamp_ns > config_.velocity_timeout_ns) {
    result.cache_drops.push_back({"WHEEL_VX", wheel_->stamp_ns, "CACHE_EXPIRED_TIMEOUT"});
    wheel_.reset();
    ++result.expired_velocity;
  }
  // FAR's callback buffers all measurements before its predict/update. Form
  // every compensated value from the same pre-update replay history, then
  // submit the staged events. This avoids order-dependent compensation.
  struct Pending { SensorEvent event; PhysicalChannel* identity; Config::ReuseMode policy; };
  std::vector<Pending> pending;
  auto eligible = [](const PhysicalChannel& identity, Config::ReuseMode policy) {
    return policy != Config::ReuseMode::SingleUse || identity.accepted_uses == 0;
  };
  auto commit = [&](Pending& item) {
    SensorEvent& event = item.event;
    event.id = nextId();
    event.stamp_ns = stamp_ns;
    // The FAR reference node inflates pose covariance by age. Its 3D
    // velocity channel uses static R, so keep velocity R unscaled here.
    const double age_scale = std::holds_alternative<LidarPoseMeasurement>(event.data)
        ? 1.0 + config_.age_covariance_gain_per_s *
              (stamp_ns - event.physical_origin_stamp_ns) * 1e-9
        : 1.0;
    const double reuse_scale = item.policy == Config::ReuseMode::BoundedInformation
        ? static_cast<double>(item.identity->accepted_uses + 1) *
          static_cast<double>(item.identity->accepted_uses + 2)
        : 1.0;
    event.covariance_scale = age_scale * reuse_scale;
    event.gate_covariance_scale = 1.0;
    event.robust_mode = config_.robust_mode;
    const Estimate before = replay_.current();
    const auto begin = std::chrono::steady_clock::now();
    const ReplayResult update = replay_.ingest(event);
    const auto end = std::chrono::steady_clock::now();
    result.updates.push_back(update);
    TickResult::UpdateDiagnostic diagnostic;
    diagnostic.virtual_header_ns = event.stamp_ns;
    diagnostic.physical_header_ns = event.physical_origin_stamp_ns;
    diagnostic.replay = update;
    diagnostic.compute_ns = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(end - begin).count());
    const Estimate after = replay_.current();
    diagnostic.correction.segment<3>(0) = after.x.p - before.x.p;
    diagnostic.correction.segment<3>(3) = after.x.v - before.x.v;
    diagnostic.correction.segment<3>(6) = so3Log(before.x.R.transpose() * after.x.R);
    diagnostic.correction.segment<3>(9) = after.x.bg - before.x.bg;
    diagnostic.correction.segment<3>(12) = after.x.ba - before.x.ba;
    diagnostic.P_diagonal_before = before.P.diagonal();
    diagnostic.P_diagonal_after = after.P.diagonal();
    if (std::holds_alternative<LidarPoseMeasurement>(event.data))
      diagnostic.channel = "LIDAR";
    else if (const auto* optical = std::get_if<OpticalVelocityMeasurement>(&event.data))
      diagnostic.channel = optical->use_x && optical->use_y ? "KISTLER_XY" :
                           (optical->use_x ? "KISTLER_VX" : "KISTLER_VY");
    else if (std::holds_alternative<WheelVelocityMeasurement>(event.data))
      diagnostic.channel = "WHEEL_VX";
    result.update_diagnostics.push_back(std::move(diagnostic));
    if (update.accepted) {
      ++result.virtual_submissions;
      if (update.update.accepted) {
        ++result.accepted_updates;
        ++item.identity->accepted_uses;
        item.identity->nominal_precision_used += 1.0 / reuse_scale;
      } else if (config_.robust_mode != SensorEvent::RobustMode::FarReference) {
        // A failed physical/statistical gate must not become acceptable only
        // because the same cached match is compensated again at a later tick.
        if (std::holds_alternative<LidarPoseMeasurement>(event.data)) lidar_.reset();
        else if (auto velocity = std::get_if<OpticalVelocityMeasurement>(&event.data)) {
          if (velocity->use_x) optical_x_.reset();
          if (velocity->use_y) optical_y_.reset();
        } else if (std::holds_alternative<WheelVelocityMeasurement>(event.data)) wheel_.reset();
      }
    }
  };
  if (lidar_ && eligible(lidar_identity_, config_.reuse_mode) &&
      statesFor(lidar_->pose.stamp_ns, stamp_ns, x_origin, x_tick, imu_origin, imu_tick)) {
    const Eigen::Vector3d base_origin = x_origin.x.p - x_origin.x.R * imu_in_base_;
    const Eigen::Vector3d base_tick = x_tick.x.p - x_tick.x.R * imu_in_base_;
    auto virtual_pose = lidar_->pose;
    virtual_pose.p_base += base_tick - base_origin;
    virtual_pose.R_base = lidar_->pose.R_base * x_origin.x.R.transpose() * x_tick.x.R;
    virtual_pose.stamp_ns = stamp_ns;
    SensorEvent event;
    event.data = virtual_pose;
    event.physical_origin_stamp_ns = lidar_->pose.stamp_ns;
    for (size_t i = 0; i < 6; ++i)
      adaptive_pose_variance_[i] = std::max(adaptive_pose_variance_[i], lidar_->variance[i]);
    event.covariance_diagonal.assign(adaptive_pose_variance_.begin(), adaptive_pose_variance_.end());
    event.gate_covariance_diagonal.assign(lidar_->variance.begin(), lidar_->variance.end());
    event.robust_bound_diagonal.assign(config_.lidar_robust_diagonal.begin(),
                                       config_.lidar_robust_diagonal.end());
    pending.push_back({std::move(event), &lidar_identity_, config_.reuse_mode});
    result.newest_lidar_origin_ns = lidar_->pose.stamp_ns;
    for (size_t i = 0; i < 6; ++i) {
      const double decay = i < 3 ? 0.0015 : 0.0003;
      adaptive_pose_variance_[i] = std::max(lidar_->variance[i], adaptive_pose_variance_[i] - decay);
    }
  } else if (lidar_ && lidar_->pose.stamp_ns <= stamp_ns &&
             eligible(lidar_identity_, config_.reuse_mode)) {
    result.cache_drops.push_back({"LIDAR", lidar_->pose.stamp_ns,
                                  "REPLAY_HISTORY_UNAVAILABLE"});
    lidar_.reset();
  }
  auto stage_optical = [&](const std::optional<OpticalVelocityMeasurement>& cached,
                           PhysicalChannel& identity) {
    if (config_.velocity_mode == Config::VelocityMode::RawHeaderSingleUse) return;
    if (!cached || !eligible(identity, config_.velocity_reuse_mode)) return;
    if (cached->stamp_ns > stamp_ns) return;
    if (!statesFor(cached->stamp_ns, stamp_ns, x_origin, x_tick, imu_origin, imu_tick)) {
      const bool is_x = &identity == &optical_x_identity_;
      result.cache_drops.push_back({is_x ? "KISTLER_VX" : "KISTLER_VY",
          cached->stamp_ns, "REPLAY_HISTORY_UNAVAILABLE"});
      if (is_x) optical_x_.reset(); else optical_y_.reset();
      return;
    }
    auto virtual_speed = *cached;
    const auto before = optical_model_.linearize(x_origin.x, imu_origin.omega, virtual_speed);
    const auto after = optical_model_.linearize(x_tick.x, imu_tick.omega, virtual_speed);
    virtual_speed.xy[virtual_speed.use_x ? 0 : 1] += before.residual[0] - after.residual[0];
    virtual_speed.stamp_ns = stamp_ns;
    SensorEvent event;
    event.data = virtual_speed;
    event.physical_origin_stamp_ns = cached->stamp_ns;
    event.robust_bound_diagonal = {config_.optical_robust_diagonal[virtual_speed.use_x ? 0 : 1]};
    pending.push_back({std::move(event), &identity, config_.velocity_reuse_mode});
  };
  stage_optical(optical_x_, optical_x_identity_);
  stage_optical(optical_y_, optical_y_identity_);
  if (config_.velocity_mode != Config::VelocityMode::RawHeaderSingleUse &&
      wheel_ && wheel_->stamp_ns <= stamp_ns &&
      eligible(wheel_identity_, config_.velocity_reuse_mode)) {
    if (!statesFor(wheel_->stamp_ns, stamp_ns, x_origin, x_tick, imu_origin, imu_tick)) {
      result.cache_drops.push_back({"WHEEL_VX", wheel_->stamp_ns,
                                    "REPLAY_HISTORY_UNAVAILABLE"});
      wheel_.reset();
    } else {
      auto virtual_speed = *wheel_;
      const auto before = wheel_model_.linearize(x_origin.x, imu_origin.omega, virtual_speed);
      const auto after = wheel_model_.linearize(x_tick.x, imu_tick.omega, virtual_speed);
      virtual_speed.speed_m_s += before.residual[0] - after.residual[0];
      virtual_speed.stamp_ns = stamp_ns;
      SensorEvent event;
      event.data = virtual_speed;
      event.physical_origin_stamp_ns = wheel_->stamp_ns;
      event.robust_bound_diagonal.assign(config_.wheel_robust_diagonal.begin(),
                                         config_.wheel_robust_diagonal.end());
      pending.push_back({std::move(event), &wheel_identity_, config_.velocity_reuse_mode});
    }
  }
  for (auto& item : pending) commit(item);
  last_tick_ns_ = stamp_ns;
  next_tick_ns_ += config_.period_ns;
  result.advanced = true;
  result.output_stamp_ns = stamp_ns;
  result.epoch = epoch_;
  const std::array<const PhysicalChannel*, 4> identities{
      &lidar_identity_, &optical_x_identity_, &optical_y_identity_, &wheel_identity_};
  for (size_t i = 0; i < identities.size(); ++i)
    result.physical_usage[i] = {identities[i]->last_header_ns,
                                identities[i]->accepted_uses,
                                identities[i]->nominal_precision_used};
  ImuSample held;
  replay_.atAfterEvents(stamp_ns, result.posterior, &held);
  const auto& x = result.posterior.x;
  result.p_base_map = x.p - x.R * imu_in_base_;
  result.R_base_map = x.R;
  result.omega_body = held.omega - x.bg;
  const Eigen::Vector3d v_imu_body = x.R.transpose() * x.v;
  result.v_base_body = v_imu_body - result.omega_body.cross(imu_in_base_);
  Eigen::Matrix<double, 6, 15> J_pose = Eigen::Matrix<double, 6, 15>::Zero();
  J_pose.block<3, 3>(0, 0).setIdentity();
  J_pose.block<3, 3>(0, 6) = x.R * skew(imu_in_base_);
  J_pose.block<3, 3>(3, 6) = x.R;
  result.pose_covariance_base = J_pose * result.posterior.P * J_pose.transpose();
  // Match the established OutputAdapter's child-frame twist and covariance
  // convention, including the IMU-to-base lever and angular sample noise.
  Eigen::Matrix<double, 6, 15> J_twist = Eigen::Matrix<double, 6, 15>::Zero();
  J_twist.block<3, 3>(0, 3) = x.R.transpose();
  J_twist.block<3, 3>(0, 6) = skew(v_imu_body);
  J_twist.block<3, 3>(0, 9) = -skew(imu_in_base_);
  J_twist.block<3, 3>(3, 9) = -Eigen::Matrix3d::Identity();
  Eigen::Matrix<double, 6, 3> J_gyro = Eigen::Matrix<double, 6, 3>::Zero();
  J_gyro.block<3, 3>(0, 0) = skew(imu_in_base_);
  J_gyro.block<3, 3>(3, 0).setIdentity();
  result.twist_covariance_base = J_twist * result.posterior.P * J_twist.transpose() +
      0.005 * J_gyro * J_gyro.transpose();
  return result;
}

} // namespace eskf_localizer
