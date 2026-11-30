#include <algorithm>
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
      wheel_model_(imu_in_base), last_tick_ns_(initial.x.stamp_ns)
{
  if (config_.period_ns <= 0 || config_.maximum_observation_age_ns <= 0 ||
      config_.age_covariance_gain_per_s < 0 ||
      !std::isfinite(config_.age_covariance_gain_per_s)) {
    throw std::invalid_argument("invalid periodic candidate configuration");
  }
  // FAR-LIO's delay-compensation FIFO spans one second. A slightly longer
  // replay horizon retains the original Header for the candidate's SE(3) delta.
  replay_.setHorizon(config_.maximum_observation_age_ns + 2 * config_.period_ns);
  adaptive_pose_variance_ = {0.25, 0.25, 0.25, 0.00030461741978670857,
                             0.00030461741978670857, 0.00030461741978670857};
}

ReplayResult PeriodicFusionCandidate::ingestImu(const ImuSample& sample)
{
  SensorEvent event;
  event.stamp_ns = sample.stamp_ns;
  event.id = nextId();
  event.data = sample;
  return replay_.ingest(event);
}

ReplayResult PeriodicFusionCandidate::ingestGnss(const GnssMeasurement& measurement)
{
  SensorEvent event;
  event.stamp_ns = measurement.stamp_ns;
  event.id = nextId();
  event.data = measurement;
  return replay_.ingest(event);
}

bool PeriodicFusionCandidate::cacheLidar(const LidarPoseMeasurement& pose,
                                         const std::array<double, 6>& variance)
{
  if (pose.stamp_ns <= 0 || !pose.p_base.allFinite() || !pose.R_base.allFinite() ||
      !std::all_of(variance.begin(), variance.end(),
                   [](double x) { return std::isfinite(x) && x > 0.; }) ||
      (lidar_ && pose.stamp_ns <= lidar_->pose.stamp_ns)) return false;
  // FAR-LIO lifts R on a validity transition, then lets it decay. The NDT
  // measured covariance remains the lower bound where available.
  if (!lidar_ || pose.stamp_ns - last_physical_lidar_ns_ > config_.maximum_observation_age_ns) {
    for (size_t i = 0; i < 3; ++i) adaptive_pose_variance_[i] = std::max(0.60, variance[i]);
    for (size_t i = 3; i < 6; ++i) adaptive_pose_variance_[i] = std::max(0.006, variance[i]);
  }
  lidar_ = LidarCache{pose, variance};
  last_physical_lidar_ns_ = pose.stamp_ns;
  return true;
}

bool PeriodicFusionCandidate::cacheOptical(const OpticalVelocityMeasurement& velocity)
{
  if (!optical_model_.valid(velocity) || (!velocity.use_x && !velocity.use_y) ||
      (optical_ && velocity.stamp_ns < optical_->stamp_ns)) return false;
  if (optical_ && velocity.stamp_ns == optical_->stamp_ns) {
    // The production arbiter may submit Kistler x and y as separate physical
    // events sharing a Header. Keep one cached physical observation per axis.
    if ((velocity.use_x && optical_->use_x) || (velocity.use_y && optical_->use_y)) return false;
    optical_->use_x |= velocity.use_x;
    optical_->use_y |= velocity.use_y;
    if (velocity.use_x) optical_->xy.x() = velocity.xy.x();
    if (velocity.use_y) optical_->xy.y() = velocity.xy.y();
  } else {
    optical_ = velocity;
  }
  if (velocity.use_x) wheel_.reset();
  return true;
}

bool PeriodicFusionCandidate::cacheWheel(const WheelVelocityMeasurement& velocity)
{
  if (!velocity.valid || !std::isfinite(velocity.speed_m_s) ||
      !std::isfinite(velocity.variance) || velocity.variance < 0 ||
      (wheel_ && velocity.stamp_ns <= wheel_->stamp_ns)) return false;
  wheel_ = velocity;
  // Preserve Kistler vy but prevent a stale selected Kistler vx from being
  // fused together with newly selected Wheel vx.
  if (optical_) {
    optical_->use_x = false;
    if (!optical_->use_y) optical_.reset();
  }
  return true;
}

void PeriodicFusionCandidate::reset(const Estimate& initial, const ImuSample& held)
{
  replay_.reset(initial, held);
  lidar_.reset();
  optical_.reset();
  wheel_.reset();
  last_tick_ns_ = initial.x.stamp_ns;
  last_physical_lidar_ns_ = 0;
  adaptive_pose_variance_ = {0.25, 0.25, 0.25, 0.00030461741978670857,
                             0.00030461741978670857, 0.00030461741978670857};
  // Event identities remain monotone across epochs to simplify provenance.
}

bool PeriodicFusionCandidate::statesFor(int64_t origin_ns, int64_t tick_ns,
                                        Estimate& origin, Estimate& tick,
                                        ImuSample& origin_imu, ImuSample& tick_imu) const
{
  if (origin_ns > tick_ns || tick_ns - origin_ns > config_.maximum_observation_age_ns) return false;
  return replay_.atAfterEvents(origin_ns, origin, &origin_imu) &&
         replay_.atAfterEvents(tick_ns, tick, &tick_imu);
}

PeriodicFusionCandidate::TickResult PeriodicFusionCandidate::tick(int64_t stamp_ns)
{
  TickResult result;
  if (stamp_ns != last_tick_ns_ + config_.period_ns ||
      stamp_ns > replay_.current().x.stamp_ns) return result;
  Estimate x_origin, x_tick;
  ImuSample imu_origin, imu_tick;
  // FAR's callback buffers all measurements before its predict/update. Form
  // every compensated value from the same pre-update replay history, then
  // submit the staged events. This avoids order-dependent compensation.
  std::vector<SensorEvent> pending;
  auto commit = [&](SensorEvent& event) {
    event.id = nextId();
    event.stamp_ns = stamp_ns;
    // The FAR reference node inflates pose covariance by age. Its 3D
    // velocity channel uses static R, so keep velocity R unscaled here.
    event.covariance_scale = std::holds_alternative<LidarPoseMeasurement>(event.data)
        ? 1.0 + config_.age_covariance_gain_per_s *
              (stamp_ns - event.physical_origin_stamp_ns) * 1e-9
        : 1.0;
    event.clip_residual = true;
    const ReplayResult update = replay_.ingest(event);
    if (update.accepted) {
      ++result.virtual_submissions;
      if (update.update.accepted) ++result.accepted_updates;
    }
  };
  if (lidar_ && statesFor(lidar_->pose.stamp_ns, stamp_ns,
                           x_origin, x_tick, imu_origin, imu_tick)) {
    const Eigen::Vector3d base_origin = x_origin.x.p - x_origin.x.R * imu_in_base_;
    const Eigen::Vector3d base_tick = x_tick.x.p - x_tick.x.R * imu_in_base_;
    auto virtual_pose = lidar_->pose;
    virtual_pose.p_base += base_tick - base_origin;
    virtual_pose.R_base = lidar_->pose.R_base * x_origin.x.R.transpose() * x_tick.x.R;
    virtual_pose.stamp_ns = stamp_ns;
    SensorEvent event;
    event.data = virtual_pose;
    event.physical_origin_stamp_ns = lidar_->pose.stamp_ns;
    event.covariance_diagonal.assign(adaptive_pose_variance_.begin(), adaptive_pose_variance_.end());
    pending.push_back(std::move(event));
    result.newest_lidar_origin_ns = lidar_->pose.stamp_ns;
    for (size_t i = 0; i < 6; ++i) {
      const double decay = i < 3 ? 0.0015 : 0.0003;
      adaptive_pose_variance_[i] = std::max(lidar_->variance[i], adaptive_pose_variance_[i] - decay);
    }
  }
  if (optical_ && statesFor(optical_->stamp_ns, stamp_ns,
                             x_origin, x_tick, imu_origin, imu_tick)) {
    auto virtual_speed = *optical_;
    const auto before = optical_model_.linearize(x_origin.x, imu_origin.omega, virtual_speed);
    const auto after = optical_model_.linearize(x_tick.x, imu_tick.omega, virtual_speed);
    const Eigen::VectorXd delta = before.residual - after.residual;
    if (virtual_speed.use_x) virtual_speed.xy.x() += delta[0];
    if (virtual_speed.use_y) virtual_speed.xy.y() += delta[virtual_speed.use_x ? 1 : 0];
    virtual_speed.stamp_ns = stamp_ns;
    SensorEvent event;
    event.data = virtual_speed;
    event.physical_origin_stamp_ns = optical_->stamp_ns;
    pending.push_back(std::move(event));
  }
  if (wheel_ && statesFor(wheel_->stamp_ns, stamp_ns,
                           x_origin, x_tick, imu_origin, imu_tick)) {
    auto virtual_speed = *wheel_;
    const auto before = wheel_model_.linearize(x_origin.x, imu_origin.omega, virtual_speed);
    const auto after = wheel_model_.linearize(x_tick.x, imu_tick.omega, virtual_speed);
    virtual_speed.speed_m_s += before.residual[0] - after.residual[0];
    virtual_speed.stamp_ns = stamp_ns;
    SensorEvent event;
    event.data = virtual_speed;
    event.physical_origin_stamp_ns = wheel_->stamp_ns;
    pending.push_back(std::move(event));
  }
  for (auto& event : pending) commit(event);
  last_tick_ns_ = stamp_ns;
  result.advanced = true;
  result.output_stamp_ns = stamp_ns;
  ImuSample held;
  replay_.atAfterEvents(stamp_ns, result.posterior, &held);
  const auto& x = result.posterior.x;
  result.p_base_map = x.p - x.R * imu_in_base_;
  result.R_base_map = x.R;
  result.omega_body = held.omega - x.bg;
  const Eigen::Vector3d lever_motion = result.omega_body.cross(imu_in_base_);
  result.v_base_map = x.v - x.R * lever_motion;
  Eigen::Matrix<double, 6, 15> J_pose = Eigen::Matrix<double, 6, 15>::Zero();
  J_pose.block<3, 3>(0, 0).setIdentity();
  J_pose.block<3, 3>(0, 6) = x.R * skew(imu_in_base_);
  J_pose.block<3, 3>(3, 6).setIdentity();
  result.pose_covariance_base = J_pose * result.posterior.P * J_pose.transpose();
  Eigen::Matrix<double, 3, 15> J_velocity = Eigen::Matrix<double, 3, 15>::Zero();
  J_velocity.block<3, 3>(0, 3).setIdentity();
  J_velocity.block<3, 3>(0, 6) = x.R * skew(lever_motion);
  J_velocity.block<3, 3>(0, 9) = -x.R * skew(imu_in_base_);
  result.velocity_covariance_base_map = J_velocity * result.posterior.P * J_velocity.transpose();
  return result;
}

} // namespace eskf_localizer
