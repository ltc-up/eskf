#include <algorithm>
#include <cmath>
#include <limits>

#include <Eigen/Cholesky>

#include "eskf_localizer/estimation/delayed_replay.hpp"


namespace eskf_localizer {

namespace {
constexpr size_t kMaxBufferedEvents = 10000;
constexpr double kMaxKistlerResidualMps = 5.0;

double directionalDistance(const Eigen::VectorXd& residual,
                           const std::vector<double>& bound_diagonal)
{
  double squared = 0.;
  for (Eigen::Index i = 0; i < residual.size(); ++i) {
    squared += residual[i] * residual[i] / bound_diagonal[static_cast<size_t>(i)];
  }
  return std::sqrt(squared);
}

using RearModel = DelayedReplay::RearModel;

bool advanceWithHeld(Estimate& estimate,
                     const ImuSample& held,
                     int64_t target_ns,
                     const ImuNoise& noise,
                     std::string& reason, const LowSpeedGate& gate,
                     RearModel model, double sigma, const Eigen::Vector3d& lever)
{
  if (target_ns < estimate.x.stamp_ns) {
    reason = "LATE";
    return false;
  }
  const double dt = (target_ns - estimate.x.stamp_ns) * 1e-9;
  if (dt == 0.0) {
    return true;
  }
  const double held_age = (target_ns - held.stamp_ns) * 1e-9;
  const double max_step = noise.max_interval_s;
  if (!(max_step > 0.0) || !std::isfinite(max_step) || held_age > 2.0 * max_step) {
    reason = "IMU_INTERVAL";
    return false;
  }
  const size_t steps = static_cast<size_t>(std::ceil(dt / max_step));
  const double step_dt = dt / static_cast<double>(steps);
  for (size_t i = 0; i < steps; ++i) {
    const bool kinematic = model == RearModel::Kinematic;
    const bool active = (kinematic || model == RearModel::Vehicle) &&
                        gate.vehicleActive(estimate.x.stamp_ns) &&
                        std::abs(held.omega.z() - estimate.x.bg.z()) <= .14 &&
                        estimate.x.v.norm() <= 8.;
    if (!(active ? (kinematic ? propagateKinematic(estimate, held, step_dt, noise, lever, sigma, &reason) : propagateRear(estimate, held, step_dt, noise, lever, sigma, &reason))
                 : propagate(estimate, held, step_dt, noise, &reason))) {
      return false;
    }
  }
  estimate.x.stamp_ns = target_ns;
  return true;
}
} // namespace

/**
 * @brief Bind replay history to fixed noise, state reference and sensor lever arms.
 * @param e Initial checkpoint state.
 * @param held IMU value held at the checkpoint time.
 * @param noise Frozen process-noise configuration.
 * @param imu_in_base IMU origin in base_link coordinates, metres.
 * @param gnss_in_imu GNSS antenna in IMU coordinates, metres.
 * @param optical_in_imu Kistler point in IMU coordinates, metres.
 * @param R_imu_optical Rotation from Kistler axes into IMU axes.
 */
DelayedReplay::DelayedReplay(const Estimate& e,
                             const ImuSample& held,
                             const ImuNoise& noise,
                             const Eigen::Vector3d& imu_in_base,
                             const Eigen::Vector3d& gnss_in_imu,
                             const Eigen::Vector3d& optical_in_imu,
                             const Eigen::Matrix3d& R_imu_optical)
    : base_{e, held, {}}, noise_(noise), lidar_(imu_in_base), gnss_(gnss_in_imu),
      optical_(optical_in_imu, R_imu_optical), wheel_(imu_in_base),
      imu_offset_(imu_in_base), optical_offset_(imu_in_base + optical_in_imu)
{
}

/** @brief Clear events, snapshots and duplicate identities at a new initialization. */
void DelayedReplay::reset(const Estimate& e, const ImuSample& held)
{
  base_ = {e, held, {}};
  events_.clear();
  snapshots_.clear();
  decisions_.clear();
  seen_.clear();
}

void DelayedReplay::configureStationary(const StationaryConfig& config)
{
  if (!events_.empty()) {
    throw std::logic_error("stationary policy requires empty replay epoch");
  }
  std::string why;
  if (!config.valid(&why)) {
    throw std::invalid_argument("stationary config: " + why);
  }
  if (config.enabled && rear_model_ == RearModel::DirectionalContact)
    throw std::invalid_argument("directional contact excludes stationary policies");
  const auto& lidar_config = lidar_manager_.config();
  const bool reduced_pose =
      lidar_config.reduced();
  const bool stationary_ndt_policy =
      config.ndt_horizontal_variance_scale > 1.0 ||
      config.creep_ndt_lateral_variance_scale > 1.0 || config.first_zupt_half_information;
  if (stationary_ndt_policy &&
      lidar_config.mode != LidarObservationManager::Mode::LegacyFixed) {
    throw std::invalid_argument("stationary NDT scale requires legacy_fixed lidar mode");
  }
  if (stationary_ndt_policy && reduced_pose) {
    throw std::invalid_argument(
        "stationary NDT scale is unsupported with reduced_pose lidar observation");
  }
  if (config.enabled && config.lidar_isolation) {
    if (lidar_config.mode != LidarObservationManager::Mode::LegacyFixed) {
      throw std::invalid_argument("stationary lidar isolation requires legacy_fixed lidar mode");
    }
    if (reduced_pose) {
      throw std::invalid_argument(
          "stationary lidar isolation is unsupported with reduced_pose lidar observation");
    }
  }
  stationary_config_ = config;
}

void DelayedReplay::configureHandoff(const RadarHandoffConfig& config)
{
  if (!events_.empty()) {
    throw std::logic_error("Radar handoff requires empty replay epoch");
  }
  std::string why;
  if (!config.valid(&why)) {
    throw std::invalid_argument("Radar handoff config: " + why);
  }
  if (config.mode != RadarHandoffMode::Off &&
      !(directional_map_ && !stationary_config_.enabled && config.mode == RadarHandoffMode::Decoupled) &&
      (!stationary_config_.enabled || !stationary_config_.strict_radar_stop)) {
    throw std::invalid_argument("Radar handoff requires strict stationary stop");
  }
  if (stationary_config_.soft_zupt && config.mode != RadarHandoffMode::Decoupled) {
    throw std::invalid_argument("soft ZUPT requires decoupled Radar handoff");
  }
  handoff_config_ = config;
}

/** @brief Ensure IMU samples precede measurements when Header times are equal. */
int DelayedReplay::priority(const EventData& d) const
{
  return std::holds_alternative<ImuSample>(d) ? 0 :
      std::holds_alternative<RadarLateralMeasurement>(d) ? 2 : 1;
}

/**
 * @brief Propagate a snapshot to one event and apply its observation-specific checks.
 * @param s Mutable replay snapshot containing nominal estimate and held IMU sample.
 * @param e Event ordered by its sensor Header time.
 * @param reason Propagation, physical-gate or observation result.
 * @return False for a late event or failed propagation; gated observations still advance time.
 */
bool DelayedReplay::step(Snapshot& s,
                         const SensorEvent& e,
                         std::string& reason,
                         UpdateResult* update,
                         ObservationUpdateTrace* update_trace) const
{
  reason.clear();
  if (update_trace) {
    update_trace->held_imu_stamp_ns = s.held.stamp_ns;
  }
  if (e.stamp_ns < s.estimate.x.stamp_ns) {
    reason = "LATE";
    return false;
  }
  const double gravity_norm = noise_.gravity_map_m_s2.norm();
  const bool was_static = stationary_config_.enabled &&
                          s.stationary.state() == StationaryState::INERTIALLY_STATIC;
  if (was_static) {
    if (!stationaryPropagate(s.estimate, e.stamp_ns, noise_, stationary_config_, &reason)) {
      return false;
    }
  } else if (!advanceWithHeld(s.estimate, s.held, e.stamp_ns, noise_, reason, s.rear,
                              rear_model_, rear_stddev_mps_, imu_offset_)) {
    return false;
  }
  if (handoff_config_.mode != RadarHandoffMode::Off) {
    while (!s.handoff.motion.empty() &&
           s.handoff.motion.front().stamp_ns < e.stamp_ns - 500000000LL) {
      s.handoff.motion.pop_front();
    }
    if (s.handoff.motion.empty() || s.handoff.motion.back().stamp_ns < e.stamp_ns) {
      s.handoff.motion.push_back(
          {e.stamp_ns, s.estimate.x.p - s.estimate.x.R * imu_offset_});
    }
  }
  if (auto p = std::get_if<ImuSample>(&e.data)) {
    const ImuSample previous_held = s.held;
    s.held = *p;
    UpdateResult stationary_update;
    bool stationary_attempted = false;
    if (stationary_config_.enabled) {
      s.stationary.observeImu(*p, stationary_config_);
      s.stationary.evaluate(e.stamp_ns, stationary_config_, gravity_norm);
      if (s.stationary.staticUpdateActive()) {
        const double dt = previous_held.stamp_ns >= 0 && e.stamp_ns > previous_held.stamp_ns
                              ? (e.stamp_ns - previous_held.stamp_ns) * 1e-9
                              : 0.0;
        if (dt > 0.0 && noise_.max_interval_s > 0.0 && dt <= 2.0 * noise_.max_interval_s) {
          const auto observation = stationaryInertialObservation(
              s.estimate.x, *p, noise_, dt, stationary_config_);
          auto r = josephUpdate(s.estimate, observation);
          if (r.accepted) {
            s.stationary.noteStaticApplied(e.stamp_ns);
          } else {
            s.stationary.noteStaticRejected(e.stamp_ns);
          }
          stationary_update = std::move(r);
          stationary_attempted = true;
        }
      }
      if (s.stationary.zuptDue(e.stamp_ns, stationary_config_)) {
        auto observation =
            rearAxleHorizontalZupt(s.estimate.x, p->omega, imu_offset_, stationary_config_);
        const bool first = s.stationary.firstZuptInLock();
        const bool half = stationary_config_.first_zupt_half_information && first;
        const Estimate before_zupt = s.estimate;
        UpdateResult base;
        if (half) {
          Estimate probe = s.estimate;
          base = josephUpdate(probe, observation);
          if (base.accepted) {
            const Eigen::MatrixXd S = observation.H * s.estimate.P * observation.H.transpose() +
                                      observation.R;
            observation.R += S;
            observation.nis_limit = 0.;
          }
        }
        // Do not use stationary_attempted here: a separate static inertial
        // update may already have run and must not suppress the legacy ZUPT.
        auto r = half && !base.accepted ? base : josephUpdate(s.estimate, observation);
        if (r.accepted) {
          if (first) {
            const Eigen::Vector3d dp =
                (s.estimate.x.p - s.estimate.x.R * imu_offset_) -
                (before_zupt.x.p - before_zupt.x.R * imu_offset_);
            s.stationary.noteFirstZupt(e.stamp_ns, half, half ? base.nis : r.nis,
                                       r.nis, dp);
          }
          s.stationary.noteZuptApplied(e.stamp_ns);
        } else {
          s.stationary.noteZuptRejected(e.stamp_ns);
        }
        if (half) {
          r.raw_nis = base.nis;
          r.gate_measurement_covariance = base.measurement_covariance;
        }
        stationary_update = std::move(r);
        stationary_attempted = true;
      }
      if (stationary_config_.soft_zupt &&
          handoff_config_.mode != RadarHandoffMode::Off) {
        const bool soft = !stationary_attempted && !s.stationary.zuptActive() &&
                          s.stationary.softZuptActive();
        if (!soft) {
          s.handoff.last_soft_zupt_ns = -1;
        } else if (s.handoff.last_soft_zupt_ns < 0 || e.stamp_ns < s.handoff.last_soft_zupt_ns ||
                   e.stamp_ns - s.handoff.last_soft_zupt_ns >= stationary_config_.zupt_interval_ns) {
          auto observation =
              rearAxleHorizontalZupt(s.estimate.x, p->omega, imu_offset_, stationary_config_);
          observation.source = "SOFT_ZUPT";
          observation.R = Eigen::MatrixXd::Identity(2, 2) * 0.0025;
          observation.nis_limit = stationary_config_.zupt_nis_limit;
          auto sr = josephUpdate(s.estimate, observation);
          if (sr.accepted) {
            s.handoff.last_soft_zupt_ns = e.stamp_ns;
            stationary_update = std::move(sr);
            stationary_attempted = true;
          } else {
            s.handoff.last_soft_zupt_ns = -1;
          }
        }
      }
      if (update && stationary_attempted) {
        *update = stationary_update;
      }
    }
    const bool zupt_active = stationary_config_.enabled && s.stationary.zuptActive();
    if (rear_model_ == RearModel::DirectionalContact) {
      // Always propagate the held IMU. A rolling prior is a separate, finite
      // information update, vetoed before fusion by evidence of side motion.
      const auto& x = s.estimate.x;
      const Eigen::Vector3d w = p->omega - x.bg;
      const Eigen::Vector3d v = x.R.transpose() * x.v;
      const double vy = (v - w.cross(imu_offset_)).y();
      const double ay = (p->force - x.ba + x.R.transpose() * noise_.gravity_map_m_s2 -
                         w.cross(v)).y();
      // Compare with the start of this qualification run. Adjacent differences
      // alone miss smooth ramps and change with the IMU sampling frequency.
      if (!s.rear.ready) s.rear.lateral_force_reference = p->force.y();
      const bool transient = std::abs(p->force.y() - s.rear.lateral_force_reference) > .04;
      s.rear.directionalTick(e.stamp_ns, w.z(), vy, ay, transient);
      const bool fresh_radar = directional_map_ &&
          DirectionalMapGate::fresh(e.stamp_ns,s.radar_y_ns,100000000);
      if (s.rear.priorDue(e.stamp_ns) && !fresh_radar) {
        s.rear.last = e.stamp_ns;
        const auto prior = rearConstraint(x, p->omega, imu_offset_, .02);
        if (josephUpdate(s.estimate, prior).accepted) ++s.rear.applied;
      }
    } else if (rear_model_ == RearModel::Vehicle || rear_model_ == RearModel::Kinematic) {
      s.rear.vehicleTick(e.stamp_ns, p->omega.z() - s.estimate.x.bg.z());
    } else if (rear_model_ == RearModel::SoftNHC && !zupt_active &&
        s.rear.tick(e.stamp_ns, p->omega.z() - s.estimate.x.bg.z(), independent_nhc_)) {
      const auto observation =
          rearConstraint(s.estimate.x, p->omega, imu_offset_, rear_stddev_mps_);
      if (josephUpdate(s.estimate, observation).accepted) ++s.rear.applied;
    }
    if (directional_map_) {
      const bool rolling = s.rear.directionalActive(e.stamp_ns) &&
          DirectionalMapGate::fresh(e.stamp_ns,s.rear.last,75000000);
      s.map_gate.tick(e.stamp_ns,p->omega,p->force,gravity_norm,rolling);
    }
    return true;
  }
  LinearizedObservation o;
  uint8_t velocity_axes = 0;
  const auto& lidar_config = lidar_manager_.config();
  const bool lidar_reduced_pose =
      lidar_config.mode == LidarObservationManager::Mode::LegacyFixed &&
      lidar_config.reduced();
  Eigen::MatrixXd lidar_projection = Eigen::Matrix<double, 6, 6>::Identity();
  Eigen::MatrixXd lidar_base_R;
  double lidar_full_reference_nis = std::numeric_limits<double>::quiet_NaN();
  bool lidar_full_physical_gate_pass = false;
  if (auto p = std::get_if<LidarPoseMeasurement>(&e.data)) {
    if (lidar_reduced_pose &&
        (e.robust_mode != SensorEvent::RobustMode::None ||
         e.covariance_scale != 1.0 || e.gate_covariance_scale != 1.0 ||
         !e.covariance_diagonal.empty() || !e.gate_covariance_diagonal.empty() ||
         !e.robust_bound_diagonal.empty())) {
      reason = "LIDAR_XYZ_YAW_RESEARCH_CONTROLS_UNSUPPORTED";
      if (update) {
        UpdateResult rejected;
        rejected.reason = "XYZ_YAW_RESEARCH_CONTROLS_UNSUPPORTED";
        rejected.quality = "UNASSESSED_LEGACY";
        rejected.quality_reason = "LEGACY_FIXED";
        rejected.fusion_state = "LEGACY";
        rejected.observation_dimension = 0;
        if (p->input_covariance) {
          rejected.input_measurement_covariance = *p->input_covariance;
        }
        *update = std::move(rejected);
      }
      return true;
    }
    if ((stationary_config_.ndt_horizontal_variance_scale > 1.0 ||
         stationary_config_.creep_ndt_lateral_variance_scale > 1.0) &&
        e.robust_mode != SensorEvent::RobustMode::None) {
      reason = "STATIONARY_NDT_ROBUST_MODE_CONFLICT";
      return true;
    }
    if (stationary_config_.enabled) {
      s.stationary.observeLidarRaw(e.stamp_ns, p->p_base.head<2>());
      s.stationary.evaluate(e.stamp_ns, stationary_config_, gravity_norm);
    }
    if (lidar_config.mode != LidarObservationManager::Mode::LegacyFixed) {
      // Production policy ignores all virtual/robust research event controls.
      const auto before = s.estimate;
      auto r = lidar_manager_.update(s.estimate, *p, lidar_, s.lidar_state);
      if (rear_stddev_mps_ > 0. && r.accepted) s.rear.scan(e.stamp_ns, p->p_base.head<2>());
      if (r.accepted && stationary_config_.enabled) {
        s.stationary.observeLidarAccepted(e.stamp_ns, p->p_base.head<2>(), stationary_config_);
        s.stationary.evaluate(e.stamp_ns, stationary_config_, gravity_norm);
      }
      if (update) {
        *update = r;
      }
      if (update_trace) {
        update_trace->available = true;
        update_trace->before = before;
        update_trace->after = s.estimate;
        update_trace->observation = lidar_.linearize(before.x, *p);
        update_trace->observation.R = r.measurement_covariance;
        if (r.reliable_projection.rows() > 0) {
          const auto A = r.reliable_projection;
          update_trace->observation.residual = A * update_trace->observation.residual.eval();
          update_trace->observation.H = A * update_trace->observation.H.eval();
        }
      }
      reason = "LIDAR:" + r.reason;
      return true;
    }
    LidarPoseMeasurement effective = *p;
    if (lidar_reduced_pose) {
      lidar_config.selectChart(effective);
      lidar_projection = lidar_config.reducedProjection();
      const auto full = lidar_.linearize(s.estimate.x, effective);
      lidar_base_R = full.R;
      o.source = "LIDAR";
      o.residual = lidar_projection * full.residual;
      o.H = lidar_projection * full.H;
      o.R = lidar_projection * full.R * lidar_projection.transpose();
      o.nis_limit = LidarObservationManager::nisGate(lidar_projection.rows());
      o.capture_update_matrices = lidar_config.capture_update_matrices;
      LidarPoseMeasurement full_z = *p;
      full_z.horizontal_yaw_only = full_z.euler_zyx = false;
      const auto full6 = lidar_.linearize(s.estimate.x, full_z);
      const Eigen::MatrixXd fullS = full6.H * s.estimate.P * full6.H.transpose() + full6.R;
      Eigen::LDLT<Eigen::MatrixXd> full_ldlt(fullS);
      if (full_ldlt.info() == Eigen::Success && (full_ldlt.vectorD().array() > 0.).all()) {
        lidar_full_reference_nis = full6.residual.dot(full_ldlt.solve(full6.residual));
      }
      lidar_full_physical_gate_pass = lidar_.physicalGate(s.estimate.x, full_z);
    } else {
      o = lidar_.linearize(s.estimate.x, effective);
      o.capture_update_matrices = lidar_config.capture_update_matrices;
    }
    const bool physical_gate_pass = lidar_reduced_pose
        ? lidar_.physicalGate(s.estimate.x, effective, lidar_projection)
        : lidar_.physicalGate(s.estimate.x, effective);
    if (!physical_gate_pass) {
      if (directional_map_) s.map_gate.rejectScan();
      if (update) {
        UpdateResult raw;
        raw.reason = "PHYSICAL_GATE";
        raw.quality = "UNASSESSED_LEGACY";
        raw.quality_reason = "LEGACY_FIXED";
        raw.fusion_state = "LEGACY";
        raw.raw_innovation = raw.innovation = o.residual;
        raw.measurement_covariance = o.R;
        raw.base_measurement_covariance = lidar_reduced_pose ? lidar_base_R : Eigen::MatrixXd(o.R);
        raw.gate_measurement_covariance = o.R;
        raw.nis_limit = o.nis_limit;
        raw.projected_state_covariance = o.H * s.estimate.P * o.H.transpose();
        raw.innovation_covariance = raw.projected_state_covariance + o.R;
        if (o.capture_update_matrices) {
          raw.prior_state_covariance = s.estimate.P;
          raw.observation_jacobian = o.H;
        }
        raw.nis = raw.raw_nis = o.residual.dot(raw.innovation_covariance.ldlt().solve(o.residual));
        if (lidar_reduced_pose) {
          raw.raw_model_nis = raw.nis;
          raw.full_reference_nis = lidar_full_reference_nis;
          raw.full_physical_gate_pass = lidar_full_physical_gate_pass;
          raw.reliable_projection = lidar_projection;
          raw.observation_dimension = lidar_projection.rows();
        } else {
          raw.reliable_projection = Eigen::Matrix<double, 6, 6>::Identity();
          raw.observation_dimension = 6;
        }
        if (p->input_covariance) {
          raw.input_measurement_covariance = *p->input_covariance;
        }
        *update = std::move(raw);
      }
      reason = "LIDAR_PHYSICAL_GATE";
      return true;
    }
    if (stationary_config_.enabled && stationary_config_.lidar_isolation &&
        s.stationary.zuptActive()) {
      s.stationary.observeLidarAccepted(e.stamp_ns, p->p_base.head<2>(), stationary_config_);
      s.stationary.evaluate(e.stamp_ns, stationary_config_, gravity_norm);
      reason = "LIDAR_STATIONARY_ISOLATED";
      if (update) {
        UpdateResult isolated;
        isolated.reason = "STATIONARY_ISOLATED";
        isolated.raw_innovation = isolated.innovation = o.residual;
        isolated.measurement_covariance = isolated.base_measurement_covariance = o.R;
        isolated.gate_measurement_covariance = o.R;
        isolated.nis_limit = o.nis_limit;
        isolated.projected_state_covariance = o.H * s.estimate.P * o.H.transpose();
        isolated.innovation_covariance = isolated.projected_state_covariance + o.R;
        isolated.observation_dimension = 6;
        *update = std::move(isolated);
      }
      return true;
    }
  } else if (auto p = std::get_if<GnssMeasurement>(&e.data)) {
    if (!gnss_.valid(*p)) {
      reason = "GNSS_UNAVAILABLE";
      return true;
    }
    o = gnss_.linearize(s.estimate.x, *p, s.held.omega);
  } else if (auto p = std::get_if<OpticalVelocityMeasurement>(&e.data)) {
    const bool optical_valid = optical_.valid(*p);
    if (handoff_config_.mode != RadarHandoffMode::Off) {
      s.handoff.kistler_seen = true;
      s.handoff.kistler_stamp_ns = e.stamp_ns;
      s.handoff.kistler_valid = optical_valid;
      s.handoff.kistler_use_y = optical_valid && p->use_y;
    }
    if (stationary_config_.enabled) {
      s.stationary.observeKistler(
          e.stamp_ns, optical_valid && p->use_x && p->use_y,
          optical_valid ? p->xy.norm() : std::numeric_limits<double>::quiet_NaN(),
          stationary_config_);
      s.stationary.evaluate(e.stamp_ns, stationary_config_, gravity_norm);
    }
    if (!optical_valid) {
      reason = "KISTLER_INVALID";
      return true;
    }
    OpticalVelocityMeasurement masked = *p;
    if (s.velocity_x_owner_ns == e.stamp_ns) masked.use_x = false;
    if (!masked.use_x && !masked.use_y) {
      reason = "VELOCITY_X_ALREADY_FUSED";
      return true;
    }
    if (!directional_map_ && handoff_config_.mode != RadarHandoffMode::Off && masked.use_y &&
        !s.stationary.zuptActive() && s.ownership.radarOwnsVy(e.stamp_ns)) {
      masked.use_y = false;
      if (!masked.use_x) {
        reason = "KISTLER_Y_RADAR_OWNER";
        return true;
      }
    }
    velocity_axes = (masked.use_x ? 1 : 0) | (masked.use_y ? 2 : 0);
    o = optical_.linearize(s.estimate.x, s.held.omega, masked);
    if (rear_model_ == RearModel::DirectionalContact && directional_sim_zero_bin_) {
      if (masked.use_x && masked.xy.x() == 0.) o.R(0,0) += .01 * .01 / 3.;
      if (masked.use_y && masked.xy.y() == 0.) o.R(o.R.rows()-1,o.R.cols()-1) += .01 * .01 / 3.;
    }
    // This physical residual bound precedes the statistical NIS test.
    if (o.residual.cwiseAbs().maxCoeff() > kMaxKistlerResidualMps) {
      reason = "OPTICAL_SPEED_MISMATCH";
      return true;
    }
  } else if (auto p = std::get_if<WheelVelocityMeasurement>(&e.data)) {
    if (directional_map_) {
      s.map_gate.observeWheel(e.stamp_ns,p->speed_m_s,p->valid?p->raw_max_mps:
          std::numeric_limits<double>::quiet_NaN());
    }
    if (handoff_config_.mode != RadarHandoffMode::Off) {
      s.handoff.wheel_present = true;
      s.handoff.wheel_stamp_ns = e.stamp_ns;
      s.handoff.wheel_median_mps = p->raw_median_mps;
      s.handoff.wheel_max_mps = p->raw_max_mps;
    }
    if (stationary_config_.enabled) {
      const bool raw_valid = p->valid && std::isfinite(p->speed_m_s) &&
                             std::isfinite(p->variance) && p->variance >= 0.;
      const bool semantic_valid = raw_valid &&
          (stationary_config_.strict_radar_stop ||
           wheel_.valid(s.estimate.x, s.held.omega, *p));
      s.stationary.observeWheel(
          e.stamp_ns, p->speed_m_s, raw_valid, semantic_valid, stationary_config_);
      s.stationary.evaluate(e.stamp_ns, stationary_config_, gravity_norm);
    }
    if (s.ownership.wheelRadarOnly(e.stamp_ns) &&
        std::abs(p->speed_m_s) <= .8 && s.estimate.x.v.norm() <= 1.) {
      reason = "WHEEL_RADAR_ONLY";
      return true;
    }
    if (!wheel_.valid(s.estimate.x, s.held.omega, *p)) {
      reason = "WHEEL_INVALID";
      return true;
    }
    if (s.velocity_x_owner_ns == e.stamp_ns) {
      reason = "VELOCITY_X_ALREADY_FUSED";
      return true;
    }
    velocity_axes = 1;
    o = wheel_.linearize(s.estimate.x, s.held.omega, *p);
    // SIM unsigned CAN zero bin: symmetric signed uncertainty, no sign inference.
    if (rear_model_ == RearModel::DirectionalContact && directional_sim_zero_bin_ && p->speed_m_s == 0.)
      o.R(0,0) += .00775 * .00775 / 3.;
  } else if (auto p = std::get_if<RadarLateralMeasurement>(&e.data)) {
    if (rear_model_ == RearModel::DirectionalContact && !directional_map_) {
      reason = "RADAR_INVALID";
      return true;
    }
    if (stationary_config_.enabled) {
      bool radar_valid = false;
      bool complete = false;
      double speed = std::numeric_limits<double>::quiet_NaN();
      if (p->research) {
        const auto& z = *p->research;
        if (z.policy.valid() && z.velocity.allFinite() && p->stamp_ns == e.stamp_ns &&
            z.axes >= 1 && z.axes <= 3) {
          radar_valid = true;
          speed = z.velocity.norm();
          complete = (z.axes & 3) == 3;
        }
      } else if (p->stamp_ns == e.stamp_ns && std::isfinite(p->vy_mps)) {
        radar_valid = true;
        speed = std::abs(p->vy_mps);
      }
      if (!p->research && p->planar_evidence_valid && p->stamp_ns == e.stamp_ns &&
          p->planar_evidence_mps.allFinite()) {
        radar_valid = true;
        complete = true;
        speed = p->planar_evidence_mps.norm();
      }
      s.stationary.observeRadar(
          e.stamp_ns, radar_valid, complete, speed, stationary_config_,
          p->evidence_available_ns);
      s.stationary.evaluate(e.stamp_ns, stationary_config_, gravity_norm);
    }
    if (directional_map_ && (p->research || DirectionalMapGate::fresh(
          e.stamp_ns,s.radar_last_kistler_y_ns,100000000))) {
      reason = "RADAR_KISTLER_PRIORITY";
      return true;
    }
    const bool handoff_r0 = handoff_config_.mode != RadarHandoffMode::Off && !p->research &&
                            p->quality_points && p->stamp_ns == e.stamp_ns;
    if (handoff_r0) {
      const auto cfg = handoff_config_;
      auto reset_all = [&]() {
        s.handoff.continuity_until_ns = 0;
        s.handoff.strong_ready = false;
        s.handoff.consecutive = 0;
        s.handoff.ramp_index = 0;
        s.handoff.qualification_invalidated = true;
        s.ownership.vy_owner = VyOwner::None;
        s.ownership.vy_valid_until_ns = 0;
      };
      if (s.stationary.zuptActive() ||
          (p->suppress_vy_while_stopped && s.stationary.zuptActive())) {
        reset_all();
        s.handoff.conflict = false;
        reason = "RADAR_EVIDENCE_ONLY";
        return true;
      }
      const auto& pts = *p->quality_points;
      const auto fit = fitRadarFa24R0(pts);
      const auto t = e.stamp_ns;
      const auto v_base = (s.estimate.x.R.transpose() * s.estimate.x.v -
                           (s.held.omega - s.estimate.x.bg).cross(imu_offset_)).eval();
      bool structural = fit.axes == 3 && fit.motion.head<2>().allFinite() &&
                        p->stamp_ns == t && s.held.stamp_ns <= t &&
                        t - s.held.stamp_ns <= 30000000LL && rear_stddev_mps_ <= 0. &&
                        s.handoff.wheel_present && s.handoff.wheel_stamp_ns > 0 &&
                        s.handoff.wheel_stamp_ns <= t &&
                        t - s.handoff.wheel_stamp_ns <= cfg.wheel_freshness_ns &&
                        std::isfinite(s.handoff.wheel_median_mps) &&
                        std::isfinite(s.handoff.wheel_max_mps) &&
                        s.handoff.wheel_max_mps <= .8 &&
                        v_base.head<2>().norm() <= 1. &&
                        fit.motion.head<2>().norm() <= 1. && std::abs(fit.motion.y()) <= .5;
      double displacement_speed = std::numeric_limits<double>::quiet_NaN();
      if (structural) {
        const auto target = t - 200000000LL;
        const RadarHandoffMotionPoint* nearest = nullptr;
        int64_t best = INT64_MAX;
        for (const auto& m : s.handoff.motion) {
          if (m.stamp_ns > t) break;
          const int64_t d = std::abs(m.stamp_ns - target);
          if (d < best) { best = d; nearest = &m; }
        }
        if (!nearest || best > 60000000LL || nearest->stamp_ns >= t) {
          structural = false;
        } else {
          const auto p_now = (s.estimate.x.p - s.estimate.x.R * imu_offset_).eval();
          const double dt = (t - nearest->stamp_ns) * 1e-9;
          displacement_speed = (p_now - nearest->p_base).head<2>().norm() / dt;
          if (!(std::isfinite(displacement_speed) && displacement_speed <= 1.)) structural = false;
        }
      }
      if (!structural) {
        reset_all();
        reason = "RADAR_HANDOFF_STRUCTURAL_REJECT";
        return true;
      }
      // Expire source/ownership tickets explicitly at physical time.
      if (s.handoff.continuity_until_ns > 0 && t > s.handoff.continuity_until_ns) {
        s.handoff.continuity_until_ns = 0;
        s.handoff.strong_ready = false;
        s.handoff.consecutive = 0;
        s.handoff.ramp_index = 0;
        s.handoff.qualification_invalidated = true;
        s.ownership.vy_owner = VyOwner::None;
        s.ownership.vy_valid_until_ns = 0;
      }
      const auto diag = fitRadarFa24R0Gyro(pts, s.held.omega.z());
      const bool consistent =
          diag.ok && std::abs(diag.velocity.y() - fit.motion.y()) <= cfg.direction_budget_mps;
      const bool fa49 = cfg.mode == RadarHandoffMode::Fa49Control;
      double variance = cfg.conservative_variance;
      bool accept = true;
      bool conflict_hold = false;
      if (consistent) {
        const bool fresh_seq = !s.handoff.qualification_invalidated &&
                               s.handoff.last_consistent_ns > 0 &&
                               t > s.handoff.last_consistent_ns &&
                               t - s.handoff.last_consistent_ns <= cfg.continuity_ns;
        if (!fresh_seq) s.handoff.consecutive = 0;
        s.handoff.consecutive = std::min(100, s.handoff.consecutive + 1);
        s.handoff.last_consistent_ns = t;
        s.handoff.last_good_ns = t;
        s.handoff.qualification_invalidated = false;
        s.handoff.conflict = false;
        s.handoff.strong_ready = s.handoff.consecutive >= cfg.ready_scans;
        s.handoff.continuity_until_ns = t + cfg.continuity_ns;
        s.ownership.vy_owner = VyOwner::Radar;
        s.ownership.vy_valid_until_ns = s.handoff.continuity_until_ns;
        if (fa49) {
          if (s.handoff.strong_ready) {
            const int denom = std::max(1, cfg.ramp_scans);
            const int slot = std::min(cfg.ramp_scans,
                                      s.handoff.consecutive - (cfg.ready_scans - 1));
            variance = cfg.strong_variance * denom / double(std::max(1, slot));
            variance = std::max(cfg.strong_variance, variance);
          }
        } else if (cfg.continuous_weight) {
          const double span = double(cfg.ready_scans + cfg.ramp_scans - 2);
          const double u = span > 0. ? std::clamp((s.handoff.consecutive - 1) / span, 0., 1.) : 1.;
          const double alpha = u * u * (3. - 2. * u);
          variance = cfg.conservative_variance +
                     (cfg.strong_variance - cfg.conservative_variance) * alpha;
        } else {
          variance = s.handoff.strong_ready ? cfg.strong_variance : cfg.conservative_variance;
        }
        variance = std::max(cfg.strong_variance, variance);
        s.handoff.ramp_index = s.handoff.consecutive;
      } else if (fa49) {
        const bool hold = s.handoff.strong_ready && s.handoff.last_good_ns > 0 &&
                          t > s.handoff.last_good_ns &&
                          t - s.handoff.last_good_ns <= cfg.continuity_ns;
        if (hold) {
          conflict_hold = true;
          s.handoff.conflict = true;
          variance = cfg.conservative_variance;
          // Historical FA49 control: keep old count and restore strong R next consistent scan.
        } else {
          reset_all();
          accept = false;
        }
      } else {
        const bool can_hold = s.handoff.continuity_until_ns > 0 &&
                              t <= s.handoff.continuity_until_ns &&
                              s.handoff.last_consistent_ns > 0 &&
                              t > s.handoff.last_consistent_ns;
        s.handoff.consecutive = 0;
        s.handoff.strong_ready = false;
        s.handoff.ramp_index = 0;
        s.handoff.qualification_invalidated = true;
        s.handoff.conflict = true;
        if (can_hold) {
          // Source continuity remains only until the existing deadline, no extension,
          // with conservative R; strong qualification is already invalidated.
          conflict_hold = true;
          variance = cfg.conservative_variance;
        } else {
          reset_all();
          accept = false;
        }
      }
      if (!accept) {
        reason = diag.ok ? "RADAR_DIRECTION_CONFLICT" : "RADAR_DIRECTION_DIAGNOSTIC";
        return true;
      }
      RadarLateralMeasurement zz = *p;
      zz.vy_mps = fit.motion.y();
      zz.variance_m2s2 = variance;
      zz.planar_evidence_valid = true;
      zz.planar_evidence_mps = fit.motion.head<2>();
      zz.evidence_only = false;
      zz.suppress_vy_while_stopped = true;
      o = radarLateralObservation(s.estimate.x, s.held.omega, imu_offset_, zz);
      reason.clear();
      (void)conflict_hold;
    } else {
      if (p->evidence_only ||
          (p->suppress_vy_while_stopped && s.stationary.zuptActive())) {
        reason = p->evidence_only ? "RADAR_EVIDENCE_ONLY" : "RADAR_ZUPT_PRIORITY";
        return true;
      }
      if (p->research) {
      const auto& z = *p->research;
      const auto& cfg = z.policy;
      const auto& x = s.estimate.x;
      const Eigen::Vector3d rate = s.held.omega - x.bg;
      const Eigen::Vector3d v = x.R.transpose() * x.v - rate.cross(imu_offset_);
      Estimate old;
      const int64_t t = e.stamp_ns;
      if (!cfg.valid() || cfg.mode == "B" || p->stamp_ns != t || z.axes < 1 || z.axes > 3 ||
          s.held.stamp_ns > t || t - s.held.stamp_ns > 30000000LL || rear_stddev_mps_ > 0) {
        reason = "RADAR_INVALID";
        return true;
      }
      const auto k = std::max(s.radar_last_kistler_y_ns, s.radar_last_kistler_x_ns);
      if (k > 0 && t - k <= 100000000LL) {
        reason = "RADAR_KISTLER_PRIORITY";
        return true;
      }
      if (!at(t - 200000000LL, old)) {
        reason = "RADAR_NO_HISTORY";
        return true;
      }
      const Eigen::Vector3d delta = x.p - old.x.p - (x.R - old.x.R) * imu_offset_;
      if (!(v.head<2>().norm() <= cfg.exit && delta.head<2>().norm() <= .2 * cfg.exit &&
            rate.norm() <= cfg.max_rate &&
            (x.R * (s.held.force - x.ba) + noise_.gravity_map_m_s2).norm() <= cfg.max_accel)) {
        reason = "RADAR_MOTION_GATE";
        return true;
      }
      o = radarObservation(x, s.held.omega, imu_offset_, z);
      const Eigen::Vector2d value = z.velocity - z.sensitivity * (rate - z.reference_rate);
      const double speed =
          std::max({value.norm(), v.head<2>().norm(), delta.head<2>().norm() / .2});
      if (!value.allFinite() || speed > cfg.exit || ((z.axes & 1) && speed > cfg.max_x) ||
          ((z.axes & 2) && speed > cfg.max_y) || !o.R.allFinite() ||
          !o.R.isApprox(o.R.transpose()) || o.R.llt().info() != Eigen::Success ||
          o.R.diagonal().minCoeff() < .0025) {
        reason = "RADAR_INVALID_COV_OR_SPEED";
        return true;
      }
      o.capture_update_matrices = update_trace != nullptr;
    } else {
      if (p->stamp_ns != e.stamp_ns || !std::isfinite(p->vy_mps) || std::abs(p->vy_mps) > .5 ||
          !std::isfinite(p->variance_m2s2) || p->variance_m2s2 < .0025 ||
          e.stamp_ns - s.held.stamp_ns > 30000000LL) {
        reason = "RADAR_INVALID";
        return true;
      }
      if (s.radar_last_kistler_y_ns > 0 && e.stamp_ns - s.radar_last_kistler_y_ns <= 100000000LL) {
        reason = "RADAR_KISTLER_PRIORITY";
        return true;
      }
      const auto v_base = (s.estimate.x.R.transpose() * s.estimate.x.v -
                           (s.held.omega - s.estimate.x.bg).cross(imu_offset_))
                              .eval();
      if (v_base.head<2>().norm() > 1.) {
        reason = "RADAR_MOTION_GATE";
        return true;
      }
      o = radarLateralObservation(s.estimate.x, s.held.omega, imu_offset_, *p);
      }
    }
  }
  if (!(e.covariance_scale > 0.0) || !std::isfinite(e.covariance_scale)) {
    reason = "INVALID_VIRTUAL_R_SCALE";
    return true;
  }
  Eigen::MatrixXd gate_R;
  if (e.robust_mode != SensorEvent::RobustMode::None) {
    gate_R = o.R;
    if (!e.gate_covariance_diagonal.empty()) {
      if (e.gate_covariance_diagonal.size() != static_cast<size_t>(o.residual.size())) {
        reason = "INVALID_GATE_R_DIMENSION";
        return true;
      }
      for (Eigen::Index i = 0; i < o.residual.size(); ++i) {
        const double variance = e.gate_covariance_diagonal[static_cast<size_t>(i)];
        if (!(variance > 0.) || !std::isfinite(variance)) {
          reason = "INVALID_GATE_R";
          return true;
        }
        gate_R(i, i) = std::max(gate_R(i, i), variance);
      }
    }
  }
  if (!e.covariance_diagonal.empty()) {
    if (e.covariance_diagonal.size() != static_cast<size_t>(o.residual.size())) {
      reason = "INVALID_VIRTUAL_R_DIMENSION";
      return true;
    }
    for (Eigen::Index i = 0; i < o.residual.size(); ++i) {
      const double variance = e.covariance_diagonal[static_cast<size_t>(i)];
      if (!(variance > 0.0) || !std::isfinite(variance)) {
        reason = "INVALID_VIRTUAL_R";
        return true;
      }
      o.R(i, i) = std::max(o.R(i, i), variance);
    }
  }
  if (e.robust_mode != SensorEvent::RobustMode::None) {
    if (!(e.gate_covariance_scale > 0.) || !std::isfinite(e.gate_covariance_scale)) {
      reason = "INVALID_VIRTUAL_GATE_R_SCALE";
      return true;
    }
    gate_R *= e.gate_covariance_scale;
  }
  o.R *= e.covariance_scale;
  const bool stationary_ndt_scale = o.source == "LIDAR" &&
      stationary_config_.ndt_horizontal_variance_scale > 1.0 &&
      s.stationary.zuptActive();
  const bool creep_ndt_scale = o.source == "LIDAR" && !stationary_ndt_scale &&
      stationary_config_.creep_ndt_lateral_variance_scale > 1.0 &&
      s.stationary.qualifiedCreep(e.stamp_ns, stationary_config_);
  // Same-view lateral map information is discounted over one second of
  // 10 Hz scans. Retain a finite contribution even with no measured travel.
  const bool project_map = directional_map_ && o.source == "LIDAR" && o.R.rows() == 6 &&
      e.robust_mode == SensorEvent::RobustMode::None;
  Eigen::MatrixXd map_projection;
  Eigen::VectorXd map_raw;
  Eigen::MatrixXd map_R;
  double map_f=1., map_nis=0., map_gate_limit=0.;
  const bool repeated_view = !project_map && rear_model_ == RearModel::DirectionalContact &&
      o.source == "LIDAR" && o.R.rows() == 6 && e.robust_mode == SensorEvent::RobustMode::None &&
      s.rear.directionalActive(e.stamp_ns) && s.rear.speed < 1.;
  const double lateral_scale = repeated_view ? 1. + 9. * std::exp(-s.rear.speed / .1) :
      stationary_config_.creep_ndt_lateral_variance_scale;
  const bool ndt_scale = stationary_ndt_scale || creep_ndt_scale || repeated_view;
  const Eigen::MatrixXd stationary_base_R = ndt_scale ? o.R : Eigen::MatrixXd{};
  const double stationary_base_nis_limit = ndt_scale ? o.nis_limit : 0.;
  Eigen::VectorXd raw;
  double robust_distance = 0.;
  double raw_nis = 0.;
  if (e.robust_mode != SensorEvent::RobustMode::None) {
    raw = o.residual;
    if (e.robust_bound_diagonal.size() != static_cast<size_t>(o.residual.size()) ||
        !std::all_of(e.robust_bound_diagonal.begin(), e.robust_bound_diagonal.end(), [](double x) {
          return std::isfinite(x) && x > 0.;
        })) {
      reason = "INVALID_ROBUST_BOUNDS";
      return true;
    }
    // FAR's 3D specialization rotates *position* innovation into the vehicle
    // frame before computing the directional Mahalanobis distance. Its SO(3)
    // orientation residual already lives in a body tangent; Kistler velocity
    // lives in sensor axes and Wheel is longitudinal scalar.
    if (o.source == "LIDAR") {
      Eigen::Vector3d body_position = s.estimate.x.R.transpose() * o.residual.head<3>();
      std::vector<double> pos_bounds(e.robust_bound_diagonal.begin(),
                                     e.robust_bound_diagonal.begin() + 3);
      const double d_pos = directionalDistance(body_position, pos_bounds);
      const double d_rot = directionalDistance(
          o.residual.tail<3>(),
          std::vector<double>(e.robust_bound_diagonal.begin() + 3, e.robust_bound_diagonal.end()));
      robust_distance = std::max(d_pos, d_rot);
      if (d_pos > 1.) {
        o.residual.head<3>() = s.estimate.x.R * (body_position / d_pos);
      }
      if (d_rot > 1.) {
        o.residual.tail<3>() /= d_rot;
      }
    } else {
      robust_distance = directionalDistance(o.residual, e.robust_bound_diagonal);
      if (robust_distance > 1.) {
        o.residual /= robust_distance;
      }
    }
  }
  if (e.robust_mode == SensorEvent::RobustMode::RawGateConservative) {
    // Gate with the unmodified innovation before robustification so an outlier
    // cannot become apparently valid by clipping. A copied estimate is used
    // only for this candidate path and cannot mutate the committed state.
    Estimate probe = s.estimate;
    LinearizedObservation raw_observation = o;
    raw_observation.residual = raw;
    raw_observation.R = gate_R;
    auto raw_result = josephUpdate(probe, raw_observation);
    raw_nis = raw_result.nis;
    if (!raw_result.accepted) {
      raw_result.raw_innovation = raw;
      raw_result.raw_nis = raw_nis;
      raw_result.robust_distance = robust_distance;
      raw_result.gate_measurement_covariance = gate_R;
      raw_result.measurement_covariance = o.R;
      if (update) {
        *update = raw_result;
      }
      reason = o.source + ":" + raw_result.reason;
      return true;
    }
    // Reduced residual with unchanged R would contract P as if the full
    // physical innovation had been trusted. Inflate R when clipping occurs.
    if (robust_distance > 1.) {
      o.R *= robust_distance * robust_distance;
    }
    o.nis_limit = 0.; // the original innovation already passed its NIS gate
  } else if (e.robust_mode == SensorEvent::RobustMode::FarReference) {
    // Reference-style clipping still uses the existing ESKF update gate, but
    // retain raw NIS for a direct comparison with the controlled candidate.
    Estimate probe = s.estimate;
    LinearizedObservation raw_observation = o;
    raw_observation.residual = raw;
    raw_observation.R = gate_R;
    raw_nis = josephUpdate(probe, raw_observation).nis;
  }
  if (ndt_scale) {
    // Check the unchanged physical innovation against the original NIS gate.
    // The probe is disposable; a rejected observation cannot alter the state.
    Estimate probe = s.estimate;
    LinearizedObservation base_observation = o;
    const auto base_result = josephUpdate(probe, base_observation);
    if (!base_result.accepted) {
      if (update) {
        *update = base_result;
        update->base_measurement_covariance = stationary_base_R;
        update->gate_measurement_covariance = stationary_base_R;
        update->stationary_state_at_observation = stationaryStateName(s.stationary.state());
      }
      reason = o.source + ":" + base_result.reason;
      return true;
    }
    if (stationary_ndt_scale) {
      const double root_scale = std::sqrt(stationary_config_.ndt_horizontal_variance_scale);
      o.R.topRows(2) *= root_scale;
      o.R.leftCols(2) *= root_scale;
    } else {
      const Eigen::Vector2d forward = s.estimate.x.R.matrix().col(0).head<2>().normalized();
      const Eigen::Vector2d lateral(-forward.y(), forward.x());
      const Eigen::Matrix2d D = Eigen::Matrix2d::Identity() +
          (std::sqrt(lateral_scale) - 1.) *
          lateral * lateral.transpose();
      Eigen::MatrixXd transform = Eigen::MatrixXd::Identity(o.R.rows(), o.R.cols());
      transform.topLeftCorner<2, 2>() = D;
      o.R = transform * o.R * transform.transpose();
    }
    o.nis_limit = 0.; // acceptance was decided under the base covariance
    raw_nis = base_result.nis;
  }
  if (project_map) {
    // Full legacy reference gate is evaluated once on a disposable copy.
    Estimate probe=s.estimate;
    const auto gate=josephUpdate(probe,o);
    if(!gate.accepted) {
      s.map_gate.rejectScan();
      if(update)*update=gate;
      reason=o.source+":"+gate.reason;
      return true;
    }
    map_raw=o.residual;map_R=o.R;map_nis=gate.nis;map_gate_limit=o.nis_limit;
    map_f=s.map_gate.factor(e.stamp_ns);
    const double heading=s.map_gate.scans.empty()?std::atan2(s.estimate.x.R(1,0),s.estimate.x.R(0,0)):
      s.map_gate.scans.back().yaw;
    const Eigen::Vector2d u(std::cos(heading),std::sin(heading)),n(-u.y(),u.x());
    if(map_f==0.) {
      const int rows = s.map_gate.horizontal ? 4 : 5;
      map_projection=Eigen::MatrixXd::Zero(rows,6);
      if (rows == 5) map_projection.block<1,2>(0,0)=u.transpose();
      map_projection.bottomRightCorner<4,4>().setIdentity();
      o.residual=(map_projection*o.residual).eval();
      o.H=(map_projection*o.H).eval();
      o.R=(map_projection*o.R*map_projection.transpose()).eval();
    } else if(map_f<1.) {
      Eigen::MatrixXd T=Eigen::MatrixXd::Identity(6,6);
      if (s.map_gate.horizontal) T.topLeftCorner<2,2>() /= std::sqrt(map_f);
      else T.topLeftCorner<2,2>()+=(1./std::sqrt(map_f)-1.)*n*n.transpose();
      o.R=(T*o.R*T.transpose()).eval();
    }
    o.nis_limit=0.;
  }
  const Estimate update_before = s.estimate;
  const uint16_t research_gain_rows = o.source == "KISTLER" ? research_kistler_gain_zero_rows_ : 0;
  auto r = josephUpdate(s.estimate, o, research_gain_rows);
  if (r.accepted) {
    r.fused_velocity_axes = velocity_axes;
    if (velocity_axes & 1) s.velocity_x_owner_ns = e.stamp_ns;
    const auto* k = std::get_if<OpticalVelocityMeasurement>(&e.data);
    if (k) {
      s.ownership.wheel_radar_only_until_ns = 0;
    }
    if (k && (velocity_axes & 1)) {
      s.radar_last_kistler_x_ns = e.stamp_ns;
    }
    if (const auto* radar = std::get_if<RadarLateralMeasurement>(&e.data)) {
      int axes = radar->research ? radar->research->axes : 2;
      if (axes & 1) {
        s.radar_x_ns = e.stamp_ns;
      }
      if (axes & 2) {
        s.radar_y_ns = e.stamp_ns;
      }
      if (radar->research && radar->research->policy.mode == "E") {
        s.ownership.wheel_radar_only_until_ns = e.stamp_ns + 100000000LL;
      }
    }
    if (k && (velocity_axes & 2)) {
      s.radar_last_kistler_y_ns = e.stamp_ns;
      if (handoff_config_.mode != RadarHandoffMode::Off &&
          !s.ownership.radarOwnsVy(e.stamp_ns)) {
        s.ownership.vy_owner = VyOwner::Kistler;
        s.ownership.vy_valid_until_ns = e.stamp_ns + 100000000LL;
      }
    }
    if (stationary_config_.enabled) {
      if (const auto* z = std::get_if<LidarPoseMeasurement>(&e.data)) {
        s.stationary.observeLidarAccepted(e.stamp_ns, z->p_base.head<2>(), stationary_config_);
        s.stationary.evaluate(e.stamp_ns, stationary_config_, gravity_norm);
      }
    }
  }
  if (update_trace) {
    update_trace->available = true;
    update_trace->before = update_before;
    update_trace->after = s.estimate;
    update_trace->observation = o;
  }
  if (e.robust_mode != SensorEvent::RobustMode::None) {
    r.raw_innovation = raw;
    r.raw_nis = raw_nis;
    r.robust_distance = robust_distance;
    r.gate_measurement_covariance = gate_R;
  }
  if (rear_model_ != RearModel::Inertial && r.accepted) {
    if (auto z = std::get_if<LidarPoseMeasurement>(&e.data)) {
      s.rear.scan(e.stamp_ns, z->p_base.head<2>());
    } else if (auto z = std::get_if<WheelVelocityMeasurement>(&e.data)) {
      s.rear.longitudinal(e.stamp_ns, z->speed_m_s);
    } else if (auto z = std::get_if<OpticalVelocityMeasurement>(&e.data)) {
      if (velocity_axes & 1) s.rear.longitudinal(e.stamp_ns, z->xy.x());
      if (velocity_axes & 2) {
        const auto rate = (s.held.omega - s.estimate.x.bg).eval();
        s.rear.lateral(e.stamp_ns, z->xy.y() - rate.cross(optical_offset_).y());
      }
    }
  }
  if (directional_map_ && r.accepted) {
    if (const auto* z=std::get_if<LidarPoseMeasurement>(&e.data)) {
      s.map_gate.observeScan(e.stamp_ns,z->p_base.head<2>(),std::atan2(z->R_base(1,0),z->R_base(0,0)));
    } else if (const auto* z=std::get_if<OpticalVelocityMeasurement>(&e.data)) {
      if (velocity_axes&2) {
        const auto rate=(s.held.omega-s.estimate.x.bg).eval();
        s.map_gate.observeSide(e.stamp_ns,z->xy.y()-rate.cross(optical_offset_).y());
      }
    } else if (const auto* z=std::get_if<RadarLateralMeasurement>(&e.data)) {
      s.map_gate.observeRadar(e.stamp_ns, z->vy_mps,
          s.handoff.strong_ready && !s.handoff.conflict);
    }
  }
  if (o.source == "LIDAR") {
    const auto& z = std::get<LidarPoseMeasurement>(e.data);
    r.quality = "UNASSESSED_LEGACY";
    r.quality_reason = "LEGACY_FIXED";
    r.fusion_state = "LEGACY";
    r.observation_dimension = lidar_reduced_pose ? lidar_projection.rows() : 6;
    if (lidar_reduced_pose) {
      r.base_measurement_covariance = lidar_base_R;
      r.reliable_projection = lidar_projection;
    } else {
      r.base_measurement_covariance = lidar_.linearize(update_before.x, z).R;
      r.reliable_projection = Eigen::Matrix<double, 6, 6>::Identity();
    }
    if (z.input_covariance) {
      r.input_measurement_covariance = *z.input_covariance;
    }
    if (e.robust_mode == SensorEvent::RobustMode::None) {
      r.raw_innovation = o.residual;
      r.raw_nis = ndt_scale ? raw_nis : r.nis;
      if (lidar_reduced_pose) {
        r.raw_model_nis = r.nis;
        r.full_reference_nis = lidar_full_reference_nis;
        r.full_physical_gate_pass = lidar_full_physical_gate_pass;
      }
      r.gate_measurement_covariance = ndt_scale ? stationary_base_R : o.R;
    }
    r.stationary_ndt_horizontal_variance_scale = stationary_ndt_scale ?
        stationary_config_.ndt_horizontal_variance_scale :
        (ndt_scale ? lateral_scale : 1.0);
    r.stationary_ndt_scale_mode = stationary_ndt_scale ? "strict_xy" :
                                  (repeated_view ? "rolling_lateral" : (creep_ndt_scale ? "creep_lateral" : "none"));
    r.stationary_state_at_observation = stationaryStateName(s.stationary.state());
    if (ndt_scale) {
      r.raw_model_nis = raw_nis;
      r.nis_limit = stationary_base_nis_limit;
    }
    if(project_map) {
      r.observation_dimension=o.H.rows();
      if(map_projection.rows()>0)r.reliable_projection=map_projection;
      r.raw_innovation=map_raw;r.raw_model_nis=r.raw_nis=map_nis;
      r.base_measurement_covariance=map_R;r.gate_measurement_covariance=map_R;
      r.nis_limit=map_gate_limit;
      r.stationary_ndt_scale_mode=s.map_gate.horizontal ?
          (map_f==0. ? "horizontal_projection" : "horizontal_recovery") : map_f==0.?"directional_projection":map_f<1.?"directional_recovery":"directional_full";
      r.stationary_ndt_horizontal_variance_scale=map_f==0.?std::numeric_limits<double>::infinity():1./map_f;
    }
  }
  if (update) {
    *update = r;
  }
  reason = o.source + ":" + r.reason;
  return true;
}

/**
 * @brief Insert a unique event, replay its affected suffix and commit atomically.
 * @param e Event stamped by sensor time, never callback arrival time.
 * @return Result code; deferred IMU gaps restore the prior snapshots.
 */
ReplayResult DelayedReplay::ingest(const SensorEvent& e, ObservationUpdateTrace* update_trace)
{
  if (update_trace) {
    *update_trace = ObservationUpdateTrace{};
  }
  if (const auto* imu = std::get_if<ImuSample>(&e.data)) {
    if (!imu->omega.allFinite() || !imu->force.allFinite()) {
      return {false, "IMU_NONFINITE", 0, {}};
    }
  }
  if (const auto* z = std::get_if<LidarPoseMeasurement>(&e.data)) {
    const auto& lidar_config = lidar_manager_.config();
    const bool managed_pose =
        lidar_config.mode != LidarObservationManager::Mode::LegacyFixed ||
        lidar_config.reduced();
    if (managed_pose && z->stamp_ns != e.stamp_ns) {
      return {false, "LIDAR_HEADER_MISMATCH", 0, {}};
    }
  }
  if (const auto* z = std::get_if<RadarLateralMeasurement>(&e.data);
      z && z->research && e.stamp_ns > current().x.stamp_ns) {
    return {false, "RADAR_FUTURE", 0, {}};
  }
  if (e.stamp_ns <= base_.estimate.x.stamp_ns) {
    return {false, "OUTSIDE_CHECKPOINT_HISTORY", 0, {}};
  }
  if (seen_.count(e.id)) {
    return {false, "DUPLICATE", 0, {}};
  }
  // Callback-generated IDs alone cannot detect retransmissions. Sensor identity is the
  // Header stamp and observation channel; Kistler x/y split is intentional.
  for (const auto& prior : events_) {
    if (prior.stamp_ns != e.stamp_ns || prior.data.index() != e.data.index()) {
      continue;
    }
    const auto* a = std::get_if<OpticalVelocityMeasurement>(&prior.data);
    const auto* b = std::get_if<OpticalVelocityMeasurement>(&e.data);
    if (a && b) {
      if (a->sharesAxis(*b)) {
        return {false, "DUPLICATE_HEADER_STAMP", 0, {}};
      }
      continue;
    }
    return {false, "DUPLICATE_HEADER_STAMP", 0, {}};
  }
  if (e.stamp_ns - current().x.stamp_ns > horizon_ns_) {
    return {false, "FORWARD_HORIZON", 0, {}};
  }
  // Bound memory even when producers outrun pruning or repeatedly defer input.
  if (events_.size() >= kMaxBufferedEvents) {
    return {false, "BUFFER_CAPACITY", 0, {}};
  }
  auto less = [&](const SensorEvent& a, const SensorEvent& b) {
    if (a.stamp_ns != b.stamp_ns) {
      return a.stamp_ns < b.stamp_ns;
    }
    if (priority(a.data) != priority(b.data)) {
      return priority(a.data) < priority(b.data);
    }
    return a.id < b.id;
  };
  auto it = std::upper_bound(events_.begin(), events_.end(), e, less);
  size_t index = std::distance(events_.begin(), it);
  events_.insert(it, e);
  const size_t start = std::min(index, snapshots_.size());
  // Preserve the affected suffix so an IMU gap cannot leave partial replay state committed.
  const std::deque<Snapshot> displaced(snapshots_.begin() + start, snapshots_.end());
  const std::deque<ReplayDecision> displaced_decisions(decisions_.begin() + start,
                                                       decisions_.end());
  while (snapshots_.size() > start) {
    snapshots_.pop_back();
  }
  while (decisions_.size() > start) {
    decisions_.pop_back();
  }
  Snapshot s = start == 0 ? base_ : snapshots_.back();
  std::string reason;
  std::string inserted_reason;
  size_t replayed = 0;
  UpdateResult inserted_update;
  bool blocked = false;
  const auto decision_of = [](const SensorEvent& ev,
                              const std::string& why,
                              const UpdateResult& u) {
    ReplayDecision decision{ev.id,
                            ev.stamp_ns,
                            why,
                            u.accepted,
                            u.nis,
                            Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN())};
    decision.fused_velocity_axes = u.fused_velocity_axes;
    if (u.measurement_covariance.rows() == 6 && u.measurement_covariance.cols() == 6) {
      decision.covariance_diagonal << u.measurement_covariance(0, 0),
          u.measurement_covariance(1, 1), u.measurement_covariance(5, 5);
    }
    return decision;
  };
  for (size_t i = start; i < events_.size(); ++i) {
    UpdateResult step_update;
    if (!step(s, events_[i], reason, &step_update, i == index ? update_trace : nullptr)) {
      blocked = true;
      break;
    }
    if (i == index) {
      inserted_reason = reason;
      inserted_update = std::move(step_update);
      // A rejected optional fix must not split an IMU interval or advance the frontier.
      if ((std::holds_alternative<GnssMeasurement>(e.data) ||
           (std::holds_alternative<RadarLateralMeasurement>(e.data) &&
            !std::get<RadarLateralMeasurement>(e.data).planar_evidence_valid)) &&
          !inserted_update.accepted) {
        events_.erase(events_.begin() + index);
        snapshots_.insert(snapshots_.end(), displaced.begin(), displaced.end());
        decisions_.insert(decisions_.end(), displaced_decisions.begin(), displaced_decisions.end());
        return {false, reason, 0, std::move(inserted_update)};
      }
    }
    // An earlier Kistler/IMU insertion can invalidate a previously fused
    // off-grid Radar event. Keep its decision but undo the propagation split.
    if (i != index && !step_update.accepted &&
        std::holds_alternative<RadarLateralMeasurement>(events_[i].data) &&
        !std::get<RadarLateralMeasurement>(events_[i].data).planar_evidence_valid) {
      s = snapshots_.empty() ? base_ : snapshots_.back();
    }
    decisions_.push_back(
        decision_of(events_[i], reason, i == index ? inserted_update : step_update));
    snapshots_.push_back(s);
    ++replayed;
  }
  if (blocked) {
    events_.erase(events_.begin() + index);
    while (snapshots_.size() > start) {
      snapshots_.pop_back();
    }
    while (decisions_.size() > start) {
      decisions_.pop_back();
    }
    snapshots_.insert(snapshots_.end(), displaced.begin(), displaced.end());
    decisions_.insert(decisions_.end(), displaced_decisions.begin(), displaced_decisions.end());
    // The inserted event did not commit. Do not expose its temporary update as
    // an observation correction when a later replay step forced transaction rollback.
    if (update_trace) {
      *update_trace = ObservationUpdateTrace{};
    }
    return {false, reason == "IMU_INTERVAL" ? "DEFERRED_IMU_GAP" : reason, replayed, {}};
  }
  // A successful replay commits the inserted event exactly once, then moves
  // the checkpoint forward while retaining the configured rollback horizon.
  seen_.insert(e.id);
  std::vector<ReplayDecision> revised_decisions;
  for (const auto& old : displaced_decisions) {
    const auto updated = finalDecision(old.id);
    if (updated && (updated->reason != old.reason ||
                    updated->measurement_accepted != old.measurement_accepted ||
                    updated->fused_velocity_axes != old.fused_velocity_axes)) {
      revised_decisions.push_back(*updated);
    }
  }
  const int64_t newest = current().x.stamp_ns;
  while (!events_.empty() && events_.front().stamp_ns < newest - horizon_ns_ &&
         !snapshots_.empty()) {
    base_ = snapshots_.front();
    seen_.erase(events_.front().id);
    events_.pop_front();
    snapshots_.pop_front();
    decisions_.pop_front();
  }
  // Preserve the inserted event's outcome (including gate reason) for diagnostics.
  return {true,
          inserted_reason.empty() ? (index + 1 == events_.size() ? "IN_ORDER" : "REPROPAGATED")
                                  : inserted_reason,
          replayed,
          std::move(inserted_update),
          std::move(revised_decisions)};
}

std::optional<ReplayDecision> DelayedReplay::finalDecision(uint64_t event_id) const
{
  for (const auto& decision : decisions_) {
    if (decision.id == event_id) {
      return decision;
    }
  }
  return std::nullopt;
}

/** @brief Return the newest retained state after all committed events. */
Estimate DelayedReplay::current() const
{
  return snapshots_.empty() ? base_.estimate : snapshots_.back().estimate;
}

ImuSample DelayedReplay::currentImu() const
{
  return snapshots_.empty() ? base_.held : snapshots_.back().held;
}

/**
 * @brief Query retained history without modifying committed snapshots.
 * @param t Requested sensor Header time in nanoseconds.
 * @param out Receives an exact event state or temporary propagation between events.
 * @return False outside retained history or across an invalid IMU interval.
 */
bool DelayedReplay::at(int64_t t, Estimate& out) const
{
  if (t < base_.estimate.x.stamp_ns || t > current().x.stamp_ns) {
    return false;
  }
  if (t == base_.estimate.x.stamp_ns) {
    out = base_.estimate;
    return true;
  }
  for (size_t i = 0; i < events_.size() && i < snapshots_.size(); ++i) {
    if (events_[i].stamp_ns == t) {
      // Several independent sensor channels may share one Header stamp. Return
      // the state after the last already-committed event at that stamp so a
      // historical output matches the final same-time posterior.
      size_t last = i;
      while (last + 1 < events_.size() && last + 1 < snapshots_.size() &&
             events_[last + 1].stamp_ns == t) {
        ++last;
      }
      out = snapshots_[last].estimate;
      if (out.x.stamp_ns == t) {
        return true;
      }
      std::string why;
      if (stationary_config_.enabled &&
          snapshots_[last].stationary.state() == StationaryState::INERTIALLY_STATIC) {
        return stationaryPropagate(out, t, noise_, stationary_config_, &why);
      }
      return advanceWithHeld(out, snapshots_[last].held, t, noise_, why,
                             snapshots_[last].rear, rear_model_, rear_stddev_mps_, imu_offset_);
    }
    if (events_[i].stamp_ns > t) {
      Snapshot prev = i ? snapshots_[i - 1] : base_;
      std::string why;
      if (stationary_config_.enabled &&
          prev.stationary.state() == StationaryState::INERTIALLY_STATIC) {
        if (!stationaryPropagate(prev.estimate, t, noise_, stationary_config_, &why)) {
          return false;
        }
      } else if (!advanceWithHeld(prev.estimate, prev.held, t, noise_, why, prev.rear,
                                  rear_model_, rear_stddev_mps_, imu_offset_)) {
        return false;
      }
      out = prev.estimate;
      return true;
    }
  }
  return false;
}

bool DelayedReplay::atAfterEvents(int64_t t, Estimate& out, ImuSample* held_out) const
{
  if (!at(t, out)) {
    return false;
  }
  if (held_out) {
    *held_out = base_.held;
  }
  for (size_t i = events_.size(); i > 0; --i) {
    if (events_[i - 1].stamp_ns <= t) {
      if (events_[i - 1].stamp_ns == t && snapshots_[i - 1].estimate.x.stamp_ns==t) {
        out = snapshots_[i - 1].estimate;
      }
      if (held_out) {
        *held_out = snapshots_[i - 1].held;
      }
      break;
    }
  }
  return true;
}

} // namespace eskf_localizer
