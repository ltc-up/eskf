#include <algorithm>
#include <cmath>
#include <limits>
#include <iterator>

#include <Eigen/Cholesky>

#include "eskf_localizer/estimation/delayed_replay.hpp"

namespace eskf_localizer {

namespace {
constexpr size_t kMaxBufferedEvents = 10000;
constexpr double kMaxKistlerResidualMps = 5.0;

using RearModel = DelayedReplay::RearModel;

bool advanceWithHeld(Estimate& estimate,
                     const ImuSample& held,
                     int64_t target_ns,
                     const ImuNoise& noise,
                     std::string& reason)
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
    if (!propagate(estimate, held, step_dt, noise, &reason)) {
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
    : base_{e, held}, noise_(noise), lidar_(imu_in_base), gnss_(gnss_in_imu),
      optical_(optical_in_imu, R_imu_optical), wheel_(imu_in_base), imu_offset_(imu_in_base),
      optical_offset_(imu_in_base + optical_in_imu)
{
}

/** @brief Clear events, snapshots and duplicate identities at a new initialization. */
void DelayedReplay::reset(const Estimate& e, const ImuSample& held)
{
  base_ = {e, held};
  events_.clear();
  snapshots_.clear();
  decisions_.clear();
  seen_.clear();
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
  handoff_config_ = config;
}

/** @brief Ensure IMU samples precede measurements when Header times are equal. */
int DelayedReplay::priority(const EventData& d) const
{
  // At the same physical instant, evaluate optical rows before wheel.
  // An accepted X row owns the axis. Rejection leaves wheel eligible.
  if (std::holds_alternative<ImuSample>(d)) {
    return 0;
  }
  if (std::holds_alternative<OpticalVelocityMeasurement>(d)) {
    return 1;
  }
  if (std::holds_alternative<WheelVelocityMeasurement>(d)) {
    return 2;
  }
  if (std::holds_alternative<RadarLateralMeasurement>(d)) {
    return 4;
  }
  return 3;
}

// All decisions depend on the physical-time prefix. Re-evaluate the gyro
// constraint and displacement whenever an earlier event is revised.
bool DelayedReplay::prepareRadar(Snapshot& s,
                                 const SensorEvent& e,
                                 LinearizedObservation& o,
                                 std::string& reason) const
{
  const auto* p = &std::get<RadarLateralMeasurement>(e.data);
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
  const auto& pts = *p->quality_points;
  const auto fit = fitRadarFa24R0(pts);
  const auto t = e.stamp_ns;
  const auto v_base = (s.estimate.x.R.transpose() * s.estimate.x.v -
                       (s.held.omega - s.estimate.x.bg).cross(imu_offset_))
                          .eval();
  bool structural =
      fit.axes == 3 && fit.motion.head<2>().allFinite() && p->stamp_ns == t &&
      s.held.stamp_ns <= t && t - s.held.stamp_ns <= 30000000LL && s.handoff.wheel_present &&
      s.handoff.wheel_stamp_ns > 0 && s.handoff.wheel_stamp_ns <= t &&
      t - s.handoff.wheel_stamp_ns <= cfg.wheel_freshness_ns &&
      std::isfinite(s.handoff.wheel_median_mps) && std::isfinite(s.handoff.wheel_max_mps) &&
      s.handoff.wheel_max_mps <= .8 && v_base.head<2>().norm() <= 1. &&
      fit.motion.head<2>().norm() <= 1. && std::abs(fit.motion.y()) <= .5;
  double displacement_speed = std::numeric_limits<double>::quiet_NaN();
  if (structural) {
    const auto target = t - 200000000LL;
    const RadarHandoffMotionPoint* nearest = nullptr;
    int64_t best = INT64_MAX;
    for (const auto& m : s.handoff.motion) {
      if (m.stamp_ns > t) {
        break;
      }
      const int64_t d = std::abs(m.stamp_ns - target);
      if (d < best) {
        best = d;
        nearest = &m;
      }
    }
    if (!nearest || best > 60000000LL || nearest->stamp_ns >= t) {
      structural = false;
    } else {
      const auto p_now = (s.estimate.x.p - s.estimate.x.R * imu_offset_).eval();
      const double dt = (t - nearest->stamp_ns) * 1e-9;
      displacement_speed = (p_now - nearest->p_base).head<2>().norm() / dt;
      if (!(std::isfinite(displacement_speed) && displacement_speed <= 1.)) {
        structural = false;
      }
    }
  }
  if (!structural) {
    reset_all();
    reason = "RADAR_HANDOFF_STRUCTURAL_REJECT";
    return false;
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
  double variance = cfg.conservative_variance;
  bool accept = true;
  if (consistent) {
    const bool fresh_seq = !s.handoff.qualification_invalidated &&
                           s.handoff.last_consistent_ns > 0 && t > s.handoff.last_consistent_ns &&
                           t - s.handoff.last_consistent_ns <= cfg.continuity_ns;
    if (!fresh_seq) {
      s.handoff.consecutive = 0;
    }
    s.handoff.consecutive = std::min(100, s.handoff.consecutive + 1);
    s.handoff.last_consistent_ns = t;
    s.handoff.last_good_ns = t;
    s.handoff.qualification_invalidated = false;
    s.handoff.conflict = false;
    s.handoff.strong_ready = s.handoff.consecutive >= cfg.ready_scans;
    s.handoff.continuity_until_ns = t + cfg.continuity_ns;
    s.ownership.vy_owner = VyOwner::Radar;
    s.ownership.vy_valid_until_ns = s.handoff.continuity_until_ns;
    variance = s.handoff.strong_ready ? cfg.strong_variance : cfg.conservative_variance;
    s.handoff.ramp_index = s.handoff.consecutive;
  } else {
    const bool can_hold = s.handoff.continuity_until_ns > 0 && t <= s.handoff.continuity_until_ns &&
                          s.handoff.last_consistent_ns > 0 && t > s.handoff.last_consistent_ns;
    s.handoff.consecutive = 0;
    s.handoff.strong_ready = false;
    s.handoff.ramp_index = 0;
    s.handoff.qualification_invalidated = true;
    s.handoff.conflict = true;
    if (can_hold) {
      // Source continuity remains only until the existing deadline, no extension,
      // with conservative R; strong qualification is already invalidated.
      variance = cfg.conservative_variance;
    } else {
      reset_all();
      accept = false;
    }
  }
  if (!accept) {
    reason = diag.ok ? "RADAR_DIRECTION_CONFLICT" : "RADAR_DIRECTION_DIAGNOSTIC";
    return false;
  }
  RadarLateralMeasurement zz = *p;
  zz.vy_mps = fit.motion.y();
  zz.variance_m2s2 = variance;
  zz.planar_evidence_valid = true;
  zz.planar_evidence_mps = fit.motion.head<2>();
  zz.evidence_only = false;
  o = radarLateralObservation(s.estimate.x, s.held.omega, imu_offset_, zz);
  reason.clear();
  return true;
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
  // An incomplete fit changes only qualification. Do not subdivide an IMU
  // integration interval or treat the event as a measured zero velocity.
  if (const auto* radar = std::get_if<RadarLateralMeasurement>(&e.data);
      radar && radar->invalid_fit) {
    s.map_gate.radar_support = 0;
    s.handoff.qualification_invalidated = true;
    s.handoff.strong_ready = false;
    s.handoff.consecutive = 0;
    s.handoff.continuity_until_ns = 0;
    if (s.ownership.vy_owner == VyOwner::Radar) {
      s.ownership = {};
    }
    reason = "RADAR_R0_INCOMPLETE";
    return true;
  }
  const double gravity_norm = noise_.gravity_map_m_s2.norm();
  if (!advanceWithHeld(s.estimate, s.held, e.stamp_ns, noise_, reason)) {
    return false;
  }
  if (handoff_config_.mode != RadarHandoffMode::Off) {
    while (!s.handoff.motion.empty() &&
           s.handoff.motion.front().stamp_ns < e.stamp_ns - 500000000LL) {
      s.handoff.motion.pop_front();
    }
    if (s.handoff.motion.empty() || s.handoff.motion.back().stamp_ns < e.stamp_ns) {
      s.handoff.motion.push_back({e.stamp_ns, s.estimate.x.p - s.estimate.x.R * imu_offset_});
    }
  }
  if (auto p = std::get_if<ImuSample>(&e.data)) {
    s.held = *p;
    if (rear_model_ == RearModel::DirectionalContact) {
      // Always propagate the held IMU. A rolling prior is a separate, finite
      // information update, vetoed before fusion by evidence of side motion.
      const auto& x = s.estimate.x;
      const Eigen::Vector3d w = p->omega - x.bg;
      const Eigen::Vector3d v = x.R.transpose() * x.v;
      const double vy = (v - w.cross(imu_offset_)).y();
      const double ay =
          (p->force - x.ba + x.R.transpose() * noise_.gravity_map_m_s2 - w.cross(v)).y();
      // Compare with the start of this qualification run. Adjacent differences
      // alone miss smooth ramps and change with the IMU sampling frequency.
      if (!s.rear.ready) {
        s.rear.lateral_force_reference = p->force.y();
      }
      const bool transient = std::abs(p->force.y() - s.rear.lateral_force_reference) > .04;
      s.rear.directionalTick(e.stamp_ns, w.z(), vy, ay, transient);
      const bool fresh_radar =
          directional_map_ && DirectionalMapGate::fresh(e.stamp_ns, s.radar_y_ns, 100000000);
      if (s.rear.priorDue(e.stamp_ns) && !fresh_radar) {
        s.rear.last = e.stamp_ns;
        const auto prior = rearConstraint(x, p->omega, imu_offset_, .02);
        if (josephUpdate(s.estimate, prior).accepted) {
          ++s.rear.applied;
        }
      }
    }
    if (directional_map_) {
      const bool rolling = s.rear.directionalActive(e.stamp_ns) &&
                           DirectionalMapGate::fresh(e.stamp_ns, s.rear.last, 75000000);
      s.map_gate.tick(e.stamp_ns, p->omega, p->force, gravity_norm, rolling);
    }
    return true;
  }
  LinearizedObservation o;
  uint8_t velocity_axes = 0;
  if (auto lidar_measurement = std::get_if<LidarPoseMeasurement>(&e.data)) {
    o = lidar_.linearize(s.estimate.x, *lidar_measurement);
    const bool physical_gate_pass = lidar_.physicalGate(o.residual);
    if (!physical_gate_pass) {
      if (directional_map_) {
        s.map_gate.rejectScan();
      }
      if (update) {
        UpdateResult raw;
        raw.reason = "PHYSICAL_GATE";
        raw.raw_innovation = o.residual;
        raw.measurement_covariance = o.R;
        raw.nis_limit = o.nis_limit;
        const Eigen::MatrixXd projected = o.H * s.estimate.P * o.H.transpose();
        const Eigen::MatrixXd innovation_covariance = projected + o.R;
        raw.nis = o.residual.dot(innovation_covariance.ldlt().solve(o.residual));
        raw.reliable_projection = Eigen::Matrix<double, 6, 6>::Identity();
        raw.observation_dimension = 6;
        *update = std::move(raw);
      }
      reason = "LIDAR_PHYSICAL_GATE";
      return true;
    }
  } else if (auto gnss_measurement = std::get_if<GnssMeasurement>(&e.data)) {
    if (!gnss_.valid(*gnss_measurement)) {
      reason = "GNSS_UNAVAILABLE";
      return true;
    }
    o = gnss_.linearize(s.estimate.x, *gnss_measurement, s.held.omega);
  } else if (auto optical_measurement = std::get_if<OpticalVelocityMeasurement>(&e.data)) {
    const bool optical_valid = optical_.valid(*optical_measurement);
    if (handoff_config_.mode != RadarHandoffMode::Off) {
      s.handoff.kistler_seen = true;
      s.handoff.kistler_stamp_ns = e.stamp_ns;
      s.handoff.kistler_valid = optical_valid;
      s.handoff.kistler_use_y = optical_valid && optical_measurement->use_y;
    }
    if (!optical_valid) {
      reason = "KISTLER_INVALID";
      return true;
    }
    OpticalVelocityMeasurement masked = *optical_measurement;
    if (s.velocity_x_owner_ns == e.stamp_ns) {
      masked.use_x = false;
    }
    if (!masked.use_x && !masked.use_y) {
      reason = "VELOCITY_X_ALREADY_FUSED";
      return true;
    }
    if (!directional_map_ && handoff_config_.mode != RadarHandoffMode::Off && masked.use_y &&
        s.ownership.radarOwnsVy(e.stamp_ns)) {
      masked.use_y = false;
      if (!masked.use_x) {
        reason = "KISTLER_Y_RADAR_OWNER";
        return true;
      }
    }
    velocity_axes = (masked.use_x ? 1 : 0) | (masked.use_y ? 2 : 0);
    o = optical_.linearize(s.estimate.x, s.held.omega, masked);
    if (rear_model_ == RearModel::DirectionalContact && directional_sim_zero_bin_) {
      if (masked.use_x && masked.xy.x() == 0.) {
        o.R(0, 0) += .01 * .01 / 3.;
      }
      if (masked.use_y && masked.xy.y() == 0.) {
        o.R(o.R.rows() - 1, o.R.cols() - 1) += .01 * .01 / 3.;
      }
    }
    // This physical residual bound precedes the statistical NIS test.
    if (o.residual.cwiseAbs().maxCoeff() > kMaxKistlerResidualMps) {
      reason = "OPTICAL_SPEED_MISMATCH";
      return true;
    }
  } else if (auto wheel_measurement = std::get_if<WheelVelocityMeasurement>(&e.data)) {
    if (directional_map_) {
      s.map_gate.observeWheel(e.stamp_ns,
                              wheel_measurement->speed_m_s,
                              wheel_measurement->valid ? wheel_measurement->raw_max_mps
                                                       : std::numeric_limits<double>::quiet_NaN());
    }
    if (handoff_config_.mode != RadarHandoffMode::Off) {
      s.handoff.wheel_present = true;
      s.handoff.wheel_stamp_ns = e.stamp_ns;
      s.handoff.wheel_median_mps = wheel_measurement->raw_median_mps;
      s.handoff.wheel_max_mps = wheel_measurement->raw_max_mps;
    }
    if (!wheel_.valid(s.estimate.x, s.held.omega, *wheel_measurement)) {
      reason = "WHEEL_INVALID";
      return true;
    }
    if (s.velocity_x_owner_ns == e.stamp_ns) {
      reason = "VELOCITY_X_ALREADY_FUSED";
      return true;
    }
    velocity_axes = 1;
    o = wheel_.linearize(s.estimate.x, s.held.omega, *wheel_measurement);
    // SIM unsigned CAN zero bin: symmetric signed uncertainty, no sign inference.
    if (rear_model_ == RearModel::DirectionalContact && directional_sim_zero_bin_ &&
        wheel_measurement->speed_m_s == 0.) {
      o.R(0, 0) += .00775 * .00775 / 3.;
    }
  } else if (auto radar_measurement = std::get_if<RadarLateralMeasurement>(&e.data)) {
    if (rear_model_ == RearModel::DirectionalContact && !directional_map_) {
      reason = "RADAR_INVALID";
      return true;
    }
    // A new physical scan supersedes old support even on early rejection.
    // Only a successful, strong update below may issue another ticket.
    if (directional_map_) {
      s.map_gate.radar_support = 0;
    }
    if (directional_map_ &&
        (DirectionalMapGate::fresh(e.stamp_ns, s.radar_last_kistler_y_ns, 100000000))) {
      reason = "RADAR_KISTLER_PRIORITY";
      return true;
    }
    const bool handoff_r0 = handoff_config_.mode != RadarHandoffMode::Off &&
                            radar_measurement->quality_points &&
                            radar_measurement->stamp_ns == e.stamp_ns;
    if (handoff_r0) {
      if (!prepareRadar(s, e, o, reason)) {
        return true;
      }
    } else {
      if (radar_measurement->evidence_only) {
        reason = "RADAR_EVIDENCE_ONLY";
        return true;
      }
      if (radar_measurement->stamp_ns != e.stamp_ns || !std::isfinite(radar_measurement->vy_mps) ||
          std::abs(radar_measurement->vy_mps) > .5 ||
          !std::isfinite(radar_measurement->variance_m2s2) ||
          radar_measurement->variance_m2s2 < .0025 || e.stamp_ns - s.held.stamp_ns > 30000000LL) {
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
      o = radarLateralObservation(s.estimate.x, s.held.omega, imu_offset_, *radar_measurement);
    }
  }
  const bool project_map = directional_map_ && o.source == "LIDAR" && o.R.rows() == 6;
  Eigen::MatrixXd map_projection;
  Eigen::VectorXd map_raw;
  double map_heading = 0.;
  double map_f = 1., map_gate_limit = 0.;
  if (project_map) {
    // Full legacy reference gate is evaluated once on a disposable copy.
    Estimate probe = s.estimate;
    const auto gate = josephUpdate(probe, o);
    if (!gate.accepted) {
      s.map_gate.rejectScan();
      if (update) {
        *update = gate;
      }
      reason = o.source + ":" + gate.reason;
      return true;
    }
    map_raw = o.residual;
    map_gate_limit = o.nis_limit;
    map_f = s.map_gate.factor(e.stamp_ns);
    const double heading = s.map_gate.scans.empty()
                               ? std::atan2(s.estimate.x.R(1, 0), s.estimate.x.R(0, 0))
                               : s.map_gate.scans.back().yaw;
    const Eigen::Vector2d u(std::cos(heading), std::sin(heading)), n(-u.y(), u.x());
    map_heading = heading;
    const double fx = s.map_gate.forward.information;
    const double fy = s.map_gate.lateral.information;
    if (fy == 0.) {
      const int rows = fx == 0. ? 4 : 5;
      map_projection = Eigen::MatrixXd::Zero(rows, 6);
      if (rows == 5) {
        map_projection.block<1, 2>(0, 0) = u.transpose();
      }
      map_projection.bottomRightCorner<4, 4>().setIdentity();
      o.residual = (map_projection * o.residual).eval();
      o.H = (map_projection * o.H).eval();
      o.R = (map_projection * o.R * map_projection.transpose()).eval();
      if (rows == 5 && fx < 1.) {
        o.R.row(0) /= std::sqrt(fx);
        o.R.col(0) /= std::sqrt(fx);
      }
    } else if (map_f < 1.) {
      Eigen::MatrixXd T = Eigen::MatrixXd::Identity(6, 6);
      T.topLeftCorner<2, 2>() =
          u * u.transpose() / std::sqrt(fx) + n * n.transpose() / std::sqrt(fy);
      o.R = (T * o.R * T.transpose()).eval();
    }
    o.nis_limit = 0.;
  }
  if (update_trace) {
    update_trace->before = s.estimate;
  }
  auto r = josephUpdate(s.estimate, o);
  if (r.accepted) {
    r.fused_velocity_axes = velocity_axes;
    if (velocity_axes & 1) {
      s.velocity_x_owner_ns = e.stamp_ns;
    }
    const auto* k = std::get_if<OpticalVelocityMeasurement>(&e.data);
    if (k && (velocity_axes & 1)) {
      s.radar_last_kistler_x_ns = e.stamp_ns;
    }
    if (std::holds_alternative<RadarLateralMeasurement>(e.data)) {
      s.radar_y_ns = e.stamp_ns;
    }
    if (k && (velocity_axes & 2)) {
      s.radar_last_kistler_y_ns = e.stamp_ns;
      if (handoff_config_.mode != RadarHandoffMode::Off && !s.ownership.radarOwnsVy(e.stamp_ns)) {
        s.ownership.vy_owner = VyOwner::Kistler;
        s.ownership.vy_valid_until_ns = e.stamp_ns + 100000000LL;
      }
    }
  }
  if (update_trace) {
    update_trace->available = true;
    update_trace->after = s.estimate;
    update_trace->observation = o;
  }
  if (rear_model_ != RearModel::Inertial && r.accepted) {
    if (auto wheel_measurement = std::get_if<WheelVelocityMeasurement>(&e.data)) {
      s.rear.longitudinal(e.stamp_ns, wheel_measurement->speed_m_s);
    } else if (auto optical_measurement = std::get_if<OpticalVelocityMeasurement>(&e.data)) {
      if (velocity_axes & 1) {
        s.rear.longitudinal(e.stamp_ns, optical_measurement->xy.x());
      }
      if (velocity_axes & 2) {
        const auto rate = (s.held.omega - s.estimate.x.bg).eval();
        s.rear.lateral(e.stamp_ns, optical_measurement->xy.y() - rate.cross(optical_offset_).y());
      }
    }
  }
  if (directional_map_ && !r.accepted && o.source == "RADAR") {
    s.handoff.qualification_invalidated = true;
    s.handoff.strong_ready = false;
    s.ownership = {};
  }
  if (directional_map_ && r.accepted) {
    if (const auto* lidar_measurement = std::get_if<LidarPoseMeasurement>(&e.data)) {
      auto& health = s.map_health;
      health.rows = static_cast<int>(o.H.rows());
      health.heading = map_heading;
      health.forward = s.map_gate.forward.information;
      health.lateral = s.map_gate.lateral.information;
      if (health.rows == 6 && map_f >= 1.) {
        health.full_ns = e.stamp_ns;
      }
      s.map_gate.observeScan(
          e.stamp_ns,
          lidar_measurement->p_base.head<2>(),
          std::atan2(lidar_measurement->R_base(1, 0), lidar_measurement->R_base(0, 0)));
    } else if (const auto* optical_measurement = std::get_if<OpticalVelocityMeasurement>(&e.data)) {
      if (velocity_axes & 2) {
        s.handoff.qualification_invalidated = true;
        s.handoff.strong_ready = false;
        s.ownership.vy_owner = VyOwner::Kistler;
        s.ownership.vy_valid_until_ns = e.stamp_ns + 100000000LL;
        const auto rate = (s.held.omega - s.estimate.x.bg).eval();
        s.map_gate.observeSide(e.stamp_ns,
                               optical_measurement->xy.y() - rate.cross(optical_offset_).y());
      }
    } else if (const auto* radar_measurement = std::get_if<RadarLateralMeasurement>(&e.data)) {
      s.map_gate.observeRadar(
          e.stamp_ns, radar_measurement->vy_mps, s.handoff.strong_ready && !s.handoff.conflict);
    }
  }
  if (o.source == "LIDAR") {
    r.observation_dimension = 6;
    r.reliable_projection = Eigen::Matrix<double, 6, 6>::Identity();
    r.raw_innovation = o.residual;
    if (project_map) {
      r.observation_dimension = o.H.rows();
      if (map_projection.rows() > 0) {
        r.reliable_projection = map_projection;
      }
      r.raw_innovation = map_raw;
      r.nis_limit = map_gate_limit;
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
  if (const auto* z = std::get_if<RadarLateralMeasurement>(&e.data);
      z && z->invalid_fit &&
      (!directional_map_ || z->stamp_ns != e.stamp_ns || e.stamp_ns > current().x.stamp_ns)) {
    return {false, "INVALID_RADAR_EVIDENCE", 0, {}};
  }
  if (e.stamp_ns <= base_.estimate.x.stamp_ns) {
    return {false, "OUTSIDE_CHECKPOINT_HISTORY", 0, {}};
  }
  if (seen_.count(e.id)) {
    return {false, "DUPLICATE", 0, {}};
  }
  // Callback-generated IDs alone cannot detect retransmissions. Sensor identity is the
  // Header stamp and observation channel; Kistler x/y split is intentional.
  const auto first = std::lower_bound(
      events_.begin(), events_.end(), e.stamp_ns, [](const SensorEvent& event, int64_t stamp) {
        return event.stamp_ns < stamp;
      });
  for (auto prior_it = first; prior_it != events_.end() && prior_it->stamp_ns == e.stamp_ns;
       ++prior_it) {
    const auto& prior = *prior_it;
    if (prior.data.index() != e.data.index()) {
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
  std::vector<Snapshot> displaced(std::make_move_iterator(snapshots_.begin() + start),
                                  std::make_move_iterator(snapshots_.end()));
  const std::deque<ReplayDecision> displaced_decisions(decisions_.begin() + start,
                                                       decisions_.end());
  auto restore_snapshots = [&]() {
    for (auto& snapshot : displaced) {
      snapshots_.push_back(std::move(snapshot));
    }
  };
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
            !std::get<RadarLateralMeasurement>(e.data).hasReplayEvidence())) &&
          !inserted_update.accepted) {
        events_.erase(events_.begin() + index);
        restore_snapshots();
        decisions_.insert(decisions_.end(), displaced_decisions.begin(), displaced_decisions.end());
        return {false, reason, 0, std::move(inserted_update)};
      }
    }
    // An earlier Kistler/IMU insertion can invalidate a previously fused
    // off-grid Radar event. Keep its decision but undo the propagation split.
    if (i != index && !step_update.accepted &&
        std::holds_alternative<RadarLateralMeasurement>(events_[i].data) &&
        !std::get<RadarLateralMeasurement>(events_[i].data).hasReplayEvidence()) {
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
    restore_snapshots();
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
  // Insertion shifts each retained decision by exactly one slot. Avoid an
  // O(history * replayed) search for every delayed sensor packet.
  size_t revised_index = start + 1;
  for (const auto& old : displaced_decisions) {
    const auto& updated = decisions_[revised_index++];
    // Replayed map weights, basis and NIS can change even on acceptance.
    if ((updated.measurement_accepted &&
         std::holds_alternative<LidarPoseMeasurement>(events_[revised_index - 1].data)) ||
        updated.reason != old.reason || updated.measurement_accepted != old.measurement_accepted ||
        updated.fused_velocity_axes != old.fused_velocity_axes) {
      revised_decisions.push_back(updated);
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
      return advanceWithHeld(out, snapshots_[last].held, t, noise_, why);
    }
    if (events_[i].stamp_ns > t) {
      Snapshot prev = i ? snapshots_[i - 1] : base_;
      std::string why;
      if (!advanceWithHeld(prev.estimate, prev.held, t, noise_, why)) {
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
      if (events_[i - 1].stamp_ns == t && snapshots_[i - 1].estimate.x.stamp_ns == t) {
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
