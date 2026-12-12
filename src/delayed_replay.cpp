#include <algorithm>
#include <cmath>
#include <limits>

#include <Eigen/Cholesky>

#include "eskf_localizer/delayed_replay.hpp"

namespace eskf_localizer {

namespace {
constexpr size_t kMaxBufferedEvents = 10000;
constexpr double kMaxKistlerResidualMps = 5.0;

double horizontalYaw(const Eigen::Matrix3d& R)
{
  return std::atan2(R(1, 0), R(0, 0));
}

double wrapRad(double a) { return std::atan2(std::sin(a), std::cos(a)); }

double directionalDistance(const Eigen::VectorXd& residual,
                           const std::vector<double>& bound_diagonal)
{
  double squared = 0.;
  for (Eigen::Index i = 0; i < residual.size(); ++i) {
    squared += residual[i] * residual[i] /
               bound_diagonal[static_cast<size_t>(i)];
  }
  return std::sqrt(squared);
}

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
  if (!(max_step > 0.0) || !std::isfinite(max_step) ||
      held_age > 2.0 * max_step) {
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
    : base_{e, held, {}, {}}, noise_(noise), imu_in_base_(imu_in_base),
      lidar_(imu_in_base), gnss_(gnss_in_imu),
      optical_(optical_in_imu, R_imu_optical), wheel_(imu_in_base)
{
}

/** @brief Clear events, snapshots and duplicate identities at a new initialization. */
void DelayedReplay::reset(const Estimate& e, const ImuSample& held)
{
  base_ = {e, held, {}, {}};
  events_.clear();
  snapshots_.clear();
  decisions_.clear();
  seen_.clear();
}

/** @brief Ensure IMU samples precede measurements when Header times are equal. */
int DelayedReplay::priority(const EventData& d) const
{
  return std::holds_alternative<ImuSample>(d) ? 0 : 1;
}

/**
 * @brief Propagate a snapshot to one event and apply its observation-specific checks.
 * @param s Mutable replay snapshot containing nominal estimate and held IMU sample.
 * @param e Event ordered by its sensor Header time.
 * @param reason Propagation, physical-gate or observation result.
 * @return False for a late event or failed propagation; gated observations still advance time.
 */
bool DelayedReplay::step(Snapshot& s, const SensorEvent& e, std::string& reason,
                         UpdateResult* update,
                         ObservationUpdateTrace* update_trace) const
{
  reason.clear();
  if (update_trace) update_trace->held_imu_stamp_ns = s.held.stamp_ns;
  if (e.stamp_ns < s.estimate.x.stamp_ns) {
    reason = "LATE";
    return false;
  }
  // Raw SIM-8 taps never drive the estimate clock, linearize or touch manager
  // state. They only feed the supervisor's velocity window, even when the
  // corresponding fused measurement is later suppressed.
  if (auto p = std::get_if<OpticalVelocityMeasurement>(&e.data)) {
    if (p->supervisor_only) {
      if (sim8_.enabled())
        sim8_.onOptical(p->stamp_ns, p->xy.x(), p->xy.y(), s.sim8_state);
      reason = "SIM8_SHADOW_ONLY";
      return true;
    }
  } else if (auto p = std::get_if<WheelVelocityMeasurement>(&e.data)) {
    if (p->supervisor_only) {
      if (sim8_.enabled()) sim8_.onWheel(p->stamp_ns, p->speed_m_s, s.sim8_state);
      reason = "SIM8_SHADOW_ONLY";
      return true;
    }
  }
  if (!advanceWithHeld(s.estimate, s.held, e.stamp_ns, noise_, reason)) {
    return false;
  }
  if (auto p = std::get_if<ImuSample>(&e.data)) {
    s.held = *p;
    return true;
  }
  LinearizedObservation o;
  if (auto p = std::get_if<LidarPoseMeasurement>(&e.data)) {
    if (lidar_manager_.config().mode != LidarObservationManager::Mode::LegacyFixed) {
      // Production policy ignores all virtual/robust research event controls.
      const auto before = s.estimate;
      if (!sim8_.enabled()) {
        auto r = lidar_manager_.update(s.estimate, *p, lidar_, s.lidar_state);
        if (update) *update = r;
        if (update_trace) {
          update_trace->available = true; update_trace->before = before;
          update_trace->after = s.estimate;
          update_trace->observation = lidar_.linearize(before.x, *p);
          update_trace->observation.R = r.measurement_covariance;
          if (r.reliable_projection.rows() > 0) {
            const auto A = r.reliable_projection;
            update_trace->observation.residual = A*update_trace->observation.residual.eval();
            update_trace->observation.H = A*update_trace->observation.H.eval();
          }
        }
        reason = "LIDAR:" + r.reason;
        return true;
      }
      // --- SIM-8 C1: observation-side audit/admission, no suppression. ---
      const auto decision = lidar_manager_.evaluate(before.x, *p);
      Sim8CredibilitySupervisor::LidarEvidence ev;
      {
        // Full 6D residual/Jacobian under the configured base R, matching the
        // manager's base_nis. This is evidence only; update() recomputes it.
        auto full = lidar_.linearize(before.x, *p);
        full.R = decision.base_R;
        const Eigen::MatrixXd S = full.H * before.P * full.H.transpose() + full.R;
        Eigen::LDLT<Eigen::MatrixXd> ldlt(S);
        ev.base_nis = (ldlt.info() == Eigen::Success &&
                       (ldlt.vectorD().array() > 0.).all())
            ? full.residual.dot(ldlt.solve(full.residual))
            : std::numeric_limits<double>::infinity();
        ev.r_xy = full.residual.head<3>();
        ev.residual_norm = ev.r_xy.norm();
        ev.residual_valid = full.residual.allFinite();
        ev.prior_base = before.x.p - before.x.R * imu_in_base_;
        ev.prior_yaw = horizontalYaw(before.x.R);
        ev.r_yaw = wrapRad(horizontalYaw(p->R_base) - ev.prior_yaw);
      }
      const bool held = sim8_.residualHold(before, *p, decision, ev,
                                           s.lidar_state, s.sim8_state);
      if (held) {
        // Keep the prediction: do not update the accepted NDT pose, the manager
        // state or d_P_window. Only append the propagated/raw poses.
        sim8_.onLidarHeld(*p, s.estimate, ev.prior_base, ev.residual_norm,
                          s.sim8_state);
        if (update) {
          UpdateResult held_result;
          held_result.reason = "SIM8_UNEXPLAINED_RESIDUAL";
          *update = std::move(held_result);
        }
        reason = "LIDAR:SIM8_UNEXPLAINED_RESIDUAL";
        return true;
      }
      sim8_.onLidarPreview(before, *p, decision, ev, s.lidar_state, s.sim8_state);
      if (s.sim8_state.frame_reject_sentinel_unverified) {
        // A substituted sentinel that failed evidence admission is rejected
        // without touching the manager or the estimate (§7.2/§7.7).
        UpdateResult rejected;
        rejected.reason = "SIM8_SENTINEL_UNVERIFIED";
        const Eigen::Vector3d post_base = s.estimate.x.p - s.estimate.x.R * imu_in_base_;
        sim8_.onLidarApplied(rejected, s.estimate, post_base, s.sim8_state);
        if (update) *update = std::move(rejected);
        reason = "LIDAR:SIM8_SENTINEL_UNVERIFIED";
        return true;
      }
      const bool bypass = s.sim8_state.frame_bypass_monitor;
      const bool force = s.sim8_state.frame_force_usable;
      // The phase machine must advance on every admissible frame, but the two
      // Snapshot copies are only needed when C2 is configured.
      Sim8CredibilitySupervisor::RecoveryCommand cmd;
      Snapshot pre_cmd;
      if (sim8_.config().recovery.enable) {
        pre_cmd = s;
        cmd = sim8_.recoveryCommand(before, *p, decision, ev, s.lidar_state,
                                    s.sim8_state);
      }
      if (cmd.active) {
        const Snapshot post_cmd = s;
        // --- SIM-8 C2: bounded prior inflation, base-R Joseph update. ---
        Eigen::Vector2d dp_init(s.sim8_state.d_P_init[0], s.sim8_state.d_P_init[1]);
        if (dp_init.norm() < 1e-9) {
          dp_init = Eigen::Vector2d(s.sim8_state.d_P_candidate[0],
                                    s.sim8_state.d_P_candidate[1]);
        }
        Eigen::Matrix<double, 15, 1> axis = Eigen::Matrix<double, 15, 1>::Zero();
        axis(0) = cmd.u.x();
        axis(1) = cmd.u.y();
        double beta = cmd.beta;
        bool corrected = false;
        std::string fail;
        UpdateResult c2;
        for (int attempt = 0; attempt <= 3; ++attempt) {
          s = post_cmd;
          Estimate trial = s.estimate;
          trial.P += beta * axis * axis.transpose();
          const Eigen::Vector3d prior_p = s.estimate.x.p;
          // Bypass monitor action and bounded R inflation on recovery frames;
          // the manager still advances monitor counters (§8.5).
          auto r = lidar_manager_.update(trial, *p, lidar_, s.lidar_state, true,
                                         force, &decision, true);
          if (!r.accepted) {
            s = pre_cmd;
            fail = "SIM8_CORRECTION_REJECTED";
            c2 = std::move(r);
            break;
          }
          const Eigen::Vector2d delta(trial.x.p.x() - prior_p.x(),
                                      trial.x.p.y() - prior_p.y());
          if (!(delta.dot(dp_init) < 0.0)) {
            s = pre_cmd;
            fail = "SIM8_SIGN_ERROR";
            c2 = std::move(r);
            break;
          }
          if (delta.norm() > 1.05 * cmd.c_max) {
            beta *= 0.5;
            if (!(beta > 0.0) || attempt == 3) {
              s = pre_cmd;
              fail = "SIM8_LIMIT_RETRY_FAILED";
              c2 = std::move(r);
            }
            continue;
          }
          s.estimate = trial;
          const Eigen::Vector3d post_base =
              trial.x.p - trial.x.R * imu_in_base_;
          sim8_.onLidarApplied(r, s.estimate, post_base, s.sim8_state);
          sim8_.onRecoveryAccepted(delta, cmd.c_max, beta, p->stamp_ns,
                                   s.sim8_state);
          c2 = std::move(r);
          corrected = true;
          break;
        }
        if (!corrected) {
          c2.accepted = false;
          c2.reason = fail;
          if (update) *update = c2;
          if (update_trace) {
            update_trace->available = true;
            update_trace->before = before;
            update_trace->after = s.estimate;
            update_trace->observation = lidar_.linearize(before.x, *p);
            update_trace->observation.R = decision.R;
          }
          reason = "LIDAR:" + fail;
          return true;
        }
        if (update) *update = c2;
        if (update_trace) {
          update_trace->available = true; update_trace->before = before;
          update_trace->after = s.estimate;
          update_trace->observation = lidar_.linearize(before.x, *p);
          update_trace->observation.R = c2.measurement_covariance;
          if (c2.reliable_projection.rows() > 0) {
            const auto A = c2.reliable_projection;
            update_trace->observation.residual = A*update_trace->observation.residual.eval();
            update_trace->observation.H = A*update_trace->observation.H.eval();
          }
        }
        reason = "LIDAR:" + c2.reason;
        return true;
      }
      auto r = lidar_manager_.update(s.estimate, *p, lidar_, s.lidar_state, bypass,
                                     force, &decision);
      if (update) *update = r;
      if (update_trace) {
        update_trace->available = true; update_trace->before = before;
        update_trace->after = s.estimate;
        update_trace->observation = lidar_.linearize(before.x, *p);
        update_trace->observation.R = r.measurement_covariance;
        if (r.reliable_projection.rows() > 0) {
          const auto A = r.reliable_projection;
          update_trace->observation.residual = A*update_trace->observation.residual.eval();
          update_trace->observation.H = A*update_trace->observation.H.eval();
        }
      }
      const Eigen::Vector3d post_base = s.estimate.x.p - s.estimate.x.R * imu_in_base_;
      sim8_.onLidarApplied(r, s.estimate, post_base, s.sim8_state);
      reason = "LIDAR:" + r.reason;
      return true;
    }
    o = lidar_.linearize(s.estimate.x, *p);
    o.capture_update_matrices = lidar_manager_.config().capture_update_matrices;
    // SIM-7 mechanism-only quality rejection must also exercise the active
    // LegacyFixed path used by the SIM-1 baseline. It is deliberately gated
    // on valid, converged matcher output and leaves the default path untouched.
    const auto& injection = lidar_manager_.config().sim7_quality_reject;
    if (injection.enable && p->matcher_valid.value_or(false) &&
        p->converged.value_or(false) && p->stamp_ns > 0) {
      if (s.lidar_state.first_lidar_stamp_ns == 0)
        s.lidar_state.first_lidar_stamp_ns = p->stamp_ns;
      const double relative_s = static_cast<double>(
          p->stamp_ns - s.lidar_state.first_lidar_stamp_ns) * 1e-9;
      if (relative_s >= injection.start_s && relative_s < injection.end_s) {
        if (update) {
          UpdateResult raw;
          raw.reason = "SIM7_QUALITY_REJECT_INJECTION";
          raw.quality = "SUSPECT";
          raw.quality_reason = raw.reason;
          raw.fusion_state = "LEGACY";
          raw.raw_innovation = raw.innovation = o.residual;
          raw.base_measurement_covariance = raw.measurement_covariance = o.R;
          raw.gate_measurement_covariance = o.R;
          raw.nis_limit = o.nis_limit;
          raw.projected_state_covariance = o.H * s.estimate.P * o.H.transpose();
          raw.innovation_covariance = raw.projected_state_covariance + o.R;
          raw.nis = raw.raw_nis = o.residual.dot(
              raw.innovation_covariance.ldlt().solve(o.residual));
          raw.reliable_projection = Eigen::Matrix<double,6,6>::Identity();
          raw.observation_dimension = 6;
          if (o.capture_update_matrices) {
            raw.prior_state_covariance = s.estimate.P;
            raw.observation_jacobian = o.H;
          }
          if (p->input_covariance) raw.input_measurement_covariance = *p->input_covariance;
          *update = std::move(raw);
        }
        reason = "LIDAR_SIM7_QUALITY_REJECT_INJECTION";
        return true;
      }
    }
    if (!lidar_.physicalGate(s.estimate.x, *p)) {
      if (update) {
        UpdateResult raw;
        raw.reason="PHYSICAL_GATE"; raw.quality="UNASSESSED_LEGACY";
        raw.quality_reason="LEGACY_FIXED"; raw.fusion_state="LEGACY";
        raw.raw_innovation=raw.innovation=o.residual;
        raw.base_measurement_covariance=raw.measurement_covariance=o.R;
        raw.gate_measurement_covariance=o.R; raw.nis_limit=o.nis_limit;
        raw.projected_state_covariance=o.H*s.estimate.P*o.H.transpose();
        raw.innovation_covariance=raw.projected_state_covariance+o.R;
        if (o.capture_update_matrices) {
          raw.prior_state_covariance=s.estimate.P; raw.observation_jacobian=o.H;
        }
        raw.nis=raw.raw_nis=o.residual.dot(raw.innovation_covariance.ldlt().solve(o.residual));
        raw.reliable_projection=Eigen::Matrix<double,6,6>::Identity();
        raw.observation_dimension=6;
        if(p->input_covariance) raw.input_measurement_covariance=*p->input_covariance;
        *update=std::move(raw);
      }
      reason = "LIDAR_PHYSICAL_GATE";
      return true;
    }
  } else if (auto p = std::get_if<GnssMeasurement>(&e.data)) {
    if (!gnss_.valid(*p)) {
      reason = "GNSS_UNAVAILABLE";
      return true;
    }
    o = gnss_.linearize(s.estimate.x, *p);
  } else if (auto p = std::get_if<OpticalVelocityMeasurement>(&e.data)) {
    if (sim8_.enabled() && sim8_.opticalVeto(s.sim8_state)) {
      // §6.3 pre-fusion suppression; the shadow tap above still feeds detection.
      reason = "SIM8_SUPPRESSED";
      return true;
    }
    if (!optical_.valid(*p)) {
      reason = "KISTLER_INVALID";
      return true;
    }
    o = optical_.linearize(s.estimate.x, s.held.omega, *p);
    // This physical residual bound precedes the statistical NIS test.
    if (o.residual.cwiseAbs().maxCoeff() > kMaxKistlerResidualMps) {
      reason = "OPTICAL_SPEED_MISMATCH";
      return true;
    }
  } else if (auto p = std::get_if<WheelVelocityMeasurement>(&e.data)) {
    if (sim8_.enabled() && sim8_.wheelVeto(s.sim8_state)) {
      // §6.3 WHEEL_FAULT, or OPTICAL_FAULT with fallback=false (pure IMU).
      reason = "SIM8_SUPPRESSED_WHEEL";
      return true;
    }
    if (!wheel_.valid(s.estimate.x, s.held.omega, *p)) {
      reason = "WHEEL_INVALID";
      return true;
    }
    o = wheel_.linearize(s.estimate.x, s.held.omega, *p);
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
  Eigen::VectorXd raw;
  double robust_distance = 0.;
  double raw_nis = 0.;
  if (e.robust_mode != SensorEvent::RobustMode::None) {
    raw = o.residual;
    if (e.robust_bound_diagonal.size() != static_cast<size_t>(o.residual.size()) ||
        !std::all_of(e.robust_bound_diagonal.begin(), e.robust_bound_diagonal.end(),
                     [](double x) { return std::isfinite(x) && x > 0.; })) {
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
          o.residual.tail<3>(), std::vector<double>(e.robust_bound_diagonal.begin() + 3,
                                                    e.robust_bound_diagonal.end()));
      robust_distance = std::max(d_pos, d_rot);
      if (d_pos > 1.) o.residual.head<3>() = s.estimate.x.R * (body_position / d_pos);
      if (d_rot > 1.) o.residual.tail<3>() /= d_rot;
    } else {
      robust_distance = directionalDistance(o.residual, e.robust_bound_diagonal);
      if (robust_distance > 1.) o.residual /= robust_distance;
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
      if (update) *update = raw_result;
      reason = o.source + ":" + raw_result.reason;
      return true;
    }
    // Reduced residual with unchanged R would contract P as if the full
    // physical innovation had been trusted. Inflate R when clipping occurs.
    if (robust_distance > 1.) o.R *= robust_distance * robust_distance;
    o.nis_limit = 0.;  // the original innovation already passed its NIS gate
  } else if (e.robust_mode == SensorEvent::RobustMode::FarReference) {
    // Reference-style clipping still uses the existing ESKF update gate, but
    // retain raw NIS for a direct comparison with the controlled candidate.
    Estimate probe = s.estimate;
    LinearizedObservation raw_observation = o;
    raw_observation.residual = raw;
    raw_observation.R = gate_R;
    raw_nis = josephUpdate(probe, raw_observation).nis;
  }
  const Estimate update_before = s.estimate;
  const uint16_t research_gain_rows = o.source == "KISTLER" &&
      e.stamp_ns >= research_kistler_gain_start_ns_ &&
      e.stamp_ns < research_kistler_gain_end_ns_
      ? research_kistler_gain_zero_rows_ : 0;
  auto r = josephUpdate(s.estimate, o, research_gain_rows);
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
  if (o.source == "LIDAR") {
    const auto& z=std::get<LidarPoseMeasurement>(e.data);
    r.quality="UNASSESSED_LEGACY"; r.quality_reason="LEGACY_FIXED"; r.fusion_state="LEGACY";
    r.observation_dimension=6; r.base_measurement_covariance=lidar_.linearize(update_before.x,z).R;
    r.reliable_projection=Eigen::Matrix<double,6,6>::Identity();
    if (z.input_covariance) r.input_measurement_covariance=*z.input_covariance;
    if (e.robust_mode == SensorEvent::RobustMode::None) {
      r.raw_innovation=o.residual; r.raw_nis=r.nis; r.gate_measurement_covariance=o.R;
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
ReplayResult DelayedReplay::ingest(const SensorEvent& e,
                                   ObservationUpdateTrace* update_trace)
{
  if (update_trace) *update_trace = ObservationUpdateTrace{};
  if (const auto* z=std::get_if<LidarPoseMeasurement>(&e.data)) {
    if (lidar_manager_.config().mode != LidarObservationManager::Mode::LegacyFixed &&
        z->stamp_ns != e.stamp_ns) return {false,"LIDAR_HEADER_MISMATCH",0,{}};
  }
  if (e.stamp_ns <= base_.estimate.x.stamp_ns) {
    return {false, "OUTSIDE_CHECKPOINT_HISTORY", 0, {}};
  }
  if (seen_.count(e.id)) {
    return {false, "DUPLICATE", 0, {}};
  }
  // Callback-generated IDs differ for retransmissions. Sensor identity is the
  // Header stamp and observation channel; Kistler x/y split is intentional.
  for (const auto& prior : events_) {
    if (prior.stamp_ns != e.stamp_ns || prior.data.index() != e.data.index()) {
      continue;
    }
    const auto* a = std::get_if<OpticalVelocityMeasurement>(&prior.data);
    const auto* b = std::get_if<OpticalVelocityMeasurement>(&e.data);
    if (a && b) {
      // A normal tap and its shadow share a Header but are distinct identities;
      // two shadows (or two normal events) of the same split are duplicates.
      if (a->use_x == b->use_x && a->use_y == b->use_y &&
          a->supervisor_only == b->supervisor_only) {
        return {false, "DUPLICATE_HEADER_STAMP", 0, {}};
      }
      continue;
    }
    const auto* wa = std::get_if<WheelVelocityMeasurement>(&prior.data);
    const auto* wb = std::get_if<WheelVelocityMeasurement>(&e.data);
    if (wa && wb) {
      if (wa->supervisor_only == wb->supervisor_only) {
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
  const std::deque<ReplayDecision> displaced_decisions(
      decisions_.begin() + start, decisions_.end());
  while (snapshots_.size() > start) {
    snapshots_.pop_back();
  }
  while (decisions_.size() > start) decisions_.pop_back();
  Snapshot s = start == 0 ? base_ : snapshots_.back();
  std::string reason;
  std::string inserted_reason;
  size_t replayed = 0;
  UpdateResult inserted_update;
  bool blocked = false;
  const auto decision_of = [](const SensorEvent& ev, const std::string& why,
                              const UpdateResult& u) {
    ReplayDecision decision{ev.id, ev.stamp_ns, why, u.accepted, u.nis,
                            Eigen::Vector3d::Constant(
                                std::numeric_limits<double>::quiet_NaN())};
    if (u.measurement_covariance.rows() == 6 && u.measurement_covariance.cols() == 6) {
      decision.covariance_diagonal << u.measurement_covariance(0,0),
          u.measurement_covariance(1,1), u.measurement_covariance(5,5);
    }
    return decision;
  };
  for (size_t i = start; i < events_.size(); ++i) {
    UpdateResult step_update;
    if (!step(s, events_[i], reason, &step_update,
              i == index ? update_trace : nullptr)) {
      blocked = true;
      break;
    }
    if (i == index) {
      inserted_reason = reason;
      inserted_update = std::move(step_update);
    }
    decisions_.push_back(decision_of(events_[i], reason,
        i == index ? inserted_update : step_update));
    snapshots_.push_back(s);
    ++replayed;
  }
  if (blocked) {
    events_.erase(events_.begin() + index);
    while (snapshots_.size() > start) {
      snapshots_.pop_back();
    }
    while (decisions_.size() > start) decisions_.pop_back();
    snapshots_.insert(snapshots_.end(), displaced.begin(), displaced.end());
    decisions_.insert(decisions_.end(), displaced_decisions.begin(), displaced_decisions.end());
    // The inserted event did not commit. Do not expose its temporary update as
    // an observation correction when a later replay step forced transaction rollback.
    if (update_trace) *update_trace = ObservationUpdateTrace{};
    return {false, reason == "IMU_INTERVAL" ? "DEFERRED_IMU_GAP" : reason, replayed, {}};
  }
  // A successful replay commits the inserted event exactly once, then moves
  // the checkpoint forward while retaining the configured rollback horizon.
  seen_.insert(e.id);
  std::vector<ReplayDecision> revised_decisions;
  for (const auto& old : displaced_decisions) {
    const auto updated = finalDecision(old.id);
    if (updated && (updated->reason != old.reason ||
                    updated->measurement_accepted != old.measurement_accepted)) {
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
          std::move(inserted_update), std::move(revised_decisions)};
}

std::optional<ReplayDecision> DelayedReplay::finalDecision(uint64_t event_id) const
{
  for (const auto& decision : decisions_) {
    if (decision.id == event_id) return decision;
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
      return true;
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

bool DelayedReplay::atAfterEvents(int64_t t, Estimate& out,
                                  ImuSample* held_out) const
{
  if (!at(t, out)) return false;
  if (held_out) *held_out = base_.held;
  for (size_t i = events_.size(); i > 0; --i) {
    if (events_[i - 1].stamp_ns <= t) {
      if (events_[i - 1].stamp_ns == t) out = snapshots_[i - 1].estimate;
      if (held_out) *held_out = snapshots_[i - 1].held;
      break;
    }
  }
  return true;
}

} // namespace eskf_localizer
