#include "eskf_localizer/estimation/delayed_replay.hpp"

namespace eskf_localizer {
// All decisions depend on the physical-time prefix. Re-evaluate the gyro
// constraint and displacement whenever an earlier event is revised.
bool DelayedReplay::prepareRadar(Snapshot& s, const SensorEvent& e,
                                 LinearizedObservation& o, std::string& reason) const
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
  if (s.stationary.zuptActive() ||
      (p->suppress_vy_while_stopped && s.stationary.zuptActive())) {
    reset_all();
    s.handoff.conflict = false;
    reason = "RADAR_EVIDENCE_ONLY";
    return false;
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
  const bool fa49 = cfg.mode == RadarHandoffMode::Fa49Control;
  double variance = cfg.conservative_variance;
  bool accept = true;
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
  zz.suppress_vy_while_stopped = true;
  o = radarLateralObservation(s.estimate.x, s.held.omega, imu_offset_, zz);
  reason.clear();
  return true;
}
} // namespace eskf_localizer
