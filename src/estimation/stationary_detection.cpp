#include "eskf_localizer/estimation/stationary_detection.hpp"

#include <cmath>
#include <stdexcept>

namespace eskf_localizer {

const char* stationaryStateName(StationaryState state)
{
  switch (state) {
    case StationaryState::MOVING:
      return "MOVING";
    case StationaryState::STOP_CANDIDATE:
      return "STOP_CANDIDATE";
    case StationaryState::TRANSLATION_STOPPED:
      return "TRANSLATION_STOPPED";
    case StationaryState::INERTIALLY_STATIC:
      return "INERTIALLY_STATIC";
    case StationaryState::UNCERTAIN:
      return "UNCERTAIN";
  }
  return "UNKNOWN";
}

bool StationaryConfig::valid(std::string* reason) const
{
  const auto fail = [&](const char* why) {
    if (reason) {
      *reason = why;
    }
    return false;
  };
  if (!std::isfinite(ndt_horizontal_variance_scale) ||
      ndt_horizontal_variance_scale < 1.0 ||
      (ndt_horizontal_variance_scale > 1.0 &&
       (!enabled || !strict_radar_stop || lidar_isolation))) {
    return fail("NDT horizontal variance scale requires strict Radar stop without isolation");
  }
  if ((first_zupt_half_information || creep_ndt_lateral_variance_scale > 1.0) &&
      (!enabled || !strict_radar_stop || lidar_isolation)) {
    return fail("stationary research options require strict Radar stop without isolation");
  }
  if (!std::isfinite(creep_ndt_lateral_variance_scale) ||
      creep_ndt_lateral_variance_scale < 1.0) {
    return fail("invalid creep NDT lateral variance scale");
  }
  if (soft_zupt && (!enabled || !strict_radar_stop || lidar_isolation)) {
    return fail("soft ZUPT requires enabled strict Radar stop without isolation");
  }
  if (!(enter_duration_ns >= 0) || !(static_enter_duration_ns >= 0)) {
    return fail("negative stationary duration");
  }
  if (min_stop_sources < 2 || min_stop_sources > 4) {
    return fail("stationary min_stop_sources must be 2..4");
  }
  if (!(std::isfinite(strict_stop_speed_mps) && strict_stop_speed_mps > 0. &&
        std::isfinite(strict_motion_speed_mps) &&
        strict_motion_speed_mps > strict_stop_speed_mps)) {
    return fail("invalid strict radar stop/motion thresholds");
  }
  const int64_t freshness[] = {imu_freshness_ns,
                               wheel_freshness_ns,
                               kistler_freshness_ns,
                               lidar_freshness_ns,
                               radar_freshness_ns};
  for (const int64_t ns : freshness) {
    if (!(ns > 0)) {
      return fail("stationary freshness must be positive");
    }
  }
  if (radar_latency_ns < 0 || radar_latency_ns >= radar_freshness_ns) {
    return fail("stationary radar latency must be in [0, freshness)");
  }
  if (!(lidar_min_interval_ns > 0) || !(lidar_max_interval_ns > lidar_min_interval_ns)) {
    return fail("invalid stationary lidar scan interval");
  }
  if (!(lidar_motion_window_ns >= lidar_min_interval_ns) ||
      !(lidar_motion_window_ns <= lidar_max_interval_ns) ||
      !(lidar_motion_min_samples >= 2)) {
    return fail("invalid stationary lidar motion window");
  }
  const auto positive = [](double v) { return std::isfinite(v) && v > 0.; };
  if (!positive(enter_speed_mps) || !positive(lidar_enter_speed_mps) ||
      !positive(lidar_exit_speed_mps) || !positive(exit_speed_mps) ||
      !(lidar_enter_speed_mps <= lidar_exit_speed_mps) ||
      !(enter_speed_mps <= exit_speed_mps)) {
    return fail("invalid stationary speed thresholds");
  }
  if (!positive(imu_enter_gyro_rad_s) || !positive(imu_static_gyro_rad_s) ||
      !positive(imu_exit_gyro_rad_s) || !(imu_static_gyro_rad_s <= imu_enter_gyro_rad_s) ||
      !(imu_enter_gyro_rad_s <= imu_exit_gyro_rad_s)) {
    return fail("invalid stationary gyro thresholds");
  }
  if (!positive(imu_enter_accel_dev_mps2) || !positive(imu_static_accel_dev_mps2) ||
      !positive(imu_exit_accel_dev_mps2) ||
      !(imu_static_accel_dev_mps2 <= imu_enter_accel_dev_mps2) ||
      !(imu_enter_accel_dev_mps2 <= imu_exit_accel_dev_mps2)) {
    return fail("invalid stationary accel thresholds");
  }
  if (!(std::isfinite(zupt_stddev_mps) && zupt_stddev_mps >= 0.002 && zupt_stddev_mps <= 0.5)) {
    return fail("stationary zupt_stddev_mps outside [0.002,0.5]");
  }
  if (!(zupt_interval_ns >= 1000000LL) || !(zupt_interval_ns <= 1000000000LL)) {
    return fail("stationary zupt_interval_ns outside [1ms,1s]");
  }
  if (!(std::isfinite(zupt_nis_limit) && zupt_nis_limit > 0.) ||
      !(std::isfinite(static_nis_limit) && static_nis_limit > 0.)) {
    return fail("invalid stationary NIS limit");
  }
  if (!(std::isfinite(static_noise_multiplier) && static_noise_multiplier >= 0.05 &&
        static_noise_multiplier <= 100.)) {
    return fail("stationary static_noise_multiplier outside [0.05,100]");
  }
  return true;
}

void StationaryDetector::observeImu(const ImuSample& sample, const StationaryConfig& config)
{
  if (!config.enabled) {
    return;
  }
  imu_seen_ = true;
  imu_stamp_ns_ = sample.stamp_ns;
  gyro_norm_rad_s_ = sample.omega.norm();
  force_norm_mps2_ = sample.force.norm();
}

void StationaryDetector::observeWheel(int64_t stamp_ns,
                                      double speed_mps,
                                      bool raw_valid,
                                      bool semantic_valid,
                                      const StationaryConfig& config)
{
  if (!config.enabled) {
    return;
  }
  wheel_.stamp_ns = stamp_ns;
  wheel_.speed_mps = speed_mps;
  wheel_.valid = raw_valid && semantic_valid && std::isfinite(speed_mps);
  wheel_.complete = raw_valid && semantic_valid;
}

void StationaryDetector::observeKistler(int64_t stamp_ns,
                                        bool valid,
                                        double planar_speed_mps,
                                        const StationaryConfig& config)
{
  if (!config.enabled) {
    return;
  }
  kistler_.stamp_ns = stamp_ns;
  kistler_.speed_mps = planar_speed_mps;
  kistler_.valid = valid && std::isfinite(planar_speed_mps);
  kistler_.complete = valid;
}

void StationaryDetector::observeLidarRaw(int64_t stamp_ns, const Eigen::Vector2d& p_xy)
{
  if (!lidar_raw_.empty() && stamp_ns <= lidar_raw_.back().stamp_ns) {
    return;
  }
  lidar_raw_.push_back({stamp_ns, p_xy});
  while (lidar_raw_.size() > 128) lidar_raw_.pop_front();
}

void StationaryDetector::observeLidarAccepted(int64_t stamp_ns,
                                              const Eigen::Vector2d& p_xy,
                                              const StationaryConfig& config)
{
  if (!config.enabled) {
    return;
  }
  if (!lidar_accepted_.empty() && stamp_ns <= lidar_accepted_.back().stamp_ns) {
    return;
  }
  if (!lidar_accepted_.empty() &&
      stamp_ns - lidar_accepted_.back().stamp_ns > config.lidar_max_interval_ns) {
    lidar_accepted_.clear();
  }
  lidar_accepted_.push_back({stamp_ns, p_xy});
  while (lidar_accepted_.size() > 128) lidar_accepted_.pop_front();
}

bool StationaryDetector::windowSpeed(const std::deque<LidarPoint>& points,
                                     int64_t now_ns,
                                     const StationaryConfig& config,
                                     double* speed_mps)
{
  if (points.size() < static_cast<size_t>(config.lidar_motion_min_samples)) {
    return false;
  }
  const LidarPoint& newest = points.back();
  if (!fresh(now_ns, newest.stamp_ns, config.lidar_freshness_ns)) {
    return false;
  }
  const int64_t oldest_allowed = now_ns - config.lidar_motion_window_ns;
  auto first = points.begin();
  while (first != points.end() && first->stamp_ns < oldest_allowed) ++first;
  const size_t count = static_cast<size_t>(points.end() - first);
  if (count < static_cast<size_t>(config.lidar_motion_min_samples)) {
    return false;
  }
  const int64_t span_ns = newest.stamp_ns - first->stamp_ns;
  if (span_ns < config.lidar_motion_window_ns * 4 / 5) {
    return false;
  }
  const double speed = (newest.xy - first->xy).norm() / (span_ns * 1e-9);
  if (!std::isfinite(speed)) {
    return false;
  }
  *speed_mps = speed;
  return true;
}

void StationaryDetector::observeRadar(int64_t stamp_ns,
                                      bool valid,
                                      bool planar_complete,
                                      double speed_mps,
                                      const StationaryConfig& config,
                                      int64_t available_ns)
{
  if (!config.enabled) {
    return;
  }
  // A 16-17 Hz source overwrites the latest slot before its 90 ms maturity.
  // Keep a bounded sensor-time history in the replay snapshot instead.
  if (!radar_history_.empty() && stamp_ns <= radar_history_.back().stamp_ns) return;
  radar_history_.push_back({stamp_ns, speed_mps,
                            valid && std::isfinite(speed_mps), planar_complete,
                            std::max(stamp_ns, available_ns)});
  while (radar_history_.size() > 16) radar_history_.pop_front();
}

void StationaryDetector::evaluate(int64_t now_ns,
                                  const StationaryConfig& config,
                                  double gravity_norm_mps2)
{
  if (!config.enabled) {
    state_ = StationaryState::MOVING;
    state_since_ns_ = 0;
    resetCandidate();
    return;
  }
  const bool imu_fresh = imu_seen_ && fresh(now_ns, imu_stamp_ns_, config.imu_freshness_ns);
  const bool force_valid = std::isfinite(force_norm_mps2_) && force_norm_mps2_ > 0.;
  const double gyro = std::isfinite(gyro_norm_rad_s_) ? gyro_norm_rad_s_
                                                       : std::numeric_limits<double>::infinity();
  const double accel_dev =
      force_valid ? std::abs(force_norm_mps2_ - gravity_norm_mps2)
                  : std::numeric_limits<double>::infinity();

  const bool imu_quiet = imu_fresh && gyro <= config.imu_enter_gyro_rad_s &&
                         accel_dev <= config.imu_enter_accel_dev_mps2;
  const bool imu_static_quiet = imu_fresh && gyro <= config.imu_static_gyro_rad_s &&
                                accel_dev <= config.imu_static_accel_dev_mps2;
  bool motion = imu_fresh && (gyro > config.imu_exit_gyro_rad_s ||
                              accel_dev > config.imu_exit_accel_dev_mps2);

  int stop_sources = 0;
  bool conflict = false;
  const auto inspect = [&](const Evidence& evidence,
                           int64_t life_ns,
                           double enter_threshold,
                           bool require_complete,
                           int64_t latency_ns) {
    if (!(evidence.valid && evidence.stamp_ns >= 0 && std::isfinite(evidence.speed_mps))) {
      return;
    }
    if (now_ns < evidence.stamp_ns + latency_ns) {
      return;
    }
    if (!fresh(now_ns, evidence.stamp_ns, std::max(life_ns, latency_ns))) {
      return;
    }
    const double speed = std::abs(evidence.speed_mps);
    if (speed > config.exit_speed_mps) {
      motion = true;
      conflict = true;
      return;
    }
    if (require_complete && !evidence.complete) {
      return;
    }
    if (speed <= enter_threshold) {
      ++stop_sources;
    }
  };
  if (!config.strict_radar_stop) {
    inspect(wheel_, config.wheel_freshness_ns, config.enter_speed_mps, true, 0);
    inspect(kistler_, config.kistler_freshness_ns, config.enter_speed_mps, true, 0);
  }
  double lidar_speed = std::numeric_limits<double>::infinity();
  if (windowSpeed(lidar_accepted_, now_ns, config, &lidar_speed)) {
    if (lidar_speed > config.lidar_exit_speed_mps) {
      motion = true;
      conflict = true;
    } else if (!config.strict_radar_stop && lidar_speed <= config.lidar_enter_speed_mps) {
      ++stop_sources;
    }
  }
  bool radar_stop = false;
  bool radar_ready = false;
  last_radar_stop_ = false;
  last_independent_stop_ = false;
  last_radar_stamp_ns_ = -1;
  last_radar_available_ns_ = -1;
  for (auto it = radar_history_.rbegin(); it != radar_history_.rend(); ++it) {
    if (now_ns < it->available_ns) continue;
    // Available physical motion vetoes immediately; only stop evidence waits
    // for the configured 90 ms maturity. Never use an unarrived sample.
    if (config.strict_radar_stop && it->valid && it->complete &&
        fresh(now_ns, it->stamp_ns, config.radar_freshness_ns) &&
        std::abs(it->speed_mps) >= config.strict_motion_speed_mps) {
      motion = true;
      conflict = true;
    }
    if (now_ns < it->stamp_ns + config.radar_latency_ns) continue;
    last_radar_stamp_ns_ = it->stamp_ns;
    last_radar_available_ns_ = it->available_ns;
    radar_ready = it->valid && it->complete &&
                  fresh(now_ns, it->stamp_ns, config.radar_freshness_ns);
    if (config.strict_radar_stop) {
      radar_stop = radar_ready && std::abs(it->speed_mps) <= config.strict_stop_speed_mps;
    } else {
      inspect(*it, config.radar_freshness_ns, config.enter_speed_mps, true, 0);
    }
    break;
  }
  if (config.strict_radar_stop) {
    const auto vote = [&](const Evidence& e, int64_t life_ns) {
      if (!(e.valid && e.complete && fresh(now_ns, e.stamp_ns, life_ns))) return false;
      if (std::abs(e.speed_mps) >= config.strict_motion_speed_mps) {
        motion = true;
        conflict = true;
      }
      return std::abs(e.speed_mps) <= config.strict_stop_speed_mps;
    };
    const bool independent_stop = vote(wheel_, config.wheel_freshness_ns) |
                                  vote(kistler_, config.kistler_freshness_ns);
    stop_sources = static_cast<int>(radar_stop) + static_cast<int>(independent_stop);
    last_radar_stop_ = radar_stop;
    last_independent_stop_ = independent_stop;
  }

  double lidar_raw_speed = std::numeric_limits<double>::infinity();
  if (windowSpeed(lidar_raw_, now_ns, config, &lidar_raw_speed) &&
      lidar_raw_speed > config.lidar_exit_speed_mps) {
    motion = true;
    conflict = true;
  }
  // A fast displacement must veto entry before a full positive-stop window
  // exists. This short pair is never counted as a stop source.
  const auto fast_pair = [&](const std::deque<LidarPoint>& points) {
    if (points.size() < 4 ||
        !fresh(now_ns, points.back().stamp_ns, config.lidar_freshness_ns)) return false;
    Eigen::Vector2d prev = Eigen::Vector2d::Zero();
    for (size_t i = points.size() - 3; i < points.size(); ++i) {
      const auto& a = points[i - 1];
      const auto& b = points[i];
      const int64_t dt = b.stamp_ns - a.stamp_ns;
      const Eigen::Vector2d step = b.xy - a.xy;
      if (dt < config.lidar_min_interval_ns || dt > config.lidar_max_interval_ns ||
          step.norm() / (dt * 1e-9) <= config.lidar_exit_speed_mps ||
          (i > points.size() - 3 && step.dot(prev) <= 0.)) return false;
      prev = step;
    }
    return true;
  };
  if (fast_pair(lidar_raw_) || fast_pair(lidar_accepted_)) {
    motion = true;
    conflict = true;
  }

  const bool stop_evidence = stop_sources >= config.min_stop_sources && !motion;
  const bool candidate = imu_fresh && imu_quiet && stop_evidence;

  last_stop_sources_ = stop_sources;
  last_conflict_ = conflict;
  last_imu_fresh_ = imu_fresh;
  last_imu_quiet_ = imu_quiet;
  last_imu_static_quiet_ = imu_static_quiet;
  last_stop_evidence_ = stop_evidence;
  last_radar_fresh_complete_ = radar_ready;
  last_fresh_ = imu_fresh && stop_evidence;
  last_gyro_norm_rad_s_ = gyro;
  last_accel_dev_mps2_ = accel_dev;

  if (motion) {
    setState(StationaryState::MOVING, now_ns);
    resetCandidate();
    return;
  }

  switch (state_) {
    case StationaryState::MOVING:
      resetCandidate();
      if (candidate) {
        setState(StationaryState::STOP_CANDIDATE, now_ns);
        candidate_since_ns_ = now_ns;
      }
      break;
    case StationaryState::STOP_CANDIDATE:
      if (!candidate) {
        setState(StationaryState::MOVING, now_ns);
        resetCandidate();
      } else if (now_ns - candidate_since_ns_ >= config.enter_duration_ns) {
        setState(StationaryState::TRANSLATION_STOPPED, now_ns);
        resetCandidate();
      }
      break;
    case StationaryState::TRANSLATION_STOPPED:
      if (!imu_fresh || !stop_evidence || !imu_quiet) {
        setState(StationaryState::UNCERTAIN, now_ns);
        resetCandidate();
        break;
      }
      if (imu_static_quiet && !config.strict_radar_stop) {
        if (static_since_ns_ < 0) {
          static_since_ns_ = now_ns;
        }
        if (now_ns - static_since_ns_ >= config.static_enter_duration_ns) {
          setState(StationaryState::INERTIALLY_STATIC, now_ns);
        }
      } else {
        static_since_ns_ = -1;
      }
      break;
    case StationaryState::INERTIALLY_STATIC:
      if (!imu_fresh || !stop_evidence) {
        setState(StationaryState::UNCERTAIN, now_ns);
        resetCandidate();
        break;
      }
      if (!imu_static_quiet) {
        if (imu_quiet) {
          setState(StationaryState::TRANSLATION_STOPPED, now_ns);
          static_since_ns_ = -1;
        } else {
          setState(StationaryState::UNCERTAIN, now_ns);
          resetCandidate();
        }
      }
      break;
    case StationaryState::UNCERTAIN:
      if (candidate) {
        if (candidate_since_ns_ < 0) {
          candidate_since_ns_ = now_ns;
        }
        if (now_ns - candidate_since_ns_ >= config.enter_duration_ns) {
          setState(StationaryState::TRANSLATION_STOPPED, now_ns);
          resetCandidate();
        }
      } else {
        candidate_since_ns_ = -1;
      }
      break;
  }
}

bool StationaryDetector::qualifiedCreep(int64_t now_ns, const StationaryConfig& config) const
{
  if (!config.enabled || !config.strict_radar_stop || zuptActive() ||
      !last_imu_fresh_ || !last_imu_quiet_) return false;
  const auto fast_lidar = [&](const std::deque<LidarPoint>& points) {
    double speed = 0.;
    if (windowSpeed(points, now_ns, config, &speed) &&
        speed > config.lidar_exit_speed_mps) return true;
    if (points.size() < 4 ||
        !fresh(now_ns, points.back().stamp_ns, config.lidar_freshness_ns)) return false;
    for (size_t i = points.size() - 3; i < points.size(); ++i) {
      const auto& a = points[i - 1];
      const auto& b = points[i];
      const int64_t dt = b.stamp_ns - a.stamp_ns;
      if (dt < config.lidar_min_interval_ns || dt > config.lidar_max_interval_ns ||
          (b.xy - a.xy).norm() / (dt * 1e-9) <= config.lidar_exit_speed_mps)
        return false;
    }
    return true;
  };
  if (fast_lidar(lidar_raw_) || fast_lidar(lidar_accepted_)) return false;
  const auto eligible = [&](const Evidence& e, int64_t life) {
    return e.valid && e.complete && fresh(now_ns, e.stamp_ns, life) &&
           std::abs(e.speed_mps) <= config.enter_speed_mps;
  };
  bool radar = false;
  for (auto it = radar_history_.rbegin(); it != radar_history_.rend(); ++it) {
    if (it->stamp_ns > now_ns || it->available_ns > now_ns) continue;
    // Newly available high-speed evidence must veto even before maturation.
    if (!it->valid || !it->complete || !fresh(now_ns, it->stamp_ns, config.radar_freshness_ns) ||
        !std::isfinite(it->speed_mps) || std::abs(it->speed_mps) > config.enter_speed_mps) return false;
    if (now_ns < it->stamp_ns + config.radar_latency_ns) continue;
    radar = eligible(*it, config.radar_freshness_ns);
    break;
  }
  const bool wheel_fresh = wheel_.valid && wheel_.complete &&
      fresh(now_ns, wheel_.stamp_ns, config.wheel_freshness_ns);
  const bool kistler_fresh = kistler_.valid && kistler_.complete &&
      fresh(now_ns, kistler_.stamp_ns, config.kistler_freshness_ns);
  if (wheel_fresh && std::abs(wheel_.speed_mps) > config.enter_speed_mps) return false;
  if (kistler_fresh && std::abs(kistler_.speed_mps) > config.enter_speed_mps) return false;
  return radar && (eligible(wheel_, config.wheel_freshness_ns) ||
                   eligible(kistler_, config.kistler_freshness_ns));
}

bool StationaryDetector::zuptDue(int64_t now_ns, const StationaryConfig& config) const
{
  return zuptActive() && (last_zupt_ns_ < 0 || now_ns < last_zupt_ns_ ||
                          now_ns - last_zupt_ns_ >= config.zupt_interval_ns);
}

void StationaryDetector::noteZuptRejected(int64_t now_ns)
{
  ++zupt_rejected_;
  setState(StationaryState::UNCERTAIN, now_ns);
  resetCandidate();
}

void StationaryDetector::noteStaticRejected(int64_t now_ns)
{
  ++static_rejected_;
  setState(StationaryState::UNCERTAIN, now_ns);
  resetCandidate();
}

StationaryStatus StationaryDetector::status(const StationaryConfig& config) const
{
  StationaryStatus out;
  out.enabled = config.enabled;
  out.state = state_;
  out.state_since_ns = state_since_ns_;
  out.stop_sources = last_stop_sources_;
  out.fresh = last_fresh_;
  out.motion_exit_blocked = false;
  out.conflict = last_conflict_;
  out.imu_fresh = last_imu_fresh_;
  out.imu_quiet = last_imu_quiet_;
  out.imu_static_quiet = last_imu_static_quiet_;
  out.stop_evidence = last_stop_evidence_;
  out.soft_zupt_available = config.soft_zupt && softZuptActive();
  out.radar_fresh_complete = last_radar_fresh_complete_;
  out.radar_stamp_ns = last_radar_stamp_ns_;
  out.radar_available_ns = last_radar_available_ns_;
  out.gyro_norm_rad_s = last_gyro_norm_rad_s_;
  out.accel_dev_mps2 = last_accel_dev_mps2_;
  out.zupt_applied = zupt_applied_;
  out.static_applied = static_applied_;
  out.zupt_rejected = zupt_rejected_;
  out.static_rejected = static_rejected_;
  out.last_zupt_ns = last_zupt_ns_ < 0 ? 0 : last_zupt_ns_;
  out.last_static_ns = last_static_ns_ < 0 ? 0 : last_static_ns_;
  out.first_zupt_header_ns = first_zupt_header_ns_;
  out.first_zupt_half = first_zupt_half_;
  out.first_zupt_base_nis = first_zupt_base_nis_;
  out.first_zupt_update_nis = first_zupt_update_nis_;
  out.first_zupt_base_delta_map = first_zupt_base_delta_map_;
  return out;
}

} // namespace eskf_localizer
