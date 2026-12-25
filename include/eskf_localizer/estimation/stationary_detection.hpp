#pragma once

#include <cstdint>
#include <deque>
#include <limits>
#include <string>

#include <Eigen/Core>

#include "eskf_localizer/kalman_filter/imu_propagation.hpp"

namespace eskf_localizer {

enum class StationaryState
{
  MOVING = 0,
  STOP_CANDIDATE = 1,
  TRANSLATION_STOPPED = 2,
  INERTIALLY_STATIC = 3,
  UNCERTAIN = 4
};

const char* stationaryStateName(StationaryState state);

struct StationaryConfig
{
  bool enabled = false;
  // FA36 offline diagnostic only; requires complete Radar plus an independent source.
  bool strict_radar_stop = false;
  double strict_stop_speed_mps = 0.005;
  double strict_motion_speed_mps = 0.010;
  int min_stop_sources = 2;

  int64_t enter_duration_ns = 250000000LL;
  int64_t static_enter_duration_ns = 500000000LL;
  int64_t imu_freshness_ns = 50000000LL;
  int64_t wheel_freshness_ns = 150000000LL;
  int64_t kistler_freshness_ns = 250000000LL;
  int64_t lidar_freshness_ns = 300000000LL;
  int64_t radar_freshness_ns = 300000000LL;
  int64_t radar_latency_ns = 90000000LL;
  int64_t lidar_min_interval_ns = 50000000LL;
  int64_t lidar_max_interval_ns = 1000000000LL;
  int64_t lidar_motion_window_ns = 500000000LL;
  int lidar_motion_min_samples = 5;

  double enter_speed_mps = 0.03;
  // Windowed LiDAR mean speeds: 0.12 m over the 0.5 s FA24 strict-stop
  // displacement gate is 0.24 m/s; the higher exit threshold keeps normal
  // NDT frame noise from creating false motion evidence.
  double lidar_enter_speed_mps = 0.24;
  double lidar_exit_speed_mps = 0.50;
  double exit_speed_mps = 0.20;
  double imu_enter_gyro_rad_s = 0.03;
  double imu_static_gyro_rad_s = 0.015;
  double imu_exit_gyro_rad_s = 0.10;
  double imu_enter_accel_dev_mps2 = 0.20;
  double imu_static_accel_dev_mps2 = 0.10;
  double imu_exit_accel_dev_mps2 = 0.60;

  double zupt_stddev_mps = 0.01;
  int64_t zupt_interval_ns = 50000000LL;
  double zupt_nis_limit = 5.991464;
  double static_noise_multiplier = 1.0;
  double static_nis_limit = 12.591587;
  bool lidar_isolation = false;
  // Research only: map-horizontal NDT variance multiplier while strict Radar stop is active.
  double ndt_horizontal_variance_scale = 1.0;
  bool first_zupt_half_information = false;
  double creep_ndt_lateral_variance_scale = 1.0;
  // C3: soft ZUPT only while Radar + independent stop witnesses agree.
  bool soft_zupt = false;

  bool valid(std::string* reason = nullptr) const;
};

struct StationaryStatus
{
  bool enabled = false;
  StationaryState state = StationaryState::MOVING;
  int64_t state_since_ns = 0;
  int stop_sources = 0;
  bool fresh = false;
  bool motion_exit_blocked = false;
  bool conflict = false;
  bool imu_fresh = false;
  bool imu_quiet = false;
  bool imu_static_quiet = false;
  bool stop_evidence = false;
  bool soft_zupt_available = false;
  bool radar_fresh_complete = false;
  int64_t radar_stamp_ns = -1;
  int64_t radar_available_ns = -1;
  double gyro_norm_rad_s = std::numeric_limits<double>::quiet_NaN();
  double accel_dev_mps2 = std::numeric_limits<double>::quiet_NaN();
  uint64_t zupt_applied = 0;
  uint64_t static_applied = 0;
  uint64_t zupt_rejected = 0;
  uint64_t static_rejected = 0;
  int64_t last_zupt_ns = 0;
  int64_t last_static_ns = 0;
  int64_t first_zupt_header_ns = -1;
  bool first_zupt_half = false;
  double first_zupt_base_nis = 0.;
  double first_zupt_update_nis = 0.;
  Eigen::Vector3d first_zupt_base_delta_map = Eigen::Vector3d::Zero();
};

/**
 * @brief Deterministic multi-source stationary state machine.
 *
 * The detector only consumes sensor-time evidence and never ESKF velocity as
 * positive stop evidence.  It is stored inside each DelayedReplay snapshot so
 * late insertions replay the same state transitions.
 */
class StationaryDetector
{
public:
  StationaryState state() const { return state_; }
  int64_t stateSince() const { return state_since_ns_; }
  bool zuptActive() const
  {
    return state_ == StationaryState::TRANSLATION_STOPPED ||
           state_ == StationaryState::INERTIALLY_STATIC;
  }
  bool softZuptActive() const
  {
    return last_stop_evidence_ && last_radar_stop_ && last_independent_stop_ && !last_conflict_;
  }
  bool staticUpdateActive() const { return state_ == StationaryState::INERTIALLY_STATIC; }
  bool zuptDue(int64_t now_ns, const StationaryConfig& config) const;
  bool firstZuptInLock() const { return !zupt_applied_in_lock_; }
  bool qualifiedCreep(int64_t now_ns, const StationaryConfig& config) const;

  void observeImu(const ImuSample& sample, const StationaryConfig& config);
  void observeWheel(int64_t stamp_ns,
                    double speed_mps,
                    bool raw_valid,
                    bool semantic_valid,
                    const StationaryConfig& config);
  void observeKistler(int64_t stamp_ns,
                      bool valid,
                      double planar_speed_mps,
                      const StationaryConfig& config);
  void observeLidarRaw(int64_t stamp_ns, const Eigen::Vector2d& p_xy);
  void observeLidarAccepted(int64_t stamp_ns,
                            const Eigen::Vector2d& p_xy,
                            const StationaryConfig& config);
  void observeRadar(int64_t stamp_ns,
                    bool valid,
                    bool planar_complete,
                    double speed_mps,
                    const StationaryConfig& config,
                    int64_t available_ns = 0);
  void evaluate(int64_t now_ns, const StationaryConfig& config, double gravity_norm_mps2);

  void noteFirstZupt(int64_t stamp_ns, bool half, double base_nis, double update_nis,
                     const Eigen::Vector3d& dp)
  {
    first_zupt_header_ns_ = stamp_ns;
    first_zupt_half_ = half;
    first_zupt_base_nis_ = base_nis;
    first_zupt_update_nis_ = update_nis;
    first_zupt_base_delta_map_ = dp;
  }
  void noteZuptApplied(int64_t now_ns)
  {
    ++zupt_applied_;
    last_zupt_ns_ = now_ns;
    zupt_applied_in_lock_ = true;
  }
  void noteStaticApplied(int64_t now_ns)
  {
    ++static_applied_;
    last_static_ns_ = now_ns;
  }
  void noteZuptRejected(int64_t now_ns);
  void noteStaticRejected(int64_t now_ns);

  StationaryStatus status(const StationaryConfig& config) const;

private:
  struct Evidence
  {
    int64_t stamp_ns = 0;
    double speed_mps = std::numeric_limits<double>::quiet_NaN();
    bool valid = false;
    bool complete = false;
    int64_t available_ns = 0;
  };
  struct LidarPoint
  {
    int64_t stamp_ns = 0;
    Eigen::Vector2d xy = Eigen::Vector2d::Zero();
  };
  static bool windowSpeed(const std::deque<LidarPoint>& points,
                          int64_t now_ns,
                          const StationaryConfig& config,
                          double* speed_mps);

  static bool fresh(int64_t now_ns, int64_t stamp_ns, int64_t life_ns)
  {
    return stamp_ns >= 0 && now_ns >= stamp_ns && now_ns - stamp_ns <= life_ns;
  }
  void resetCandidate()
  {
    candidate_since_ns_ = -1;
    static_since_ns_ = -1;
  }
  void setState(StationaryState next, int64_t now_ns)
  {
    if (state_ != next) {
      const bool active = zuptActive();
      const bool next_active = next == StationaryState::TRANSLATION_STOPPED ||
                               next == StationaryState::INERTIALLY_STATIC;
      if (active && !next_active) zupt_applied_in_lock_ = false;
      state_ = next;
      state_since_ns_ = now_ns;
    }
  }

  StationaryState state_ = StationaryState::MOVING;
  int64_t state_since_ns_ = 0;
  int64_t candidate_since_ns_ = -1;
  int64_t static_since_ns_ = -1;
  int64_t last_zupt_ns_ = -1;
  int64_t last_static_ns_ = -1;
  uint64_t zupt_applied_ = 0;
  uint64_t static_applied_ = 0;
  uint64_t zupt_rejected_ = 0;
  bool zupt_applied_in_lock_ = false;
  int64_t first_zupt_header_ns_ = -1;
  bool first_zupt_half_ = false;
  double first_zupt_base_nis_ = 0.;
  double first_zupt_update_nis_ = 0.;
  Eigen::Vector3d first_zupt_base_delta_map_ = Eigen::Vector3d::Zero();
  uint64_t static_rejected_ = 0;

  bool imu_seen_ = false;
  int64_t imu_stamp_ns_ = -1;
  double gyro_norm_rad_s_ = std::numeric_limits<double>::infinity();
  double force_norm_mps2_ = std::numeric_limits<double>::quiet_NaN();

  Evidence wheel_{};
  Evidence kistler_{};
  std::deque<Evidence> radar_history_;
  std::deque<LidarPoint> lidar_raw_;
  std::deque<LidarPoint> lidar_accepted_;

  int last_stop_sources_ = 0;
  bool last_fresh_ = false;
  bool last_conflict_ = false;
  bool last_imu_fresh_ = false;
  bool last_imu_quiet_ = false;
  bool last_imu_static_quiet_ = false;
  bool last_stop_evidence_ = false;
  bool last_radar_fresh_complete_ = false;
  bool last_radar_stop_ = false;
  bool last_independent_stop_ = false;
  int64_t last_radar_stamp_ns_ = -1;
  int64_t last_radar_available_ns_ = -1;
  double last_gyro_norm_rad_s_ = std::numeric_limits<double>::quiet_NaN();
  double last_accel_dev_mps2_ = std::numeric_limits<double>::quiet_NaN();
};

} // namespace eskf_localizer
