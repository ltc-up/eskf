#pragma once
#include <array>
#include "eskf_localizer/measurements/lidar_pose.hpp"

namespace eskf_localizer {
/** Eigen-only observation policy. Configuration immutable within a replay epoch. */
class LidarObservationManager {
public:
  enum class Mode { LegacyFixed, CalibratedFixed, QualityAdaptive };
  enum class Quality { Good, Degraded, Suspect, Invalid };
  enum class Phase { Tracking, Degraded, Interrupted, PendingRecovery, Confirming };
  struct Config {
    Mode mode = Mode::LegacyFixed;
    Eigen::Vector3d position_variance = Eigen::Vector3d::Constant(0.25);
    Eigen::Vector3d attitude_variance = Eigen::Vector3d::Constant(
        (M_PI / 180.) * (M_PI / 180.)); // right-body chart, rad^2
    double position_floor = 1e-4, position_ceiling = 25.;
    double attitude_floor = 1e-8, attitude_ceiling = 0.1;
    double degraded_scale = 3., maximum_scale = 5.;
    double recovery_scale = 1.; // optional first admitted GOOD observation only
    // Optional R5 policy: after the base-R NIS crosses the flexible threshold,
    // increase only the map-XY covariance block up to an absolute variance cap.
    bool bounded_xy_inflation = false;
    double soft_nis_threshold = 22.457744;
    double maximum_xy_variance = 0.25;
    bool position_in_body = false, enable_subspace = false, enable_direction_weights = false;
    bool capture_update_matrices = false; // offline diagnostics only; disabled by default
    bool fixed_reference_gate = true;
    // Fitness MSE m^2 (lower better), disabled until a backend is selected.
    std::string fitness_backend;
    double fitness_good_max = 4., fitness_suspect_min = 10.;
    int64_t interruption_ns = 500000000;
    unsigned recovery_confirmations = 0; // no smoothing/delay in normal tracking
    unsigned rejected_good_request = 3;
    // Multi-frame signed innovation consistency monitor (SIM-6B). Disabled by
    // default; enabling it must be an explicit configuration decision.
    struct InnovationMonitorConfig {
      bool enable = false;
      // Per-channel empirical normalisation (whitened innovation std from a
      // normal calibration replay), body x,y,z,roll,pitch,yaw.
      std::array<double, 6> normal_scale =
          {0.1315, 0.1223, 0.2011, 0.2241, 0.0712, 0.0870};
      // Trigger: |z_i - z_{i-1}| > delta_threshold_i, or |z_i| > level_threshold_i.
      // Thresholds are normalised z-score units calibrated on normal replay.
      std::array<double, 6> delta_threshold = {8.0, 3.5, 10.5, 10.5, 9.0, 3.0};
      std::array<double, 6> level_threshold = {8.0, 6.0, 14.0, 13.0, 9.5, 8.0};
      double release_ratio = 0.5;   // release when statistic < release_ratio
      unsigned release_frames = 3;
      unsigned max_isolation_frames = 50;
      unsigned settle_frames = 1;   // untested frames after a LiDAR gap
      double action_scale = 25.;    // R multiplier while faulted (downweight)
      bool isolate = false;         // true: reject instead of downweight
    };
    InnovationMonitorConfig monitor;
    // SIM-7-only mechanism injection. Times are relative to the first LiDAR
    // Header seen in the replay epoch; disabled by default and never reads GT.
    struct QualityRejectInjection {
      bool enable = false;
      double start_s = 0.;
      double end_s = 0.;
    } sim7_quality_reject;
    void validate() const;
  };
  struct State {
    int64_t last_stamp_ns = 0;
    int64_t first_lidar_stamp_ns = 0;
    unsigned confirmations = 0, rejected_good = 0;
    Phase phase = Phase::Interrupted;
    bool recovery_requested = false;
    bool awaiting_good_recovery = true;
    // Snapshotted with the estimate so DelayedReplay revisions reproduce the
    // same monitor decisions.
    std::array<double, 6> monitor_last{};
    bool monitor_has_last = false;
    bool monitor_faulted = false;
    unsigned monitor_settle = 0, monitor_release = 0, monitor_isolated = 0;
    int64_t monitor_stamp_ns = 0;
  };
  struct Decision {
    Quality quality = Quality::Degraded;
    std::string reason;
    bool usable = false;
    Eigen::Matrix<double, 6, 6> base_R, R;
    double inflation_multiplier = 1.;
    bool robust_applied = false;
    Eigen::MatrixXd projection = Eigen::Matrix<double, 6, 6>::Identity();
  };
  LidarObservationManager();
  explicit LidarObservationManager(const Config& config);
  const Config& config() const { return config_; }
  Decision evaluate(const EskfState& prior, const LidarPoseMeasurement& z) const;
  /**
   * @brief Apply one managed-policy update.
   * @param bypass_monitor_scaling SIM-8: when the monitor is already faulted and
   *        the base-R NIS is within the hard 6.0 release gate, skip this frame's
   *        action scaling/isolation; monitor counters and latch still advance.
   * @param force_usable SIM-8: admit a Suspect frame only when it is a
   *        BACKEND_FITNESS_SUSPECT; no other rejection path is forced.
   * @param preview Reuse a Decision from evaluate() instead of re-evaluating.
   * @param skip_bounded_xy_inflation SIM-8 C2: the recovery frame already
   *        inflates P along the attributed axis, so the two must not stack.
   */
  UpdateResult update(Estimate& estimate, const LidarPoseMeasurement& z,
                      const LidarPoseObservation& model, State& state,
                      bool bypass_monitor_scaling = false, bool force_usable = false,
                      const Decision* preview = nullptr,
                      bool skip_bounded_xy_inflation = false) const;
  Phase phaseAt(const State& state, int64_t now_ns) const;
  static const char* name(Quality quality);
  static const char* name(Phase phase);
private:
  Config config_;
};
} // namespace eskf_localizer
