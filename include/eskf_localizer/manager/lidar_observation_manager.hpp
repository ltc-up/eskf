#pragma once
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
    void validate() const;
  };
  struct State {
    int64_t last_stamp_ns = 0;
    unsigned confirmations = 0, rejected_good = 0;
    Phase phase = Phase::Interrupted;
    bool recovery_requested = false;
    bool awaiting_good_recovery = true;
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
  UpdateResult update(Estimate& estimate, const LidarPoseMeasurement& z,
                      const LidarPoseObservation& model, State& state) const;
  Phase phaseAt(const State& state, int64_t now_ns) const;
  static const char* name(Quality quality);
  static const char* name(Phase phase);
private:
  Config config_;
};
} // namespace eskf_localizer
