#pragma once

#include <deque>
#include <string>
#include <vector>
#include <limits>
#include <cstdint>
#include <stdexcept>

#include "eskf_localizer/estimation/delayed_replay.hpp"
#include "eskf_localizer/manager/imu_input_manager.hpp"
#include "eskf_localizer/manager/initialization_manager.hpp"
#include "eskf_localizer/manager/sensor_mode_manager.hpp"
#include "eskf_localizer/manager/state_machine.hpp"
#include "eskf_localizer/manager/velocity_input_manager.hpp"

namespace eskf_localizer {

/** Single owner of the replay history and all non-ROS estimator managers. */
class StateEstimator
{
public:
  StateEstimator(const ImuInputManager::Config& imu_config,
                 const ImuNoise& noise,
                 const Eigen::Vector3d& imu_in_base,
                 const Eigen::Vector3d& gnss_in_imu,
                 const Eigen::Vector3d& optical_in_imu,
                 const Eigen::Matrix3d& R_imu_optical);

  void configureGnssAutoRegion(std::optional<GnssAutoRegion> region)
  {
    modes_.configureGnssAutoRegion(region);
  }

  void configureLidar(const LidarObservationManager::Config& c)
  {
    replay_.configureLidar(c);
  }

  using RearModel = DelayedReplay::RearModel;
  void configureRearModel(RearModel model, double sigma = 0., bool independent = false)
  {
    if (model == RearModel::DirectionalContact && radar_enabled_ && !replay_.directionalMapEnabled())
      throw std::invalid_argument("directional contact excludes Radar");
    replay_.configureRearModel(model, sigma, independent);
  }

  void configureRearConstraint(double stddev_mps, bool vehicle = false, bool kinematic = false,
                               bool independent = false) {
    replay_.configureRearConstraint(stddev_mps, vehicle, kinematic, independent);
  }
  LowSpeedGate rearStatus() const { return replay_.rearStatus(); }
  void configureStationary(const StationaryConfig& config)
  {
    replay_.configureStationary(config);
  }
  void configureHandoff(const RadarHandoffConfig& config)
  {
    replay_.configureHandoff(config);
  }
  RadarHandoffState handoffState() const { return replay_.handoffState(); }
  RadarOwnership ownershipState() const { return replay_.ownershipState(); }
  StationaryStatus stationaryStatus() const { return replay_.stationaryStatus(); }
  StationaryState stationaryState() const { return replay_.stationaryState(); }

  void setResearchKistlerGainZeroRows(uint16_t rows)
  {
    replay_.setResearchKistlerGainZeroRows(rows);
  }

  /** Research-only Kistler measurement intervention; set before the event epoch. */
  void setResearchVelocityMode(uint8_t mode)
  {
    if (mode > 2) {
      throw std::invalid_argument("research velocity mode must be 0..2");
    }
    research_velocity_mode_ = mode;
  }

  LidarObservationManager::State lidarObservationState() const
  {
    return replay_.lidarState();
  }

  LidarObservationManager::Phase lidarObservationPhaseAt(int64_t now_ns) const
  {
    return replay_.lidarPhaseAt(now_ns);
  }

  Estimate current() const
  {
    return replay_.current();
  }

  uint64_t currentEventId() const
  {
    return replay_.currentEventId();
  }

  ImuSample currentImu() const
  {
    return replay_.currentImu();
  }

  DelayedReplay::OutputSnapshot outputSnapshot() const
  {
    return replay_.outputSnapshot();
  }

  bool at(int64_t stamp_ns, Estimate& out) const
  {
    return replay_.at(stamp_ns, out);
  }

  bool outputAt(int64_t stamp_ns, Estimate& out, ImuSample* held = nullptr) const
  {
    return replay_.atAfterEvents(stamp_ns, out, held);
  }

  void configureDirectionalMap(bool enabled, bool sim_zero_bin) { replay_.configureDirectionalMap(enabled, sim_zero_bin); }
  bool directionalMapEnabled() const { return replay_.directionalMapEnabled(); }
  void configureRadar(bool enabled)
  {
    if (enabled && replay_.rearModel() == RearModel::DirectionalContact && !replay_.directionalMapEnabled())
      throw std::invalid_argument("directional contact excludes Radar");
    radar_enabled_ = enabled;
  }
  bool initialized() const
  {
    return replay_.current().x.stamp_ns > 0;
  }

  SensorModes modes() const
  {
    return modes_.get();
  }

  bool setModes(const SensorModes& modes, std::string& reason)
  {
    return modes_.set(modes, reason);
  }

  ImuSource imuSource() const
  {
    return imu_input_.source();
  }

  int imuCalibrationPairs() const
  {
    return imu_input_.calibrationPairs();
  }

  void expectSource(const std::string& source)
  {
    health_.expectSource(source);
  }

  void recordReceived(const std::string& source, std::chrono::steady_clock::time_point received)
  {
    health_.recordReceived(source, received);
  }

  void record(const std::string& source, bool accepted, int64_t stamp_ns, const std::string& reason)
  {
    health_.record(source, accepted, stamp_ns, reason);
  }

  bool
  observeClock(int64_t now_ns, bool use_sim_time, std::chrono::steady_clock::time_point steady_now)
  {
    return health_.observeClock(now_ns, use_sim_time, steady_now);
  }

  struct CompletedEvent
  {
    SensorEvent event;
    std::string source;
    ReplayResult result;
    Estimate current;
    ImuSample current_imu;
    bool fused = false;
    bool publish_estimate = false;
    bool fused_velocity = false;
    bool imu_gap = false;
    // Lightweight pre-submit frontier snapshot, populated only when an
    // opt-in event trace is enabled by the ROS node.
    bool has_trace_before = false;
    int64_t frontier_before_ns = 0;
    Eigen::Vector3d p_before = Eigen::Vector3d::Zero();
    Eigen::Vector3d v_before = Eigen::Vector3d::Zero();
    Eigen::Quaterniond q_before = Eigen::Quaterniond::Identity();
    std::optional<ObservationUpdateTrace> header_update{};
  };

  struct Submission
  {
    bool accepted = false;
    bool lidar_deferred = false;
    std::string deferred_reason;
    size_t pending_count = 0;
    double max_replay_ms = 0.0;
    std::vector<CompletedEvent> completed;
  };

  struct FrontierSnapshot
  {
    int64_t stamp_ns = 0;
    Eigen::Vector3d p = Eigen::Vector3d::Zero();
    Eigen::Vector3d v = Eigen::Vector3d::Zero();
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  };

  void setEventTraceEnabled(bool enabled)
  {
    event_trace_enabled_ = enabled;
  }

  struct FusionCache
  {
    Eigen::Vector2d velocity = Eigen::Vector2d::Zero();
    int64_t velocity_stamp_ns = 0;
    std::chrono::steady_clock::time_point velocity_receive{};
    bool velocity_from_wheel = false;
    bool have_velocity = false;
    bool have_lateral = false;
    int64_t lateral_stamp_ns = 0;
    double velocity_variance = 0.;
    double lateral_variance = 0.;
    int64_t lidar_stamp_ns = 0;
    Eigen::Vector3d lidar_covariance = Eigen::Vector3d::Zero();
    double lidar_nis = std::numeric_limits<double>::quiet_NaN();
  };

  const FusionCache& fusion() const
  {
    return fusion_;
  }

  const ImuSample& selectedImu() const
  {
    return last_imu_;
  }

  bool haveImu() const
  {
    return have_imu_;
  }

  std::chrono::steady_clock::time_point selectedImuReceive() const
  {
    return last_selected_imu_steady_;
  }

  void updateStationaryEvidence();
  void clearStationaryEvidence();
  void observeGlobalInitScan(int64_t stamp_ns);

  int64_t lastRelocalizedPose() const
  {
    return last_relocalized_pose_ns_;
  }

  using SteadyClock = std::chrono::steady_clock;
  bool acceptInitialPose(const Eigen::Vector3d& p_base,
                         const Eigen::Matrix3d& R,
                         int64_t pose_stamp_ns,
                         SteadyClock::time_point received = SteadyClock::now());
  bool expireInitialPose(SteadyClock::time_point now, bool rewind = false);

  struct RelocalizationRequest
  {
    Eigen::Vector3d p_base = Eigen::Vector3d::Zero();
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    int64_t pose_stamp_ns = 0;
    int64_t now_ns = 0;
    bool stationary_confirmed = false;
    std::chrono::steady_clock::time_point steady_now{};
  };

  bool relocalize(const RelocalizationRequest& request, std::string& reason);
  TrackingState trackingState(int64_t now_ns,
                              bool active,
                              int64_t active_elapsed_ns,
                              double planner_traj,
                              double planner_s) const;
  StateMachine::StatusSnapshot status(int64_t now_ns,
                                      std::chrono::steady_clock::time_point steady_now,
                                      bool active,
                                      int64_t active_elapsed_ns,
                                      bool sim_paused,
                                      bool legacy_wheel_input,
                                      double planner_traj,
                                      double planner_s,
                                      bool activation_requested = false,
                                      const std::string& activation_wait_reason = {}) const;
  StateMachine::ActivationDecision
  activationDecision(int64_t now_ns,
                     std::chrono::steady_clock::time_point steady_now,
                     bool active,
                     int64_t active_elapsed_ns,
                     bool sim_paused,
                     double planner_traj,
                     double planner_s) const;
  std::string
  gnssRejection(const GnssMeasurement& sample, double planner_traj, double planner_s) const;
  /** Submit one Header-time event and retry bounded deferred work after a committed IMU. */
  Submission submit(const SensorEvent& event, const std::string& source);
  Submission retryDeferredAfterImu();

  uint64_t nextEventId()
  {
    return next_id_++;
  }

  struct VelocityReports
  {
    std::vector<Submission> reports;
    bool wheel_suppressed_by_kistler = false;
    bool should_drain = false;
  };

  double wheelSpeedAt(int64_t stamp_ns) const
  {
    return velocity_input_.wheelSpeedAt(stamp_ns);
  }

  void setReliabilityFirstLowSpeed(bool enabled)
  {
    velocity_input_.setReliabilityFirstLowSpeed(enabled);
  }

  VelocityReports processOptical(const OpticalVelocityMeasurement& sample);
  VelocityReports processWheel(const WheelVelocityMeasurement& sample, bool native_wheel);
  void observeLegacyWheelRaw(uint64_t source_stamp_ns,
                             double left_rad_s,
                             std::chrono::steady_clock::time_point received);
  VelocityReports processLegacyWheel(const WheelVelocityMeasurement& sample,
                                     bool frame_valid,
                                     std::chrono::steady_clock::time_point received);
  VelocityReports drainVelocity(int64_t now_ns);

  struct ImuStep
  {
    ImuSample selected;
    bool initialized_now = false;
    bool processed = false;
    std::vector<Submission> submissions;
  };

  ImuSelection selectImuSource(const ImuSample& sample, bool bosch);
  ImuStep processSelectedImu(const ImuSample& selected,
                             std::chrono::steady_clock::time_point received = {});

  struct RawMotionDecision
  {
    bool velocity_valid = false;
    Eigen::Vector2d velocity = Eigen::Vector2d::Zero();
    Eigen::Vector2d variance = Eigen::Vector2d::Zero();
  };

  RawMotionDecision rawMotion(int64_t imu_stamp_ns) const;
  /** Start the replay epoch exactly once after a pose and a selected IMU exist.
   *  @param rejection Optional stable rejection reason for the caller's log. */
  bool initializeIfReady(std::string* rejection = nullptr);

  /** Last initialization decision, including accepted seed and rejection details. */
  struct InitializationReport
  {
    uint64_t serial = 0;
    bool accepted = false;
    int64_t pose_stamp_ns = 0;
    int64_t state_stamp_ns = 0;
    int64_t pose_age_ns = 0;
    bool repropagated = false;
    bool aligned = false;
    std::string seed_source = "none";
    double seed_vx = 0.0;
    std::string rejection;
  };

  const InitializationReport& initializationReport() const
  {
    return init_report_;
  }

private:
  DelayedReplay replay_;
  ImuInputManager imu_input_;
  VelocityInputManager velocity_input_;
  InitializationManager init_;
  SteadyClock::time_point pose_deadline_{};
  SensorModeManager modes_;
  StateMachine health_;
  FusionCache fusion_;
  Eigen::Vector3d imu_in_base_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d optical_in_imu_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d R_imu_optical_ = Eigen::Matrix3d::Identity();
  uint64_t next_id_ = 1;
  ImuSample last_imu_;
  bool have_imu_ = false;
  std::vector<ImuSample> imu_history_;
  std::deque<OpticalVelocityMeasurement> optical_history_;
  std::deque<WheelVelocityMeasurement> wheel_history_;
  InitializationReport init_report_;
  uint64_t init_serial_ = 0;
  std::chrono::steady_clock::time_point last_selected_imu_steady_{};
  int64_t stationary_since_ns_ = 0;
  int64_t stationary_evidence_ns_ = 0;
  int64_t last_relocalized_pose_ns_ = 0;
  int64_t last_global_init_scan_ns_ = 0;
  int64_t last_used_global_init_scan_ns_ = 0;
  uint64_t latest_legacy_raw_wheel_ns_ = 0;
  uint64_t last_legacy_fused_raw_wheel_ns_ = 0;
  int64_t last_legacy_wheel_output_ns_ = 0;
  bool legacy_raw_wheel_valid_ = false;
  std::chrono::steady_clock::time_point last_legacy_raw_wheel_steady_{};

  struct PendingObservation
  {
    SensorEvent event;
    std::string source;
    int64_t last_retry_frontier_ns = 0;
  };

  std::deque<PendingObservation> pending_observations_;

  /** @brief Recent committed decisions, retained for late-replay revision repair. */
  bool radar_enabled_ = false;
  struct DecisionRecord
  {
    uint64_t id = 0;
    int64_t stamp_ns = 0;
    std::string source;
    bool health_accepted = false;
    bool fused = false;
    uint8_t fused_velocity_axes = 0;
    // KISTLER / WHEEL payload
    Eigen::Vector2d xy = Eigen::Vector2d::Zero();
    bool use_x = false;
    bool use_y = false;
    double speed_m_s = 0.0;
    double variance = 0.0;
    double lateral_variance = 0.;
    SteadyClock::time_point received{};
    // LIDAR payload
    double lidar_nis = std::numeric_limits<double>::quiet_NaN();
    Eigen::Vector3d lidar_covariance =
        Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
  };

  std::deque<DecisionRecord> decisions_;
  void reconcileRevisions(const std::vector<ReplayDecision>& revised);
  void retryPending(Submission& result);
  void resetFusionCache();
  void invalidateWheelVelocity();

  void clearLateral()
  {
    fusion_.have_lateral = false;
  }

  void selectImu(const ImuSample& sample, std::chrono::steady_clock::time_point received);
  void restoreSelectedImu(const ImuSample& sample, bool had_imu);

  struct VelocitySeed
  {
    bool valid = false;
    Eigen::Vector3d v_map = Eigen::Vector3d::Zero();
    double variance = 0.0;
    int64_t stamp_ns = 0;
    std::string source = "none";
    double vx = 0.0;
  };

  VelocitySeed velocitySeedAt(int64_t target_ns) const;
  const ImuSample* imuNear(int64_t target_ns) const;
  void recordSeedCandidate(const OpticalVelocityMeasurement& sample);
  void recordSeedCandidate(const WheelVelocityMeasurement& sample);
  void clearInitializationHistory();
  bool repropagateFromPose(const InitializationManager::InitTiming& timing,
                           const Estimate& initial,
                           const ImuSample& held,
                           std::string& reason);
  void dispatchVelocity(const VelocitySelection& selection, VelocityReports& reports);
  bool gnssEnabled(double planner_traj, double planner_s) const;
  StateMachine::TrackingInputs trackingInputs(int64_t now_ns,
                                              bool active,
                                              int64_t active_elapsed_ns,
                                              double planner_traj,
                                              double planner_s) const;
  void complete(Submission& report,
                const SensorEvent& event,
                const std::string& source,
                const ReplayResult& result,
                const FrontierSnapshot* frontier_before = nullptr,
                const ObservationUpdateTrace* header_update = nullptr);
  FrontierSnapshot captureTraceBefore() const;
  bool event_trace_enabled_ = false;
  // 0: native vx/vy; 1: Kistler vx only; 2: no Kistler or wheel update.
  uint8_t research_velocity_mode_ = 0;
};

} // namespace eskf_localizer
