#pragma once

#include <deque>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

#include "eskf_localizer/kalman_filter/eskf_filter.hpp"
#include "eskf_localizer/kalman_filter/imu_propagation.hpp"
#include "eskf_localizer/measurements/gnss_position.hpp"
#include "eskf_localizer/measurements/lidar_pose.hpp"
#include "eskf_localizer/manager/lidar_observation_manager.hpp"
#include "eskf_localizer/measurements/optical_velocity.hpp"
#include "eskf_localizer/measurements/wheel_velocity.hpp"
#include "eskf_localizer/measurements/low_speed.hpp"
#include "eskf_localizer/measurements/directional_map.hpp"
#include "eskf_localizer/measurements/radar_velocity.hpp"
#include "eskf_localizer/measurements/stationary_constraint.hpp"
#include "eskf_localizer/estimation/stationary_detection.hpp"

namespace eskf_localizer {
/** @brief Payload alternatives accepted by the ROS-independent replay core. */
using EventData = std::variant<ImuSample,
                               LidarPoseMeasurement,
                               GnssMeasurement,
                               OpticalVelocityMeasurement,
                               WheelVelocityMeasurement,
                               RadarLateralMeasurement>;

struct SensorEvent
{
  enum class RobustMode
  {
    None,
    FarReference,
    RawGateConservative
  };
  SensorEvent() = default;

  SensorEvent(int64_t stamp, uint64_t event_id, EventData payload)
      : stamp_ns(stamp), id(event_id), data(std::move(payload))
  {
  }

  /// Sensor Header time (nanoseconds) used for sorting; never callback arrival time.
  int64_t stamp_ns = 0;
  /// Producer-local event identity; a header/source pair also guards duplicates.
  uint64_t id = 0;
  EventData data;
  /// Candidate-only virtual update weight. Defaults preserve event-mode A.
  double covariance_scale = 1.0;
  /// Candidate raw-NIS gate scale, independent of repeated-use update weight.
  double gate_covariance_scale = 1.0;
  /// Optional measured diagonal, before age scaling; empty keeps model R.
  std::vector<double> covariance_diagonal;
  /// Candidate physical-input variance for raw gate, before adaptive/age/reuse R.
  std::vector<double> gate_covariance_diagonal;
  /// FAR uses these values as a residual-space covariance diagonal, not metre bounds.
  std::vector<double> robust_bound_diagonal;
  RobustMode robust_mode = RobustMode::None;
};

/** Latest committed decision for a retained physical event. */
struct ReplayDecision
{
  uint64_t id = 0;
  int64_t stamp_ns = 0;
  std::string reason;
  bool measurement_accepted = false;
  /// Statistics of the final replay update, used to repair derived caches.
  double nis = std::numeric_limits<double>::quiet_NaN();
  Eigen::Vector3d covariance_diagonal =
      Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
  uint8_t fused_velocity_axes = 0;
};

struct ReplayResult
{
  /// True means the event is committed to replay history, including a gated update.
  bool accepted = false;
  /// Stable outcome such as IN_ORDER, REPROPAGATED or DEFERRED_IMU_GAP.
  std::string reason;
  /// Number of later snapshots recomputed after an insertion.
  size_t replayed = 0;
  /// Linearized innovation statistics for the inserted event, if it updated.
  UpdateResult update;
  /// Previously committed events whose final replay decision changed.
  std::vector<ReplayDecision> revised_decisions{};
};

/** Optional exact-time snapshot around the inserted observation's Joseph update.
 *  This excludes propagation to the Header and replay of later retained events.
 */
struct ObservationUpdateTrace
{
  bool available = false;
  /// Held IMU Header whose angular rate was used by the linearized update.
  int64_t held_imu_stamp_ns = 0;
  Estimate before;
  Estimate after;
  LinearizedObservation observation;
};

/**
 * @brief Timestamp-ordered event history with bounded rollback and checkpoints.
 *
 * Events are sorted by sensor Header time, with IMU first at equal timestamps.
 * `base_` is the committed checkpoint preceding retained events; each event has
 * a corresponding post-event snapshot. A late event rewinds to the preceding
 * snapshot and replays forward. If propagation cannot cross an IMU gap, the
 * inserted event is removed and prior snapshots are restored, so callers may
 * defer it and retry after more IMU samples arrive. `at()` queries only the
 * retained time interval and propagates a temporary state for an interior time.
 */
class DelayedReplay
{
public:
  /**
   * @brief Create replay history and fixed sensor observation models.
   * @param initial Initial nominal state and 15D covariance.
   * @param held IMU sample whose value is held from the initial state timestamp.
   * @param noise Core process noise, unchanged throughout replay.
   * @param imu_in_base IMU origin in base coordinates, metres.
   * @param gnss_in_imu GNSS antenna position relative to IMU, metres.
   * @param optical_in_imu Kistler reference point relative to IMU, metres.
   * @param R_imu_optical Rotation from Kistler axes to IMU axes.
   */
  DelayedReplay(const Estimate& initial,
                const ImuSample& held,
                const ImuNoise& noise,
                const Eigen::Vector3d& imu_in_base,
                const Eigen::Vector3d& gnss_in_imu,
                const Eigen::Vector3d& optical_in_imu,
                const Eigen::Matrix3d& R_imu_optical);
  /** @brief Insert once, reorder and replay; `reason` explains rejection/defer. */
  ReplayResult ingest(const SensorEvent& event, ObservationUpdateTrace* update_trace = nullptr);

  /** @brief Return the newest state after all committed events. */
  Estimate current() const;

  /** ID of the newest event represented by current(), or zero at the base. */
  uint64_t currentEventId() const
  {
    return events_.empty() ? 0 : events_.back().id;
  }

  /** @brief Return the IMU sample committed with the newest retained snapshot. */
  ImuSample currentImu() const;

  /** The posterior and its zero-order-held IMU can have different Header times. */
  struct OutputSnapshot
  {
    Estimate estimate;
    ImuSample held;

    bool matchesImuHeader(int64_t stamp_ns) const
    {
      return stamp_ns > 0 && estimate.x.stamp_ns == stamp_ns && held.stamp_ns == stamp_ns;
    }
  };

  OutputSnapshot outputSnapshot() const
  {
    const auto& latest = snapshots_.empty() ? base_ : snapshots_.back();
    return {latest.estimate, latest.held};
  }

  std::pair<int64_t,int64_t> radarStamps() const {
    const auto& s=snapshots_.empty()?base_:snapshots_.back();
    return {s.radar_x_ns,s.radar_y_ns};
  }
  /** Final decision for an event still inside the rollback horizon. */
  std::optional<ReplayDecision> finalDecision(uint64_t event_id) const;

  /**
   * @brief Query retained state at a sensor time.
   * @param stamp_ns Requested Header time in nanoseconds.
   * @param out Receives interpolated-by-propagation state if in retained history.
   * @return False when the requested time lies outside retained checkpoints.
   */
  bool at(int64_t stamp_ns, Estimate& out) const;
  /** Output-only query: include every already committed event at this Header time. */
  bool atAfterEvents(int64_t stamp_ns, Estimate& out, ImuSample* held_out = nullptr) const;

  /** @brief Drop replay events and replace the current checkpoint. */
  void reset(const Estimate& initial, const ImuSample& held);

  // Set once before inserting events. Changing policy inside history is forbidden.
  void configureLidar(const LidarObservationManager::Config& config)
  {
    if (!events_.empty()) {
      throw std::logic_error("lidar policy requires empty replay epoch");
    }
    const bool reduced_pose =
        config.reduced();
    const bool stationary_ndt_policy =
        stationary_config_.ndt_horizontal_variance_scale > 1.0 ||
        stationary_config_.creep_ndt_lateral_variance_scale > 1.0 ||
        stationary_config_.first_zupt_half_information;
    if (stationary_ndt_policy && config.mode != LidarObservationManager::Mode::LegacyFixed) {
      throw std::invalid_argument("stationary NDT scale requires legacy_fixed lidar mode");
    }
    if (stationary_ndt_policy && reduced_pose) {
      throw std::invalid_argument(
          "stationary NDT scale is unsupported with reduced_pose lidar observation");
    }
    if (stationary_config_.enabled && stationary_config_.lidar_isolation) {
      if (config.mode != LidarObservationManager::Mode::LegacyFixed) {
        throw std::invalid_argument("stationary lidar isolation requires legacy_fixed lidar mode");
      }
      if (reduced_pose) {
        throw std::invalid_argument(
            "stationary lidar isolation is unsupported with reduced_pose lidar observation");
      }
    }
    lidar_manager_ = LidarObservationManager(config);
  }

  LidarObservationManager::State lidarState() const
  {
    return snapshots_.empty() ? base_.lidar_state : snapshots_.back().lidar_state;
  }

  LidarObservationManager::Phase lidarPhaseAt(int64_t now_ns) const
  {
    return lidar_manager_.phaseAt(lidarState(), now_ns);
  }

  // One owner for the entire replay epoch, including historical queries.
  enum class RearModel { Inertial, SoftNHC, Vehicle, Kinematic, DirectionalContact };
  RearModel rearModel() const { return rear_model_; }
  void configureRearModel(RearModel model, double sigma = 0., bool independent = false)
  {
    if (!events_.empty()) throw std::logic_error("rear model requires empty replay epoch");
    if (independent && model != RearModel::SoftNHC)
      throw std::invalid_argument("Independent gate requires soft NHC");
    switch (model) {
      case RearModel::DirectionalContact:
        if (stationary_config_.enabled)
          throw std::invalid_argument("directional contact excludes stationary policies");
        [[fallthrough]];
      case RearModel::Inertial:
        if (sigma != 0.) throw std::invalid_argument("unexpected rear sigma");
        break;
      case RearModel::SoftNHC:
      case RearModel::Vehicle:
      case RearModel::Kinematic:
        if (!std::isfinite(sigma) || sigma < .02 || sigma > 1.)
          throw std::invalid_argument("NHC stddev outside [0.02,1] m/s");
        break;
      default:
        throw std::invalid_argument("unknown rear model");
    }
    independent_nhc_ = independent;
    rear_model_ = model;
    rear_stddev_mps_ = sigma;
  }

  void configureRearConstraint(double stddev_mps, bool vehicle = false, bool kinematic = false,
                               bool independent = false)
  {
    if (kinematic && !vehicle) throw std::invalid_argument("kinematic requires vehicle process");
    const auto model = vehicle ? (kinematic ? RearModel::Kinematic : RearModel::Vehicle)
                               : (stddev_mps == 0. ? RearModel::Inertial : RearModel::SoftNHC);
    configureRearModel(model, stddev_mps, independent);
  }
  void configureDirectionalMap(bool enabled, bool sim_zero_bin = true) {
    if (!events_.empty()) throw std::logic_error("map policy requires empty replay epoch");
    directional_map_ = enabled;
    directional_sim_zero_bin_ = sim_zero_bin;
  }
  bool directionalMapEnabled() const { return directional_map_; }
  LowSpeedGate rearStatus() const
  {
    return snapshots_.empty() ? base_.rear : snapshots_.back().rear;
  }

  /** @brief Configure the multi-source stationary detector for a new replay epoch. */
  void configureStationary(const StationaryConfig& config);
  /** @brief Configure replay-owned Radar qualification/handoff for a new epoch. */
  void configureHandoff(const RadarHandoffConfig& config);
  RadarHandoffState handoffState() const
  {
    const auto& s = snapshots_.empty() ? base_ : snapshots_.back();
    return s.handoff;
  }
  RadarOwnership ownershipState() const
  {
    const auto& s = snapshots_.empty() ? base_ : snapshots_.back();
    return s.ownership;
  }
  StationaryStatus stationaryStatus() const
  {
    const auto& s = snapshots_.empty() ? base_ : snapshots_.back();
    return s.stationary.status(stationary_config_);
  }
  StationaryState stationaryState() const
  {
    const auto& s = snapshots_.empty() ? base_ : snapshots_.back();
    return s.stationary.state();
  }

  /** @brief Set retained replay horizon in nanoseconds. */
  void setHorizon(int64_t ns)
  {
    horizon_ns_ = ns;
  }

  /** Research-only Kistler Kalman-gain row mask, set before any events. */
  void setResearchKistlerGainZeroRows(uint16_t rows)
  {
    if (!events_.empty()) {
      throw std::logic_error("Kistler gain policy requires empty replay epoch");
    }
    research_kistler_gain_zero_rows_ = rows;
  }

private:
  /// Nominal estimate and held IMU value immediately before retained events.
  struct Snapshot
  {
    Estimate estimate;
    ImuSample held;
    LidarObservationManager::State lidar_state;
    LowSpeedGate rear{};
    DirectionalMapGate map_gate{};
    int64_t velocity_x_owner_ns = 0;  // actual accepted Wheel or Kistler X, exact Header only
    int64_t radar_last_kistler_y_ns = 0;
    int64_t radar_last_kistler_x_ns = 0, radar_x_ns=0, radar_y_ns=0;
    RadarOwnership ownership{};
    RadarHandoffState handoff{};
    StationaryDetector stationary{};
  };

  bool step(Snapshot& s,
            const SensorEvent& event,
            std::string& reason,
            UpdateResult* update = nullptr,
            ObservationUpdateTrace* update_trace = nullptr) const;
  int priority(const EventData& data) const;
  /// Checkpoint and sorted event/snapshot arrays share a one-to-one retained suffix.
  Snapshot base_;
  std::deque<SensorEvent> events_;
  std::deque<Snapshot> snapshots_;
  std::deque<ReplayDecision> decisions_;
  /// IDs for committed events only; discarded when their events leave the horizon.
  std::unordered_set<uint64_t> seen_;
  ImuNoise noise_;
  uint16_t research_kistler_gain_zero_rows_ = 0;
  LidarPoseObservation lidar_;
  LidarObservationManager lidar_manager_;
  GnssPositionObservation gnss_;
  OpticalVelocityObservation optical_;
  WheelVelocityObservation wheel_;
  Eigen::Vector3d imu_offset_, optical_offset_;
  bool independent_nhc_ = false;
  bool directional_map_ = false, directional_sim_zero_bin_ = true;
  RearModel rear_model_ = RearModel::Inertial;
  double rear_stddev_mps_ = 0.;
  StationaryConfig stationary_config_{};
  RadarHandoffConfig handoff_config_{};
  /// Maximum retained rollback/query interval, default 500 ms.
  int64_t horizon_ns_ = 500000000;
};
} // namespace eskf_localizer
