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
#include "eskf_localizer/sim8_credibility_supervisor.hpp"

namespace eskf_localizer {
/** @brief Payload alternatives accepted by the ROS-independent replay core. */
using EventData = std::variant<ImuSample,
                               LidarPoseMeasurement,
                               GnssMeasurement,
                               OpticalVelocityMeasurement,
                               WheelVelocityMeasurement>;

struct SensorEvent
{
  enum class RobustMode { None, FarReference, RawGateConservative };
  SensorEvent() = default;
  SensorEvent(int64_t stamp, uint64_t event_id, EventData payload)
      : stamp_ns(stamp), id(event_id), data(std::move(payload)) {}
  /// Sensor Header time (nanoseconds) used for sorting; never callback arrival time.
  int64_t stamp_ns = 0;
  /// Producer-local event identity; a header/source pair also guards duplicates.
  uint64_t id = 0;
  EventData data;
  /// Candidate-only virtual update metadata. Defaults preserve event-mode A.
  /// A virtual event is stamped at its update tick; this retains the source Header.
  int64_t physical_origin_stamp_ns = 0;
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
  std::vector<ReplayDecision> revised_decisions;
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
  ReplayResult ingest(const SensorEvent& event,
                      ObservationUpdateTrace* update_trace = nullptr);

  /** @brief Return the newest state after all committed events. */
  Estimate current() const;

  /** @brief Return the IMU sample committed with the newest retained snapshot. */
  ImuSample currentImu() const;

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
  bool atAfterEvents(int64_t stamp_ns, Estimate& out,
                     ImuSample* held_out = nullptr) const;

  /** @brief Drop replay events and replace the current checkpoint. */
  void reset(const Estimate& initial, const ImuSample& held);

  // Set once before inserting events. Changing policy inside history is forbidden.
  void configureLidar(const LidarObservationManager::Config& config) {
    if (!events_.empty()) throw std::logic_error("lidar policy requires empty replay epoch");
    lidar_manager_ = LidarObservationManager(config);
  }
  LidarObservationManager::State lidarState() const {
    return snapshots_.empty() ? base_.lidar_state : snapshots_.back().lidar_state;
  }
  LidarObservationManager::Phase lidarPhaseAt(int64_t now_ns) const {
    return lidar_manager_.phaseAt(lidarState(), now_ns);
  }
  /** @brief Set retained replay horizon in nanoseconds. */
  void setHorizon(int64_t ns)
  {
    horizon_ns_ = ns;
  }
  /** Research-only Kistler Kalman-gain row mask, set before any events. */
  void setResearchKistlerGainZeroRows(uint16_t rows) {
    if (!events_.empty()) throw std::logic_error("Kistler gain policy requires empty replay epoch");
    research_kistler_gain_zero_rows_ = rows;
  }
  /** Research-only Header-scoped Kistler mask; replay decisions follow event time. */
  void setResearchKistlerGainWindow(uint16_t rows, int64_t start_ns, int64_t end_ns) {
    if (!events_.empty()) throw std::logic_error("Kistler gain policy requires empty replay epoch");
    if (end_ns < start_ns) throw std::invalid_argument("invalid Kistler gain window");
    research_kistler_gain_zero_rows_ = rows;
    research_kistler_gain_start_ns_ = start_ns;
    research_kistler_gain_end_ns_ = end_ns;
  }

  /** @brief Read-only SIM-8 credibility supervisor (C0: disabled and inert). */
  const Sim8CredibilitySupervisor& sim8() const { return sim8_; }
  /** @brief Mutable SIM-8 configuration entry, set once before any events. */
  Sim8CredibilitySupervisor::Config& sim8Config() { return sim8_.config(); }
  /** @brief Newest committed supervisor state (same convention as lidarState()). */
  Sim8CredibilitySupervisor::State sim8State() const {
    return snapshots_.empty() ? base_.sim8_state : snapshots_.back().sim8_state;
  }
  /** @brief Supervisor state after a retained event, for the canonical trace. */
  Sim8CredibilitySupervisor::State sim8StateAtEvent(uint64_t id) const {
    for (size_t i = 0; i < events_.size() && i < snapshots_.size(); ++i)
      if (events_[i].id == id) return snapshots_[i].sim8_state;
    return sim8State();
  }
  /// Optical (Kistler) velocity veto from the committed snapshot; V1/C2 populate it.
  bool sim8OpticalVeto() const { return sim8_.opticalVeto(sim8State()); }
  /// Any active velocity-source veto from the committed snapshot.
  bool sim8Veto() const {
    const auto s = sim8State();
    return sim8_.opticalVeto(s) || sim8_.wheelVeto(s);
  }

private:
  /// Nominal estimate and held IMU value immediately before retained events.
  struct Snapshot
  {
    Estimate estimate;
    ImuSample held;
    LidarObservationManager::State lidar_state;
    Sim8CredibilitySupervisor::State sim8_state;
  };

  bool step(Snapshot& s, const SensorEvent& event, std::string& reason,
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
  int64_t research_kistler_gain_start_ns_ = std::numeric_limits<int64_t>::min();
  int64_t research_kistler_gain_end_ns_ = std::numeric_limits<int64_t>::max();
  /// IMU origin in base_link, used to express supervisor pose-ring positions in
  /// the same base frame as the raw NDT pose.
  Eigen::Vector3d imu_in_base_ = Eigen::Vector3d::Zero();
  LidarPoseObservation lidar_;
  LidarObservationManager lidar_manager_;
  GnssPositionObservation gnss_;
  OpticalVelocityObservation optical_;
  WheelVelocityObservation wheel_;
  /// SIM-8 credibility supervisor; default-constructed disabled in C0.
  Sim8CredibilitySupervisor sim8_;
  /// Maximum retained rollback/query interval, default 500 ms.
  int64_t horizon_ns_ = 500000000;
};
} // namespace eskf_localizer
