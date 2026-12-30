#pragma once

#include <map>
#include <algorithm>
#include <cmath>
#include <mutex>
#include <chrono>
#include <cstdint>
#include <set>
#include <string>
#include <Eigen/Core>
#include <deque>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

namespace eskf_localizer {
enum class TrackingState
{
  UNINITIALIZED, ///< No accepted map/base initialization pose.
  WAITING_IMU,   ///< Pose latched; no valid source-selected IMU sample yet.
  INITIALIZED,   ///< Initial state exists; no accepted localization update yet.
  TRACKING,      ///< Recent accepted measurement and usable propagation.
  DEGRADED,      ///< Initialization remains valid but accepted updates are stale.
  LOST           ///< Accepted updates exceeded the lost timeout.
};

struct SensorEvent;
struct ReplayResult;
struct ReplayDecision;
const char* trackingStateName(TrackingState state);

/** @brief Per-source event counts, last accepted Header time and latest reason. */
struct SourceHealth
{
  /// Counts include rejected events; last_good_ns advances only on accepted events.
  uint64_t accepted = 0;
  uint64_t rejected = 0;
  int64_t last_good_ns = 0;
  /// Latest processed event Header time, regardless of validity or fusion decision.
  int64_t last_event_header_ns = 0;
  std::string last_reason;
};

struct ReceiveHealth
{
  std::chrono::steady_clock::time_point last_receive{};
  uint64_t received = 0;
};

/** @brief State and source event health without conflating it with filter state. */
class StateMachine
{
public:
  void retireSource(const std::string& name)
  {
    accepted_stamps_.erase(name);
    sources_.erase(name);
  }

  // Derived latest accepted observation view; never a second posterior.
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

  struct RawMotionDecision
  {
    bool velocity_valid = false;
    Eigen::Vector2d velocity = Eigen::Vector2d::Zero();
    Eigen::Vector2d variance = Eigen::Vector2d::Zero();
  };

  RawMotionDecision rawMotion(int64_t imu_stamp_ns) const;

  struct OpticalPrefix
  {
    std::optional<double> vx;
    int64_t stamp_ns = 0;
  };

  OpticalPrefix opticalPrefix(int64_t t) const;
  using WheelRevision = std::pair<int64_t, bool>;
  bool
  recordReplay(const SensorEvent& event, const std::string& source, const ReplayResult& result);
  std::vector<WheelRevision> reconcileReplay(const std::vector<ReplayDecision>& revised);
  void retireObservation(const std::string& source);
  void resetObservationCache();

  void clearLateral()
  {
    fusion_.have_lateral = false;
  }

  int64_t lastAccepted(const char* source) const;

  int64_t recentAxisStamp(const char* axis, int64_t stamp) const
  {
    // An observation can arrive before an older IMU callback. Query the
    // accepted prefix after replay revisions, never the future frontier.
    const auto it = accepted_stamps_.find(axis);
    if (it == accepted_stamps_.end()) {
      return 0;
    }
    auto end = it->second.upper_bound(stamp);
    if (end == it->second.begin()) {
      return 0;
    }
    const auto last = *--end;
    return last > 0 && stamp - last <= 100000000LL ? last : 0;
  }

  struct ActivationInputs
  {
    TrackingState state = TrackingState::UNINITIALIZED;
    int64_t now_ns = 0;
    bool initialized = false;
    bool have_imu = false;
    bool imu_values_finite = false;
    int64_t selected_imu_ns = 0;
    std::chrono::steady_clock::time_point selected_imu_receive{};
    bool simulation_clock_paused = false;
    bool use_kistler = true;
    bool use_wheel = true;
    bool filter_valid = false;
  };

  struct ActivationDecision
  {
    bool allowed = false;
    bool imu_fresh = false;
    bool velocity_fresh = false;
    bool filter_valid = false;
    TrackingState state = TrackingState::UNINITIALIZED;
    bool simulation_clock_paused = false;
  };

  /** @brief Single decision used by the trigger service for publication activation. */
  ActivationDecision activation(const ActivationInputs& input,
                                std::chrono::steady_clock::time_point steady_now) const;
  /** @brief Detect a deliberately paused simulated clock without modifying sensor time. */
  bool
  observeClock(int64_t now_ns, bool use_sim_time, std::chrono::steady_clock::time_point steady_now);
  /** @brief Record one accepted/rejected event and its Header-time reason. */
  void
  record(const std::string& source, bool accepted, int64_t stamp_ns, const std::string& reason);
  /** @brief Re-apply a delayed-replay decision change without double counting. */
  void revise(const std::string& source,
              bool was_accepted,
              bool accepted,
              int64_t stamp_ns,
              const std::string& reason);
  /** @brief Record transport reception without taking the filter-state mutex. */
  void recordReceived(const std::string& source, std::chrono::steady_clock::time_point received);
  void expectSource(const std::string& source);
  std::map<std::string, ReceiveHealth> receiveSnapshot() const;
  bool hasAcceptedPosition(bool use_lidar_pose, bool use_gnss) const;
  /** @brief Classify state from initialization and age of accepted observations. */
  TrackingState state(int64_t now_ns,
                      bool initialized,
                      bool use_lidar_pose = true,
                      bool use_gnss = false,
                      bool active = false,
                      int64_t active_elapsed_ns = 0) const;

  struct TrackingInputs
  {
    int64_t now_ns = 0;
    bool initialized = false;
    bool use_lidar_pose = true;
    bool use_gnss = false;
    bool active = false;
    int64_t active_elapsed_ns = 0;
    int64_t committed_imu_ns = 0;
    bool both_imu_unavailable = false;
    bool waiting_for_imu = false;
    bool horizontal_limited = false;
  };

  /** @brief Combine accepted position and committed IMU health; velocity stays an admission input.
   */
  TrackingState trackingState(const TrackingInputs& input) const;

  struct StatusInputs
  {
    TrackingInputs tracking;
    std::chrono::steady_clock::time_point steady_now{};
    bool simulation_clock_paused = false;
    bool publication_active = false;
    bool activation_requested = false;
    std::string activation_wait_reason;
    bool kistler_enabled = true;
    bool radar_enabled = false;
    int64_t radar_y_ns = 0;
    bool wheel_enabled = true;
    bool gnss_enabled = false;
    bool lidar_enabled = true;
    bool vectornav_selected = false;
    bool bosch_selected = false;
    int vectornav_calibration_pairs = 0;
  };

  struct SourceStatus
  {
    SourceHealth events;
    bool has_event_record = false;
    std::string status;
    uint8_t level = 0;
    uint8_t ros_level = 0;
  };

  struct ReceiveStatus
  {
    ReceiveHealth packets;
    std::string status;
    uint8_t level = 0;
    double timeout_s = 0.;
  };

  struct StatusSnapshot
  {
    std::chrono::steady_clock::time_point steady_now{};
    TrackingState state = TrackingState::UNINITIALIZED;
    bool initialized = false;
    bool publication_active = false;
    bool activation_requested = false;
    std::string activation = "OFF";
    std::string activation_wait_reason;
    bool simulation_clock_paused = false;
    bool first_position_waiting = false;
    bool imu_fresh = false;
    bool lidar_fresh = false;
    bool vy_fresh = false;
    int64_t committed_imu_ns = 0;
    int vectornav_calibration_pairs = 0;
    std::string imu_source = "none";
    std::string vx_source = "none";
    std::string vy_source = "none";
    std::string sensor_message;
    // One record per logical observation and per physical receive channel.
    // Transport receipt is deliberately not proof of observation acceptance.
    std::map<std::string, SourceStatus> sources;
    std::map<std::string, ReceiveStatus> receives;
    uint8_t overall_level = 1;
    uint8_t sensor_level = 1;
  };

  /** Consistent decision snapshot shared by ROS diagnostics and terminal output. */
  StatusSnapshot status(const StatusInputs& input) const;
  /** @brief Clear freshness after a filter reset while preserving lifetime counters. */
  void resetFreshness();

  /** @brief Read source diagnostics; caller must hold the owning node mutex. */
  const std::map<std::string, SourceHealth>& sources() const
  {
    return sources_;
  }

private:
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
    std::chrono::steady_clock::time_point received{};
    // LIDAR payload
    double lidar_nis = std::numeric_limits<double>::quiet_NaN();
    Eigen::Vector3d lidar_covariance =
        Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
  };

  std::deque<DecisionRecord> decisions_;
  FusionCache fusion_;
  void projectX(const DecisionRecord* record);
  void projectY(const DecisionRecord* record);
  void projectLidar(const DecisionRecord* record);

  bool acceptedFresh(const char* source, int64_t now_ns, int64_t max_age_ns) const;
  int64_t last_clock_ros_ns_ = 0;
  std::chrono::steady_clock::time_point last_clock_advance_steady_{};
  bool simulation_clock_paused_ = false;
  std::map<std::string, SourceHealth> sources_;
  /// Accepted Header times still inside the delayed-replay revision window.
  std::map<std::string, std::multiset<int64_t>> accepted_stamps_;
  mutable std::mutex receive_mutex_;
  std::map<std::string, ReceiveHealth> received_;
};

// Output trust is lost on actual input/position failure, not merely a lower
// map weight. A transient fault needs a newer accepted position observation
// and healthy continuous propagation before it can clear.
class OutputTrust
{
public:
  void markLost(int64_t t)
  {
    if (reason_ && recovery_after_ns_ == 0) {
      return; // numerical/IMU conflict
    }
    reason_ = "TRACK_LOST_WAIT_POSITION";
    recovery_after_ns_ = std::max(recovery_after_ns_, t);
  }

  void observe(double speed,
               bool optical_x,
               bool optical_y,
               bool imu_conflict,
               bool lost,
               int64_t t,
               int64_t recovery_stamp = 0)
  {
    if (reason_ && recovery_after_ns_ == 0) {
      return;
    }
    if (imu_conflict || !std::isfinite(speed)) {
      reason_ = imu_conflict ? "IMU_DISAGREEMENT_RELOCALIZE" : "NONFINITE_SPEED";
      recovery_after_ns_ = 0;
      return;
    }
    if (speed >= 25.) {
      high_speed_ = true;
    }
    if (speed < 20.) {
      high_speed_ = false;
    }
    if (lost) {
      markLost(t);
    } else if (high_speed_ && (!optical_x || !optical_y)) {
      reason_ = !optical_x && !optical_y ? "OPTICAL_XY_WAIT_POSITION"
                : !optical_x             ? "OPTICAL_X_WAIT_POSITION"
                                         : "OPTICAL_Y_WAIT_POSITION";
      recovery_after_ns_ = std::max(recovery_after_ns_, t);
    } else if (recovery_after_ns_ > 0 && recovery_stamp > recovery_after_ns_ &&
               recovery_stamp <= t) {
      reason_ = nullptr;
      recovery_after_ns_ = 0;
    }
  }

  int64_t recoveryAfter() const
  {
    return recovery_after_ns_;
  }

  const char* reason() const
  {
    return reason_;
  }

private:
  bool high_speed_ = false;
  int64_t recovery_after_ns_ = 0;
  const char* reason_ = nullptr;
};
} // namespace eskf_localizer
