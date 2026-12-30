#pragma once

#include <cstdint>
#include <string>
#include <vector>
#include <deque>
#include <chrono>
#include <optional>
#include "eskf_localizer/manager/state_machine.hpp"
#include "eskf_localizer/measurements/velocity.hpp"

#include "eskf_localizer/kalman_filter/eskf_state.hpp"
#include "eskf_localizer/kalman_filter/imu_propagation.hpp"

namespace eskf_localizer {

/**
 * @brief Build the initial IMU-origin state from map/base pose and first IMU.
 *
 * Initial pose uses `map -> base_link`; the manager shifts it to the ESKF IMU
 * reference point using the configured lever arm. The caller supplies the
 * state time explicitly: a zero pose Header means "current pose", while a
 * historical Header is repropagated through buffered IMU history by the caller.
 */
class InitializationManager
{
public:
  /// Pose Header closer than this to the newest IMU is treated as current.
  static constexpr int64_t kCurrentPoseToleranceNs = 5000000LL;
  /// Longest bounded alignment of a historical pose without IMU coverage.
  static constexpr int64_t kMaxAlignmentNs = 500000000LL;
  /// Window around the pose time used to select a velocity seed.
  static constexpr int64_t kVelocitySeedWindowNs = 100000000LL;

  /** @brief Set the accepted base pose and its original sensor Header time.
   *  @param stamp_ns Sensor Header time, or 0 for a manual current pose. */
  void setPose(const Eigen::Vector3d& p_base, const Eigen::Matrix3d& R, int64_t stamp_ns);

  /** @brief Cache the latest valid body-frame IMU sample. */
  void setImu(const ImuSample& imu);

  /** @brief True after both a pose and an IMU sample have arrived. */
  bool ready() const
  {
    return pose_ready_ && imu_ready_;
  }

  bool poseReady() const
  {
    return pose_ready_;
  }

  int64_t poseStamp() const
  {
    return stamp_ns_;
  }

  const Eigen::Vector3d& position() const
  {
    return p_base_;
  }

  const Eigen::Matrix3d& rotation() const
  {
    return R_;
  }

  /** @brief Reject the latched pose and wait for a new initialization result. */
  void clearPose();

  /** @brief Initialization time decision from the pose Header and IMU history. */
  struct InitTiming
  {
    /// True when a decision (usable or rejected) was reached.
    bool decided = false;
    /// True when the pose cannot be transferred safely to the current epoch.
    bool reject = false;
    /// Stable rejection reason when `reject` is set.
    std::string reason;
    /// True when the pose is older than the IMU ring and was aligned by seed.
    bool aligned = false;
    /// True when replay must start at the pose time and consume buffered IMUs.
    bool repropagate = false;
    /// True when the pose is used directly at the newest IMU time.
    bool current = false;
    /// State time of the first replay checkpoint, nanoseconds.
    int64_t state_stamp_ns = 0;
    /// First buffered IMU strictly after the pose time (repropagation only).
    size_t first_replay_index = 0;
    /// Newest IMU time minus pose Header time, nanoseconds.
    int64_t pose_age_ns = 0;
  };

  /**
   * @brief Choose how a latched pose enters the current epoch.
   * @param imu_history Chronological valid IMU samples retained before init.
   */
  InitTiming resolveTiming(const std::vector<ImuSample>& imu_history) const;

  InitTiming resolveTiming() const
  {
    return resolveTiming(imu_history_);
  }

  // Candidate histories exist only for initialization; running replay owns
  // all committed observations. The coordinator may read the replay suffix.
  void recordImuHistory(const ImuSample& sample);
  void recordSeedCandidate(const OpticalVelocityMeasurement& sample);
  void recordSeedCandidate(const WheelVelocityMeasurement& sample);

  const std::vector<ImuSample>& imuHistory() const
  {
    return imu_history_;
  }

  void clearHistory();

  void clearOpticalHistory()
  {
    optical_history_.clear();
  }

  void clearWheelHistory()
  {
    wheel_history_.clear();
  }

  struct VelocitySeed
  {
    bool valid = false;
    Eigen::Vector3d v_map = Eigen::Vector3d::Zero();
    std::string source = "none";
    double vx = 0.;
  };

  VelocitySeed velocitySeedAt(int64_t target_ns,
                              const ImuSample* latest,
                              const Eigen::Vector3d& imu_in_base,
                              const Eigen::Vector3d& optical_in_imu,
                              const Eigen::Matrix3d& R_imu_optical) const;

  /** @brief Construct initial state and frozen initial covariance.
   *  @param lever IMU origin expressed in base_link coordinates, metres.
   *  @param state_stamp_ns State time used for the first replay checkpoint.
   *  @param v_map Initial map-frame velocity of the IMU origin, metres/second.
   *  @param position_offset_map Bounded-alignment displacement, metres. */
  Estimate initial(const Eigen::Vector3d& lever,
                   int64_t state_stamp_ns,
                   const Eigen::Vector3d& v_map,
                   const Eigen::Vector3d& position_offset_map = Eigen::Vector3d::Zero()) const;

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

  struct RelocalizationRequest
  {
    Eigen::Vector3d p_base = Eigen::Vector3d::Zero();
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    int64_t pose_stamp_ns = 0;
    int64_t now_ns = 0;
    bool stationary_confirmed = false;
    std::chrono::steady_clock::time_point steady_now{};
  };

  using SteadyClock = std::chrono::steady_clock;

  const InitializationReport& report() const
  {
    return report_;
  }

  int64_t lastPoseStamp() const
  {
    return last_relocalized_pose_ns_;
  }

  bool acceptPose(const Eigen::Vector3d& position,
                  const Eigen::Matrix3d& rotation,
                  int64_t stamp_ns,
                  SteadyClock::time_point received,
                  bool have_imu);
  bool expirePose(SteadyClock::time_point now, bool rewind);
  void resetEpoch();

  struct Plan
  {
    bool ready = false;
    InitTiming timing;
    Estimate estimate;
    ImuSample held;
    VelocitySeed seed;
    std::string health_rejection;
  };

  Plan prepare(const ImuSample& latest,
               const Eigen::Vector3d& imu_in_base,
               const Eigen::Vector3d& optical_in_imu,
               const Eigen::Matrix3d& R_imu_optical,
               int64_t max_future_ns);
  void rejectAttempt(const std::string& reason);
  void finish(const Plan& plan, int64_t frontier_ns);

  void clearStationaryEvidence();
  void updateStationaryEvidence(const ImuSample& imu,
                                bool have_imu,
                                const StateMachine::FusionCache& motion);
  void observeGlobalInitScan(int64_t stamp_ns,
                             const Eigen::Vector3d& position,
                             const Eigen::Matrix3d& rotation);
  std::optional<Estimate> prepareRelocalization(const RelocalizationRequest& request,
                                                const ImuSample& imu,
                                                bool have_imu,
                                                SteadyClock::time_point imu_receive,
                                                const StateMachine::FusionCache& motion,
                                                const Eigen::Vector3d& imu_in_base,
                                                std::string& reason);
  void commitRelocalization(int64_t pose_stamp_ns);

private:
  InitializationReport report_;
  uint64_t serial_ = 0;
  SteadyClock::time_point pose_deadline_{};
  int64_t stationary_since_ns_ = 0;
  int64_t stationary_evidence_ns_ = 0;
  int64_t last_relocalized_pose_ns_ = 0;
  Eigen::Vector3d scan_position_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d scan_rotation_ = Eigen::Matrix3d::Identity();
  int64_t last_global_init_scan_ns_ = 0;
  int64_t last_used_global_init_scan_ns_ = 0;
  const ImuSample* imuNear(int64_t target_ns, const ImuSample* latest) const;
  std::vector<ImuSample> imu_history_;
  std::deque<OpticalVelocityMeasurement> optical_history_;
  std::deque<WheelVelocityMeasurement> wheel_history_;
  /// Cached map/base pose, position in metres and base-to-map rotation.
  Eigen::Vector3d p_base_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d R_ = Eigen::Matrix3d::Identity();
  /// Pose Header time (0 means manual current pose) and newest IMU Header time.
  int64_t stamp_ns_ = 0;
  int64_t imu_stamp_ns_ = 0;
  /// Readiness latches; both are required before constructing the initial state.
  bool pose_ready_ = false;
  bool imu_ready_ = false;
};
} // namespace eskf_localizer
