#pragma once

#include <array>
#include <string>
#include <optional>
#include <vector>

#include "eskf_localizer/delayed_replay.hpp"

namespace eskf_localizer {

/** Research-only 100 Hz fusion route. Never connected to production publishers. */
class PeriodicFusionCandidate
{
public:
  struct Config
  {
    enum class ReuseMode { FarReferenceRepeated, SingleUse, BoundedInformation };
    enum class VelocityMode { PeriodicCache, RawHeaderSingleUse };
    int64_t period_ns = 10000000;
    /// Grid phase in [0, period); zero is the global epoch-aligned 100 Hz grid.
    int64_t tick_phase_ns = 0;
    int64_t lidar_timeout_ns = 1000000000;
    int64_t velocity_timeout_ns = 100000000;
    int64_t imu_fresh_ns = 25000000;
    double age_covariance_gain_per_s = 10.0;
    /// LiDAR policy; kept as reuse_mode for existing isolated callers.
    ReuseMode reuse_mode = ReuseMode::BoundedInformation;
    /// Production EKF uses pose smoothing but single-use velocity updates.
    ReuseMode velocity_reuse_mode = ReuseMode::SingleUse;
    /// Keep velocity observations at their physical Header rather than moving
    /// them to the periodic tick. A late sample is reported as a failed
    /// submission when frozen virtual history would need rebuilding.
    VelocityMode velocity_mode = VelocityMode::PeriodicCache;
    SensorEvent::RobustMode robust_mode = SensorEvent::RobustMode::RawGateConservative;
    std::array<double, 6> lidar_robust_diagonal{5.0, 1.0, 4.0, 0.3, 0.3, 0.3};
    std::array<double, 2> optical_robust_diagonal{2.0, 1.0};
    std::array<double, 1> wheel_robust_diagonal{2.0};
  };
  struct TickResult
  {
    struct CacheDrop
    {
      std::string channel;
      int64_t physical_header_ns = 0;
      std::string reason;
    };
    struct PhysicalUsage
    {
      int64_t last_header_ns = 0;
      uint32_t accepted_shares = 0;
      double nominal_precision_used = 0.;
    };
    struct UpdateDiagnostic
    {
      std::string channel;
      int64_t physical_header_ns = 0;
      int64_t virtual_header_ns = 0;
      ReplayResult replay;
      uint64_t compute_ns = 0;
      Eigen::Matrix<double, 15, 1> correction = Eigen::Matrix<double, 15, 1>::Zero();
      Eigen::Matrix<double, 15, 1> P_diagonal_before = Eigen::Matrix<double, 15, 1>::Zero();
      Eigen::Matrix<double, 15, 1> P_diagonal_after = Eigen::Matrix<double, 15, 1>::Zero();
    };
    bool advanced = false;
    Estimate posterior;
    int64_t output_stamp_ns = 0;
    int64_t real_imu_frontier_ns = 0;
    Eigen::Vector3d p_base_map = Eigen::Vector3d::Zero();
    Eigen::Matrix3d R_base_map = Eigen::Matrix3d::Identity();
    Eigen::Vector3d v_base_body = Eigen::Vector3d::Zero();
    Eigen::Vector3d omega_body = Eigen::Vector3d::Zero();
    /// Jacobian-projected 15D state uncertainty; excludes IMU sample noise.
    Eigen::Matrix<double, 6, 6> pose_covariance_base = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 6> twist_covariance_base = Eigen::Matrix<double, 6, 6>::Zero();
    int64_t newest_lidar_origin_ns = 0;
    size_t virtual_submissions = 0;
    size_t accepted_updates = 0;
    size_t expired_lidar = 0;
    size_t expired_velocity = 0;
    std::vector<CacheDrop> cache_drops;
    uint64_t epoch = 0;
    /// LiDAR, Kistler x, Kistler y, Wheel in that order; survives cache eviction.
    std::array<PhysicalUsage, 4> physical_usage{};
    std::vector<ReplayResult> updates;
    std::vector<UpdateDiagnostic> update_diagnostics;
  };

  PeriodicFusionCandidate(const Estimate& initial, const ImuSample& held,
                          const ImuNoise& noise, const Eigen::Vector3d& imu_in_base,
                          const Eigen::Vector3d& gnss_in_imu,
                          const Eigen::Vector3d& optical_in_imu,
                          const Eigen::Matrix3d& R_imu_optical,
                          Config config);
  PeriodicFusionCandidate(const Estimate& initial, const ImuSample& held,
                          const ImuNoise& noise, const Eigen::Vector3d& imu_in_base,
                          const Eigen::Vector3d& gnss_in_imu,
                          const Eigen::Vector3d& optical_in_imu,
                          const Eigen::Matrix3d& R_imu_optical);

  /// Original IMU Header and sample are always ingested; no periodic fake IMU.
  ReplayResult ingestImu(const ImuSample& sample);
  /// GNSS retains original Header and existing mode/region decision upstream.
  ReplayResult ingestGnss(const GnssMeasurement& measurement);
  /// Fuse the selected raw Kistler axes at their original Header. Source
  /// arbitration and physical identity are applied before DelayedReplay.
  ReplayResult ingestOpticalHeader(const OpticalVelocityMeasurement& velocity);
  /// Fuse selected raw Wheel vx at its original Header.
  ReplayResult ingestWheelHeader(const WheelVelocityMeasurement& velocity);
  /// Cache a physical matched pose; its Header remains available in each virtual update.
  bool cacheLidar(const LidarPoseMeasurement& pose,
                  const std::array<double, 6>& variance);
  bool cacheOptical(const OpticalVelocityMeasurement& velocity);
  bool cacheWheel(const WheelVelocityMeasurement& velocity);
  void invalidateLidar();
  void invalidateOptical();
  void invalidateWheel();
  /// Caller supplies a newly validated epoch after relocation or a real IMU gap.
  void reset(const Estimate& initial, const ImuSample& held);
  /// Tick only when the real IMU frontier already covers this instant.
  TickResult tick(int64_t stamp_ns);
  Estimate current() const { return replay_.current(); }
  bool at(int64_t stamp_ns, Estimate& out) const { return replay_.at(stamp_ns, out); }

private:
  struct LidarCache
  {
    LidarPoseMeasurement pose;
    std::array<double, 6> variance{};
  };
  struct PhysicalChannel
  {
    int64_t last_header_ns = 0;
    uint32_t accepted_uses = 0;
    double nominal_precision_used = 0.;
  };
  bool statesFor(int64_t origin_ns, int64_t tick_ns,
                 Estimate& origin, Estimate& tick,
                 ImuSample& origin_imu, ImuSample& tick_imu) const;
  uint64_t nextId() { return next_id_++; }
  Config config_;
  DelayedReplay replay_;
  Eigen::Vector3d imu_in_base_;
  OpticalVelocityObservation optical_model_;
  WheelVelocityObservation wheel_model_;
  std::optional<LidarCache> lidar_;
  std::optional<OpticalVelocityMeasurement> optical_x_;
  std::optional<OpticalVelocityMeasurement> optical_y_;
  std::optional<WheelVelocityMeasurement> wheel_;
  std::array<double, 6> adaptive_pose_variance_{};
  PhysicalChannel lidar_identity_;
  PhysicalChannel optical_x_identity_;
  PhysicalChannel optical_y_identity_;
  PhysicalChannel wheel_identity_;
  enum class VxSource { None, Optical, Wheel };
  VxSource selected_vx_source_ = VxSource::None;
  uint64_t epoch_ = 1;
  uint64_t next_id_ = 1;
  int64_t last_tick_ns_ = 0;
  int64_t next_tick_ns_ = 0;
  int64_t last_accepted_imu_ns_ = 0;
  int64_t selected_vx_stamp_ns_ = 0;
  int64_t last_physical_lidar_ns_ = 0;
};

} // namespace eskf_localizer
