#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <string>
#include <type_traits>

#include <Eigen/Core>

#include "eskf_localizer/kalman_filter/eskf_filter.hpp"
#include "eskf_localizer/manager/lidar_observation_manager.hpp"
#include "eskf_localizer/measurements/lidar_pose.hpp"

namespace eskf_localizer {

/**
 * @brief SIM-8 short-term velocity-fault / prediction-drift credibility
 *        supervisor (SIM8_DESIGN.md).
 *
 * C0 provides only the skeleton: the validated configuration, the fixed-size
 * snapshotted state and the disabled-mode guard. No detection, attribution or
 * recovery algorithm runs in C0, so a disabled supervisor is inert and only
 * exposes veto flags that later phases (V1/C2) will populate.
 *
 * This header depends only on the standard library (no ROS type) so the state
 * can be embedded in the replay `Snapshot` (trivially copyable, no heap). The
 * state stores vectors as fixed `std::array<double, N>` because the bundled
 * Eigen version's fixed-size matrices are not trivially copyable.
 */
class Sim8CredibilitySupervisor
{
public:
  /// State-machine phases from SIM8_DESIGN.md §5.3.
  enum class Phase { Tracking, Watching, Recovering, Confirming, Ambiguous };
  /// Physical velocity sources. Kistler is the optical velocity source (§6.1).
  enum class Source { None, Kistler, Wheel };
  /// Arbitration / attribution outcome from §4.5 and §6.2.
  enum class TrustSource {
    None, Agree, OpticalFault, WheelFault, Ambiguous, SingleSource, FaultNotFused
  };
  /// Credibility action recorded into the per-frame trace (§12.4).
  enum class Action { None, InflateStep };
  /// Per-frame credibility class for NDT (rho_l) and prediction (rho_p), §5.1.
  enum class Credibility { Unknown, Good, Suspect };

  struct Config {
    bool enable = false;
    bool diagnostics_only = false;
    bool covariance_repair = false;
    std::string sentinel_policy = "reject";
    bool sentinel_substitute = false;
    double soft_nis = 6.0;
    bool residual_gate = true;
    double residual_gate_m = 0.50;
    double residual_gate_ratio = 0.50;
    double residual_gate_tol_m = 0.50;
    double residual_gate_jump_m = 0.50;
    double residual_gate_hold_max_s = 2.0;

    struct Motion {
      bool enable = false;
      double k_sigma = 4.0;
      double wheel_sigma_scale = 1.5;
      double sigma_floor_m = 0.0;
      double max_dt_s = 0.35;
      double window_s = 0.5;
      double window_tol_m = 0.40;
      unsigned persistence_n = 2;
      unsigned persistence_m = 3;
    } motion;

    struct Velocity {
      double window_s = 0.5;
      double disagree_mps = 0.60;
      double severe_disagree_mps = 2.5;
      double zero_eps_mps = 0.05;
      double zero_other_mps = 0.5;
      double zero_dwell_s = 0.5;
      bool fallback = false;
    } velocity;

    struct Recovery {
      bool enable = false;
      double min_dp_m = 0.40;
      double max_dp_m = 2.0;
      double attribution_cos = 0.80;
      double orth_tol_m = 0.50;
      double magnitude_tol_m = 0.50;
      double lateral_tol_m = 0.30;
      double longitudinal_ratio = 0.80;
      double cap_rate_mps = 3.0;
      double cap_max_m = 0.30;
      double beta_max_m2 = 4.0;
      double corr_max_m = 2.0;
      double max_recovery_s = 1.0;
      double suppress_s = 0.5;
      double suppress_max_s = 2.0;
      unsigned confirm_frames = 2;
      bool yaw_enable = false;
    } recovery;

    /// @brief Throw std::invalid_argument on any illegal value (§10.1).
    void validate() const;
  };

  /**
   * @brief Fixed-size, trivially copyable, heap-free state embedded in the
   *        replay Snapshot (§9.1). C0 only default-initializes it.
   */
  struct State {
    struct PoseRingEntry {
      int64_t stamp_ns = 0;
      std::array<double, 3> p{};  // map ENU position, metres
      double yaw = 0.0;
    };
    struct VelocitySample {
      int64_t stamp_ns = 0;
      double vx = 0.0;
      double vy = 0.0;
    };

    Phase phase = Phase::Tracking;
    int64_t epoch = 0;

    /// 32-entry ESKF pose ring for t_ref lookback: stamp, post-update position, yaw.
    std::array<PoseRingEntry, 32> pose_ring{};
    uint32_t pose_ring_head = 0;
    uint32_t pose_ring_count = 0;

    /// Prediction drift measures in map XY, §4.5.
    std::array<double, 2> d_P_window{};
    std::array<double, 2> d_P_init{};
    std::array<double, 2> d_P_rem{};

    /// Last accepted NDT pose/stamp (§9.1).
    std::array<double, 3> last_accepted_p{};
    double last_accepted_yaw = 0.0;
    int64_t last_accepted_stamp_ns = 0;

    /// Per-source velocity ring buffers (§9.1). 256 entries span the 0.5 s
    /// endpoint window at up to 500 Hz; the real Loop8 streams are 250 Hz,
    /// so a 64-entry ring covered only half the window on the test vehicle.
    std::array<VelocitySample, 256> optical_velocity{};
    uint32_t optical_velocity_head = 0;
    uint32_t optical_velocity_count = 0;
    std::array<VelocitySample, 256> wheel_velocity{};
    uint32_t wheel_velocity_head = 0;
    uint32_t wheel_velocity_count = 0;

    /// 16-entry raw NDT map pose ring, updated on every LiDAR frame regardless
    /// of acceptance (§4.3 endpoint window and C1c evidence).
    struct RawPoseEntry {
      int64_t stamp_ns = 0;
      std::array<double, 3> p{};  // raw NDT map position, metres
      double yaw = 0.0;
    };
    std::array<RawPoseEntry, 16> raw_ndt_ring{};
    uint32_t raw_ndt_head = 0;
    uint32_t raw_ndt_count = 0;

    /// Current-frame evidence pinned by residualHold(). All stay fixed-size.
    std::array<double, 3> frame_prior_p{};
    double frame_prior_yaw = 0.0;
    int64_t frame_prior_stamp_ns = 0;
    bool frame_prior_valid = false;
    double frame_r_yaw = 0.0;
    bool frame_motion_valid = false;
    bool frame_motion_k_ok = false, frame_motion_w_ok = false;
    bool frame_motion_cons_ok = false, frame_motion_trust_ok = false;
    bool frame_matcher_ok = true;
    bool frame_cov_ok = true;
    bool frame_bypass_monitor = false, frame_force_usable = false;
    /// A substitutable sentinel frame that failed admission must not fuse (§7.2).
    bool frame_reject_sentinel_unverified = false;
    int64_t evidence_stamp_ns = 0;

    /// Per-NDT-frame persistence histories, newest at head-1 (§4.3, §4.4).
    std::array<uint8_t, 16> motion_hist{};
    uint32_t motion_hist_head = 0;
    std::array<uint8_t, 16> disagree_hist{};
    uint32_t disagree_hist_head = 0;
    struct TrustStampEntry {
      int64_t stamp_ns = 0;
      uint8_t trust = 0;  // static_cast of TrustSource
    };
    std::array<TrustStampEntry, 16> trust_hist{};
    uint32_t trust_hist_head = 0;

    /// Current velocity-window classification evidence (§4.4, §6.2).
    bool vel_mu_valid = false;
    double vel_mu_x = 0.0;
    bool window_k_ok = false, window_w_ok = false, window_cons_ok = false;
    double window_k = 0.0, window_w = 0.0, window_cons = 0.0;
    bool match_kistler = false, match_wheel = false;
    /// Diagnostic-only trace fields for the 0.5 s endpoint window (§12.4).
    bool window_dpl_valid = false;
    std::array<double, 2> window_dpl{};
    double window_yaw = 0.0;
    /// Diagnostic-only trace fields copied from the current frame evidence.
    double frame_base_nis = std::numeric_limits<double>::quiet_NaN();
    double frame_r_x = 0.0, frame_r_y = 0.0;
    bool optical_window_valid = false, wheel_window_valid = false;

    /// d_P_window candidate pinned on the current frame (§4.5). C1 stores it;
    /// entry freezing / d_P_rem belong to C2.
    std::array<double, 2> d_P_candidate{};
    bool d_P_candidate_valid = false;
    int64_t d_P_ref_stamp_ns = 0;

    /// Previous-frame inputs for the C1c residual-step trigger (§7.5).
    std::array<double, 3> prev_prior_p{};
    int64_t prev_prior_stamp_ns = 0;
    bool prev_prior_valid = false;
    double prev_residual_norm = 0.0;
    bool prev_residual_valid = false;
    double short_cons_residual_norm = 0.0;
    bool short_cons_valid = false;
    bool short_cons_motion_ok = false;

    /// C2 recovery episode (§5.3, §8). Entry/freeze bookkeeping and the
    /// diagnostics of the last accepted bounded inflation step.
    std::array<uint8_t, 16> recovery_hist{};
    uint32_t recovery_hist_head = 0;
    int64_t watch_since_ns = 0;
    int64_t recovery_since_ns = 0;
    int64_t ambiguous_since_ns = 0;
    uint32_t confirm_count = 0;
    double last_beta = 0.0;
    double last_c_max = 0.0;
    double last_c_actual = 0.0;
    /// Diagnostic-only: last accepted C2 step satisfied delta_p.d_P_init<0.
    bool last_beta_sign_ok = false;

    /// Continuous zero/stuck dwell trackers (§4.4).
    int64_t optical_zero_since_ns = 0;
    int64_t wheel_zero_since_ns = 0;

    TrustSource trust_source = TrustSource::None;
    /// Admitted trusted-velocity source value for this frame (§6.2). Valid only
    /// when trust_valid; never used for suppression in C1.
    bool trust_valid = false;
    double trust_vx = 0.0;
    double trust_vy = 0.0;
    Credibility rho_l = Credibility::Unknown;
    Credibility rho_p = Credibility::Unknown;
    bool motion_ok = false;
    double corr_total = 0.0;

    /// Residual-watch state (§7.5).
    bool residual_watch = false;
    int64_t residual_watch_since_ns = 0;
    bool residual_hold = false;

    Source veto_source = Source::None;
    bool suppress_wheel = false;
    int64_t suppress_until_ns = 0;
    /// Diagnostic-only: diagnostics_only mode would have vetoed this frame.
    bool would_be_veto = false;
    /// Fault onset of the current suppression episode; caps continuous
    /// suppression at suppress_max_s (§6.3).
    int64_t veto_since_ns = 0;
    /// Latched after the suppression cap so a persistent fault is not
    /// suppressed indefinitely (§6.3).
    bool veto_capped = false;
    int64_t confirm_since_ns = 0;
    Action last_action = Action::None;
    /// Fixed-size diagnostic reason; C0 leaves it empty.
    std::array<char, 48> reject_reason{};
  };
  static_assert(std::is_trivially_copyable_v<State>,
                "SIM-8 supervisor state must be trivially copyable for Snapshot");

  Sim8CredibilitySupervisor();
  explicit Sim8CredibilitySupervisor(const Config& config);

  bool enabled() const { return config_.enable; }
  const Config& config() const { return config_; }
  Config& config() { return config_; }

  /// @brief Reset the snapshotted state to defaults; configuration is kept.
  void reset() { state_ = State{}; }
  State& state() { return state_; }
  const State& state() const { return state_; }

  /// @brief True while the optical (Kistler) velocity source is vetoed (§6.3).
  bool opticalVeto() const {
    if (!config_.enable) return false;
    return state_.veto_source == Source::Kistler;
  }
  /// @brief True while the wheel source is vetoed (WHEEL_FAULT, or OPTICAL_FAULT
  ///        with fallback=false setting suppress_wheel), §6.3.
  bool wheelVeto() const {
    if (!config_.enable) return false;
    return state_.veto_source == Source::Wheel || state_.suppress_wheel;
  }
  /// @brief Committed-snapshot veto predicates used by DelayedReplay.
  bool opticalVeto(const State& s) const {
    return config_.enable && s.veto_source == Source::Kistler;
  }
  bool wheelVeto(const State& s) const {
    return config_.enable && (s.veto_source == Source::Wheel || s.suppress_wheel);
  }

  /// Inputs computed by DelayedReplay::step for one managed LiDAR frame.
  struct LidarEvidence {
    double base_nis = std::numeric_limits<double>::quiet_NaN();
    Eigen::Vector3d r_xy = Eigen::Vector3d::Zero();  // map ENU position residual
    double r_yaw = 0.0;                              // horizontal yaw residual, rad
    double residual_norm = 0.0;                      // ||r_xy||
    bool residual_valid = false;
    /// ESKF-predicted base_link map position at this frame (prior).
    Eigen::Vector3d prior_base = Eigen::Vector3d::Zero();
    /// Prior map yaw (estimate R), radians, for body-to-map velocity rotation.
    double prior_yaw = 0.0;
  };

  /// C2 command for one managed LiDAR frame (§8.1, §8.2).
  struct RecoveryCommand {
    /// True when the frame should run the bounded prior-inflation update.
    bool active = false;
    /// True on the Watching -> Recovering transition frame.
    bool enter = false;
    /// Unit map-XY axis `u`, signed by the frozen d_P_init.
    Eigen::Vector2d u = Eigen::Vector2d::Zero();
    double beta = 0.0;
    double c_max = 0.0;
  };

  /**
   * @brief Advance the C2 phase machine and, while Recovering, compute this
   *        frame's bounded inflation command.
   *
   * Reads the frame evidence refreshed by residualHold()/onLidarPreview() and
   * mutates phase, d_P_init/d_P_rem and the persistence history. A caller that
   * cannot commit the returned command must restore the pre-frame snapshot.
   */
  RecoveryCommand recoveryCommand(const Estimate& estimate, const LidarPoseMeasurement& z,
                                  const LidarObservationManager::Decision& decision,
                                  const LidarEvidence& evidence,
                                  const LidarObservationManager::State& lidar_state,
                                  State& state) const;

  /// Book-keeping after a C2 update was accepted (§8.2 step 6-7).
  void onRecoveryAccepted(const Eigen::Vector2d& delta_p, double c_max, double beta,
                          int64_t stamp_ns, State& state) const;

  /// Raw velocity tap: finite samples enter a per-source 256-entry window.
  void onOptical(int64_t stamp_ns, double vx, double vy, State& state) const;
  void onWheel(int64_t stamp_ns, double vx, State& state) const;

  /// C1c residual watch. Must be called before onLidarPreview() each frame; it
  /// also refreshes the per-frame evidence used by the preview admissions.
  bool residualHold(const Estimate& estimate, const LidarPoseMeasurement& z,
                    const LidarObservationManager::Decision& decision,
                    const LidarEvidence& evidence,
                    const LidarObservationManager::State& lidar_state,
                    State& state) const;

  /// Admission flags (sentinel, monitor bypass, fitness force) and ring append.
  void onLidarPreview(const Estimate& estimate, const LidarPoseMeasurement& z,
                      const LidarObservationManager::Decision& decision,
                      const LidarEvidence& evidence,
                      const LidarObservationManager::State& lidar_state,
                      State& state) const;

  /// Post-update bookkeeping: accepted pose, rho_l, d_P_window, post pose ring.
  void onLidarApplied(const UpdateResult& update, const Estimate& post,
                      const Eigen::Vector3d& post_base, State& state) const;

  /// C1c hold: append propagated ESKF pose and raw NDT pose, no acceptance.
  void onLidarHeld(const LidarPoseMeasurement& z, const Estimate& propagated,
                   const Eigen::Vector3d& propagated_base,
                   double residual_norm, State& state) const;

private:
  Config config_;
  State state_;
};

} // namespace eskf_localizer
