#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <type_traits>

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
      double window_order_margin_m = 0.10;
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

    /// Per-source 64-entry velocity ring buffers (§9.1).
    std::array<VelocitySample, 64> optical_velocity{};
    uint32_t optical_velocity_head = 0;
    uint32_t optical_velocity_count = 0;
    std::array<VelocitySample, 64> wheel_velocity{};
    uint32_t wheel_velocity_head = 0;
    uint32_t wheel_velocity_count = 0;

    TrustSource trust_source = TrustSource::None;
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

private:
  Config config_;
  State state_;
};

} // namespace eskf_localizer
