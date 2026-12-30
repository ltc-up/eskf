#pragma once
#include <deque>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>
#include "eskf_localizer/estimation/radar_motion.hpp"

#include "eskf_localizer/kalman_filter/eskf_filter.hpp"

namespace eskf_localizer {

/** Radar velocity handoff qualification mode (default Off preserves FA21). */
enum class RadarHandoffMode
{
  Off = 0,
  Decoupled = 2
};

struct RadarHandoffConfig
{
  RadarHandoffMode mode = RadarHandoffMode::Off;
  int ready_scans = 3;
  double strong_variance = .0025;
  double conservative_variance = .01;
  double direction_budget_mps = .025;
  int64_t continuity_ns = 120000000LL;
  int64_t wheel_freshness_ns = 80000000LL;
  bool valid(std::string* reason = nullptr) const;
};

enum class VyOwner
{
  None = 0,
  Kistler = 1,
  Radar = 2
};

/** Explicit per-axis ownership and source-continuity tickets at physical time. */
struct RadarOwnership
{
  VyOwner vy_owner = VyOwner::None;
  int64_t vy_valid_until_ns = 0;

  bool radarOwnsVy(int64_t t) const
  {
    return vy_owner == VyOwner::Radar && vy_valid_until_ns > 0 && t <= vy_valid_until_ns;
  }
};

struct RadarHandoffMotionPoint
{
  int64_t stamp_ns = 0;
  Eigen::Vector3d p_base = Eigen::Vector3d::Zero();
};

/** Replay-snapshotted qualification, physical-time and axis-ownership state. */
struct RadarHandoffState
{
  int64_t continuity_until_ns = 0;
  int64_t last_consistent_ns = 0;
  int64_t last_good_ns = 0;
  int consecutive = 0;
  int ramp_index = 0;
  bool strong_ready = false;
  bool conflict = false;
  bool qualification_invalidated = false;
  int64_t wheel_stamp_ns = 0;
  double wheel_median_mps = std::numeric_limits<double>::quiet_NaN();
  double wheel_max_mps = std::numeric_limits<double>::quiet_NaN();
  bool wheel_present = false;
  int64_t kistler_stamp_ns = 0;
  bool kistler_valid = false;
  bool kistler_use_y = false;
  bool kistler_seen = false;
  std::deque<RadarHandoffMotionPoint> motion;
};

/** One event identity per Radar Header. Only lateral velocity is fused. */
struct RadarLateralMeasurement
{
  double vy_mps = 0.0;
  double variance_m2s2 = 0.0025;
  int64_t stamp_ns = 0;
  // Evidence only: a qualified full planar fit, independent of the vy update.
  // Never turns this one-axis observation into a two-axis state update.
  bool planar_evidence_valid = false;
  Eigen::Vector2d planar_evidence_mps = Eigen::Vector2d::Zero();
  int64_t evidence_available_ns = 0;
  bool evidence_only = false;
  // Immutable R0 cloud for replay-deterministic qualification/diagnostics.
  std::shared_ptr<const std::vector<RadarPoint>> quality_points{};
  bool invalid_fit = false;
  bool hasReplayEvidence() const { return invalid_fit || planar_evidence_valid; }
};

inline LinearizedObservation radarLateralObservation(const EskfState& x,
                                                     const Eigen::Vector3d& omega,
                                                     const Eigen::Vector3d& imu_in_base,
                                                     const RadarLateralMeasurement& z)
{
  const Eigen::Vector3d v = x.R.transpose() * x.v;
  LinearizedObservation o;
  o.source = "RADAR";
  o.nis_limit = 10.827566;
  o.residual = Eigen::VectorXd::Constant(1, z.vy_mps - (v - (omega - x.bg).cross(imu_in_base)).y());
  o.H = Eigen::MatrixXd::Zero(1, 15);
  o.H.block<1, 3>(0, 3) = x.R.transpose().row(1);
  o.H.block<1, 3>(0, 6) = skew(v).row(1);
  o.H.block<1, 3>(0, 9) = -skew(imu_in_base).row(1);
  o.R = Eigen::MatrixXd::Constant(1, 1, z.variance_m2s2);
  return o;
}

inline bool RadarHandoffConfig::valid(std::string* reason) const
{
  const auto fail = [&](const char* why) {
    if (reason) *reason = why;
    return false;
  };
  if (ready_scans < 1 || ready_scans > 20)
    return fail("invalid handoff scan window");
  if (!(std::isfinite(strong_variance) && strong_variance > 0. &&
        std::isfinite(conservative_variance) && conservative_variance >= strong_variance))
    return fail("invalid handoff variance floor");
  if (!(std::isfinite(direction_budget_mps) && direction_budget_mps > 0.))
    return fail("invalid directional budget");
  if (!(continuity_ns >= 1000000LL && wheel_freshness_ns >= 1000000LL))
    return fail("invalid continuity/freshness window");
  return true;
}
} // namespace eskf_localizer
