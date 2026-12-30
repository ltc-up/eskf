#pragma once
#include <chrono>
#include <cmath>
#include <deque>
#include <limits>
#include <memory>
#include <string>
#include <vector>
#include <array>
#include <algorithm>
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include "eskf_localizer/kalman_filter/eskf_filter.hpp"

namespace eskf_localizer {

// optical_velocity
/** @brief Raw Kistler vx/vy sample in sensor axes and its Header timestamp. */
struct OpticalVelocityMeasurement
{
  /// Raw sensor-plane vx/vy in metres per second; axes are selected independently.
  Eigen::Vector2d xy = Eigen::Vector2d::Zero();
  /// Frozen G2 per-axis variance, (m/s)^2.
  double variance = 0.26;
  /// Optional independent axis variances; defaults preserve the historical R.
  double variance_x = std::numeric_limits<double>::quiet_NaN();
  double variance_y = std::numeric_limits<double>::quiet_NaN();
  /// Set only after adapter status, timestamp and field checks pass.
  bool status_good = false;
  /// Allows distinct x-only and y-only events at the same Header stamp.
  bool use_x = true;
  bool use_y = true;
  /// Original Kistler sample time, nanoseconds.
  int64_t stamp_ns = 0;
  // Wall time for monitoring only. Replay never uses it in the update.
  std::chrono::steady_clock::time_point received = std::chrono::steady_clock::now();

  // Equal sensor Headers may be split, but a row must never be consumed twice.
  bool sharesAxis(const OpticalVelocityMeasurement& other) const
  {
    return (use_x && other.use_x) || (use_y && other.use_y);
  }

  double axisVariance(int axis) const
  {
    const double value = axis == 0 ? variance_x : variance_y;
    return std::isnan(value) ? variance : value;
  }
};

/** @brief Kistler planar velocity observation with angular-rate lever correction. */
class OpticalVelocityObservation
{
public:
  /**
   * @param sensor_in_imu Kistler reference point relative to IMU, metres.
   * @param R_imu_sensor Rotation mapping Kistler axes into IMU/body axes.
   */
  OpticalVelocityObservation(const Eigen::Vector3d& sensor_in_imu,
                             const Eigen::Matrix3d& R_imu_sensor)
      : lever_(sensor_in_imu), A_(R_imu_sensor.transpose().topRows<2>())
  {
  }

  /** @brief Linearize requested vx/vy axes using angular rate in rad/s. */
  LinearizedObservation linearize(const EskfState& x,
                                  const Eigen::Vector3d& omega,
                                  const OpticalVelocityMeasurement& z) const;
  /** @brief Check usable status, finite velocity and positive variance. */
  bool valid(const OpticalVelocityMeasurement& z) const;

private:
  Eigen::Vector3d lever_;
  Eigen::Matrix<double, 2, 3> A_;
};

/** @brief Require a usable status and finite positive variance for Kistler data. */
inline bool OpticalVelocityObservation::valid(const OpticalVelocityMeasurement& z) const
{
  return (z.use_x || z.use_y) && z.status_good && z.xy.allFinite() && z.variance > 0. &&
         std::isfinite(z.variance) &&
         (std::isnan(z.variance_x) || (std::isfinite(z.variance_x) && z.variance_x > 0.)) &&
         (std::isnan(z.variance_y) || (std::isfinite(z.variance_y) && z.variance_y > 0.));
}

/**
 * @brief Linearize Kistler vx/vy at its sensor point with angular-rate lever compensation.
 * @param x IMU-origin state; velocity is map-frame and rotation maps body to map.
 * @param omega Held body angular rate in rad/s at the same replay time.
 * @param z Raw Kistler velocity in m/s with independent-axis selection flags.
 * @return Selected residual rows and Jacobian in `[dp,dv,dtheta,dbg,dba]` order.
 */
inline LinearizedObservation OpticalVelocityObservation::linearize(
    const EskfState& x, const Eigen::Vector3d& omega, const OpticalVelocityMeasurement& z) const
{
  const Eigen::Vector3d vb = x.R.transpose() * x.v;
  // Predict sensor-plane velocity from IMU-origin body velocity plus angular
  // lever-arm motion, then rotate into the Kistler's two measurement axes.
  const Eigen::Vector2d h = A_ * (vb + (omega - x.bg).cross(lever_));
  const Eigen::Matrix<double, 2, 3> Hv = A_ * x.R.transpose();
  const Eigen::Matrix<double, 2, 3> Htheta = A_ * skew(vb);
  const Eigen::Matrix<double, 2, 3> Hbg = A_ * skew(lever_);
  const int n = static_cast<int>(z.use_x) + static_cast<int>(z.use_y);
  // Kistler vx and vy may be separate events at the same timestamp so the
  // velocity arbiter can keep lateral data while selecting Wheel for vx.
  LinearizedObservation o;
  o.source = "KISTLER";
  o.H = Eigen::MatrixXd::Zero(n, 15);
  o.residual = Eigen::VectorXd::Zero(n);
  for (int i = 0; i < n; ++i) {
    const int axis = z.use_x ? i : 1;
    o.residual[i] = z.xy[axis] - h[axis];
    o.H.block<1, 3>(i, 3) = Hv.row(axis);
    o.H.block<1, 3>(i, 6) = Htheta.row(axis);
    o.H.block<1, 3>(i, 9) = Hbg.row(axis);
  }
  o.R = Eigen::MatrixXd::Zero(n, n);
  for (int i = 0; i < n; ++i) {
    const int axis = z.use_x ? i : 1;
    o.R(i, i) = z.axisVariance(axis);
  }
  return o;
}

// wheel_velocity
/** @brief Steering-corrected base longitudinal Wheel speed in m/s. */
struct WheelVelocityMeasurement
{
  /// Longitudinal base_link speed, metres per second.
  double speed_m_s = 0.;
  /// Adapter-level variance, (m/s)^2, before the fixed observation floor.
  double variance = 0.01;
  /// Original EAV26 WheelSpeed Header timestamp, nanoseconds.
  int64_t stamp_ns = 0;
  /// False means no observation is available; zero speed remains a valid value.
  bool valid = false;
  /// Raw four-wheel median/max linear speed for replay-side low-speed guards.
  double raw_median_mps = std::numeric_limits<double>::quiet_NaN();
  double raw_max_mps = std::numeric_limits<double>::quiet_NaN();
  // Wall time for monitoring only. Replay never uses it in the update.
  std::chrono::steady_clock::time_point received = std::chrono::steady_clock::now();

  double observationVariance() const
  {
    return variance + 0.25; // fixed wheel model variance, (m/s)^2
  }
};

/** @brief Wheel vx observation with IMU-to-base angular-rate compensation. */
class WheelVelocityObservation
{
public:
  /** @param imu_in_base IMU origin in base_link coordinates, metres. */
  explicit WheelVelocityObservation(const Eigen::Vector3d& imu_in_base) : lever_(imu_in_base)
  {
  }

  /** @brief Build one-dimensional longitudinal body-frame velocity residual. */
  LinearizedObservation linearize(const EskfState& x,
                                  const Eigen::Vector3d& omega,
                                  const WheelVelocityMeasurement& z) const;
  /** @brief Reject invalid speed and implausible longitudinal residuals. */
  bool
  valid(const EskfState& x, const Eigen::Vector3d& omega, const WheelVelocityMeasurement& z) const;

private:
  Eigen::Vector3d lever_;
};

/**
 * @brief Build the longitudinal wheel-speed residual at the vehicle reference point.
 * @param x IMU-origin nominal state.
 * @param omega Held body angular rate in rad/s.
 * @param z Steering-corrected wheel vx in m/s and its measurement variance.
 */
inline LinearizedObservation WheelVelocityObservation::linearize(
    const EskfState& x, const Eigen::Vector3d& omega, const WheelVelocityMeasurement& z) const
{
  const Eigen::Vector3d vb = x.R.transpose() * x.v;
  // Convert IMU-origin body velocity to the base reference point before taking vx.
  LinearizedObservation o;
  o.source = "WHEEL";
  o.H = Eigen::MatrixXd::Zero(1, 15);
  o.residual = Eigen::VectorXd::Constant(1, z.speed_m_s - (vb - (omega - x.bg).cross(lever_)).x());
  o.H.block<1, 3>(0, 3) = x.R.transpose().row(0);
  o.H.block<1, 3>(0, 6) = skew(vb).row(0);
  o.H.block<1, 3>(0, 9) = -skew(lever_).row(0);
  // Retain the calibrated base wheel-observation variance in addition to adapter variance.
  o.R = Eigen::MatrixXd::Constant(1, 1, z.observationVariance());
  return o;
}

/** @brief Reject invalid, non-finite, low-speed inconsistent or physically distant samples. */
inline bool WheelVelocityObservation::valid(const EskfState& x,
                                            const Eigen::Vector3d& omega,
                                            const WheelVelocityMeasurement& z) const
{
  constexpr double kNearZeroSpeedMps = 0.2;
  constexpr double kMaximumWheelResidualMps = 5.0;
  if (!z.valid || !std::isfinite(z.speed_m_s) || !std::isfinite(z.variance) || z.variance < 0.) {
    return false;
  }
  const auto o = linearize(x, omega, z);
  const double predicted = z.speed_m_s - o.residual[0];
  return !(std::abs(z.speed_m_s) < kNearZeroSpeedMps && std::abs(predicted) > 2.) &&
         std::abs(o.residual[0]) <= kMaximumWheelResidualMps;
}

// Radar planar Doppler fitting (used both by the adapter and replay qualification).
struct RadarPoint
{
  Eigen::Vector3d ray, lever_cross_ray;
  double radial, interval; // negative Doppler and full period, m/s
  size_t radar;
  Eigen::Vector3d origin = Eigen::Vector3d::Zero(), local_ray = Eigen::Vector3d::Zero();
  int64_t stamp_ns = 0;
  float snr = NAN, rcs = NAN, confidence = NAN;
};

struct RadarMotion
{
  // Rear axle vx, vy, yaw rate from R0.
  Eigen::Vector3d motion = Eigen::Vector3d::Constant(NAN);
  int axes = 0, rank = 0, inliers = 0;
  double condition = INFINITY, rms = NAN;
  std::string reason = "INSUFFICIENT_POINTS";
};

/** R0 consistency check with held gyro fixed; used for qualification, never fused. */
struct RadarDirectionalDiagnostic
{
  Eigen::Vector2d velocity = Eigen::Vector2d::Constant(NAN);
  double condition = INFINITY;
  double inlier_fraction = 0.;
  bool ok = false;
};

// Planar Huber Doppler fit, with yaw rate estimated jointly.
inline RadarMotion fitRadarFa24R0(const std::vector<RadarPoint>& points)
{
  using namespace Eigen;
  RadarMotion out;
  auto fail = [&](const char* why) {
    out.reason = why;
    return out;
  };
  if (points.size() < 30) {
    return fail("R0_POINTS");
  }
  MatrixXd A(points.size(), 3);
  VectorXd b(points.size());
  for (size_t i = 0; i < points.size(); ++i) {
    const auto& p = points[i];
    if (!p.ray.allFinite() || !p.lever_cross_ray.allFinite() || !std::isfinite(p.radial)) {
      return fail("R0_NONFINITE");
    }
    A.row(i) << p.ray.x(), p.ray.y(), p.lever_cross_ray.z();
    b[i] = p.radial;
  }
  auto solve = [&](const VectorXd& w) -> Vector3d {
    Matrix3d M = A.transpose() * w.asDiagonal() * A;
    return M.ldlt().solve(A.transpose() * w.asDiagonal() * b);
  };
  Vector3d x = solve(VectorXd::Ones(b.size()));
  if (!x.allFinite()) {
    return fail("R0_RANK");
  }
  for (int i = 0; i < 12; ++i) {
    VectorXd e = A * x - b;
    VectorXd w = (0.05 / e.array().abs().max(1e-12)).min(1.0).matrix();
    Vector3d next = solve(w);
    if (!next.allFinite()) {
      return fail("R0_RANK");
    }
    double delta = (next - x).norm();
    x = next;
    if (delta < 1e-8) {
      break;
    }
  }
  VectorXd e = A * x - b;
  VectorXd w = (e.array().abs() <= 0.05).cast<double>();
  int n = int(w.sum());
  if (n < 30 || n < 0.6 * b.size()) {
    return fail("R0_CONSENSUS");
  }
  x = solve(w);
  Matrix3d M = A.transpose() * w.asDiagonal() * A;
  Matrix3d scale = Matrix3d::Identity();
  scale(2, 2) = 0.5;
  SelfAdjointEigenSolver<Matrix3d> eig(scale * M * scale, EigenvaluesOnly);
  if (!x.allFinite() || eig.info() != Success || eig.eigenvalues()[0] <= 0) {
    return fail("R0_RANK");
  }
  out.condition = std::sqrt(eig.eigenvalues()[2] / eig.eigenvalues()[0]);
  if (!std::isfinite(out.condition) || out.condition >= 10) {
    return fail("R0_GEOMETRY");
  }
  out.motion = x;
  out.inliers = n;
  out.rank = 3;
  out.axes = 3;
  out.rms = ((A * x - b).array().square() * w.array()).sum() > 0
                ? std::sqrt(((A * x - b).array().square() * w.array()).sum() / n)
                : 0.;
  out.reason = "R0_OK";
  return out;
}

inline RadarDirectionalDiagnostic fitRadarFa24R0Gyro(const std::vector<RadarPoint>& points,
                                                     double yaw_rate_rad_s)
{
  RadarDirectionalDiagnostic out;
  if (points.size() < 30 || !std::isfinite(yaw_rate_rad_s)) {
    return out;
  }
  auto solve = [&](const Eigen::Vector2d& prior,
                   int stage,
                   Eigen::Vector2d& x,
                   Eigen::Matrix2d& M,
                   size_t& n) -> bool {
    M.setZero();
    Eigen::Vector2d rhs = Eigen::Vector2d::Zero();
    n = 0;
    for (const auto& q : points) {
      const Eigen::Vector2d a = q.ray.head<2>();
      const double b = q.radial - q.lever_cross_ray.z() * yaw_rate_rad_s;
      if (!a.allFinite() || !std::isfinite(b)) {
        return false;
      }
      double w = 1.;
      if (stage) {
        const double d = std::abs(a.dot(prior) - b);
        w = stage == 2 ? (d <= .05 ? 1. : 0.) : std::min(1., .05 / std::max(1e-12, d));
      }
      if (w > 0) {
        M.noalias() += w * a * a.transpose();
        rhs.noalias() += w * a * b;
        ++n;
      }
    }
    if (n < 30) {
      return false;
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> e(M, Eigen::EigenvaluesOnly);
    if (e.info() != Eigen::Success || e.eigenvalues()[0] <= 1e-12 || !e.eigenvalues().allFinite()) {
      return false;
    }
    x = M.ldlt().solve(rhs);
    return x.allFinite();
  };
  Eigen::Vector2d x = Eigen::Vector2d::Zero(), next;
  Eigen::Matrix2d M;
  size_t n = 0;
  if (!solve(x, 0, next, M, n)) {
    return out;
  }
  x = next;
  for (int j = 0; j < 12; ++j) {
    if (!solve(x, 1, next, M, n)) {
      return out;
    }
    const double delta = (next - x).norm();
    x = next;
    if (delta < 1e-8) {
      break;
    }
  }
  if (!solve(x, 2, next, M, n) || n < .6 * points.size()) {
    return out;
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> e(M, Eigen::EigenvaluesOnly);
  if (e.info() != Eigen::Success || e.eigenvalues()[0] <= 1e-12) {
    return out;
  }
  out.velocity = next;
  out.condition = std::sqrt(e.eigenvalues()[1] / e.eigenvalues()[0]);
  out.inlier_fraction = double(n) / points.size();
  out.ok = std::isfinite(out.condition) && out.condition < 10.;
  return out;
}

// radar_velocity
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

  bool hasReplayEvidence() const
  {
    return invalid_fit || planar_evidence_valid;
  }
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
    if (reason) {
      *reason = why;
    }
    return false;
  };
  if (ready_scans < 1 || ready_scans > 20) {
    return fail("invalid handoff scan window");
  }
  if (!(std::isfinite(strong_variance) && strong_variance > 0. &&
        std::isfinite(conservative_variance) && conservative_variance >= strong_variance)) {
    return fail("invalid handoff variance floor");
  }
  if (!(std::isfinite(direction_budget_mps) && direction_budget_mps > 0.)) {
    return fail("invalid directional budget");
  }
  if (!(continuity_ns >= 1000000LL && wheel_freshness_ns >= 1000000LL)) {
    return fail("invalid continuity/freshness window");
  }
  return true;
}

} // namespace eskf_localizer
