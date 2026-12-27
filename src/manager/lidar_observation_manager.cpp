#include "eskf_localizer/manager/lidar_observation_manager.hpp"
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace eskf_localizer {
namespace {
constexpr double gates[] = {0., 10.827566, 13.815511, 16.266236, 18.466827, 20.515006, 22.457744};

bool positive(double x)
{
  return std::isfinite(x) && x > 0.;
}
} // namespace

Eigen::MatrixXd LidarObservationManager::Config::reducedProjection() const
{
  if (pose_observation == PoseObservation::XyzYaw) {
    return LidarPoseObservation::xyzYawProjection();
  }
  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(5, 6);
  A.topLeftCorner<3, 3>().setIdentity();
  A(3, pose_observation == PoseObservation::XyzRollYaw ? 3 : 4) = 1.;
  A(4, 5) = 1.;
  return A;
}

void LidarObservationManager::Config::selectChart(LidarPoseMeasurement& z) const
{
  z.horizontal_yaw_only = pose_observation == PoseObservation::XyzYaw;
  z.euler_zyx = reduced() && !z.horizontal_yaw_only;
}

void LidarObservationManager::Config::validate() const
{
  const bool reduced_pose = reduced();
  const bool valid_pose_observation =
      pose_observation == PoseObservation::XyzRpy || pose_observation == PoseObservation::XyzYaw ||
      pose_observation == PoseObservation::XyzPitchYaw ||
      pose_observation == PoseObservation::XyzRollYaw;
  if (!valid_pose_observation ||
      (reduced_pose && (mode != Mode::LegacyFixed || position_in_body || enable_subspace ||
                   enable_direction_weights || bounded_xy_inflation || monitor.enable)) ||
      !position_variance.allFinite() || !attitude_variance.allFinite() ||
      (position_variance.array() <= 0.).any() || (attitude_variance.array() <= 0.).any() ||
      !positive(position_floor) || !positive(position_ceiling) ||
      position_floor > position_ceiling || !positive(attitude_floor) ||
      !positive(attitude_ceiling) || attitude_floor > attitude_ceiling ||
      !positive(degraded_scale) || !positive(maximum_scale) || degraded_scale < 1. ||
      maximum_scale < degraded_scale || !positive(recovery_scale) || recovery_scale < 1. ||
      recovery_scale > maximum_scale || interruption_ns <= 0 || rejected_good_request == 0 ||
      !positive(soft_nis_threshold) || soft_nis_threshold > gates[6] ||
      !positive(maximum_xy_variance) ||
      (bounded_xy_inflation &&
       (!fixed_reference_gate || mode != Mode::CalibratedFixed || enable_subspace ||
        enable_direction_weights || position_in_body || recovery_scale != 1. ||
        maximum_xy_variance + 1e-12 < std::max(position_variance.x(), position_variance.y()))) ||
      !positive(fitness_good_max) || !positive(fitness_suspect_min) ||
      fitness_good_max >= fitness_suspect_min ||
      (!fitness_backend.empty() && fitness_backend != "cpu_ndt_omp" &&
       fitness_backend != "ndt_omp" && fitness_backend != "cuda_ndt_pcl_fit" &&
       fitness_backend != "gicp_mse") ||
      !(monitor.release_ratio > 0. && monitor.release_ratio < 1.) || monitor.release_frames == 0 ||
      monitor.max_isolation_frames == 0 || !positive(monitor.action_scale) ||
      monitor.action_scale < 1. ||
      (std::any_of(
          monitor.normal_scale.begin(),
          monitor.normal_scale.end(),
          [](double s) { return !positive(s); })) ||
      (std::any_of(
          monitor.delta_threshold.begin(),
          monitor.delta_threshold.end(),
          [](double s) { return !positive(s); })) ||
      (std::any_of(
          monitor.level_threshold.begin(),
          monitor.level_threshold.end(),
          [](double s) { return !positive(s); }))) {
    throw std::invalid_argument("invalid lidar observation configuration");
  }
}

LidarObservationManager::LidarObservationManager() : LidarObservationManager(Config{})
{
}

LidarObservationManager::LidarObservationManager(const Config& c) : config_(c)
{
  c.validate();
}

const char* LidarObservationManager::name(Quality q)
{
  switch (q) {
  case Quality::Good:
    return "GOOD";
  case Quality::Degraded:
    return "DEGRADED";
  case Quality::Suspect:
    return "SUSPECT";
  case Quality::Invalid:
    return "INVALID";
  }
  return "INVALID";
}

const char* LidarObservationManager::name(Phase p)
{
  switch (p) {
  case Phase::Tracking:
    return "TRACKING";
  case Phase::Degraded:
    return "DEGRADED";
  case Phase::Interrupted:
    return "INTERRUPTED";
  case Phase::PendingRecovery:
    return "PENDING_RECOVERY";
  case Phase::Confirming:
    return "CONFIRMING";
  }
  return "INTERRUPTED";
}

double LidarObservationManager::nisGate(int dimension)
{
  if (dimension < 0 || dimension > 6) {
    throw std::invalid_argument("invalid lidar observation dimension");
  }
  return gates[dimension];
}

LidarObservationManager::Phase LidarObservationManager::phaseAt(const State& s, int64_t t) const
{
  return s.last_stamp_ns <= 0 || t - s.last_stamp_ns > config_.interruption_ns ? Phase::Interrupted
                                                                               : s.phase;
}

LidarObservationManager::Decision
LidarObservationManager::evaluate(const EskfState& x, const LidarPoseMeasurement& z) const
{
  Decision d;
  d.base_R.setZero();
  d.base_R.diagonal().head<3>() =
      config_.position_variance.cwiseMax(config_.position_floor).cwiseMin(config_.position_ceiling);
  d.base_R.diagonal().tail<3>() =
      config_.attitude_variance.cwiseMax(config_.attitude_floor).cwiseMin(config_.attitude_ceiling);
  if (config_.position_in_body) {
    d.base_R.topLeftCorner<3, 3>() = x.R * d.base_R.topLeftCorner<3, 3>().eval() * x.R.transpose();
  }
  d.R = d.base_R;
  d.usable = true;
  d.quality = Quality::Good;
  d.reason = "CALIBRATED_FIXED";
  if (config_.mode == Mode::LegacyFixed) {
    d.base_R.setZero();
    d.base_R.diagonal().head<3>().setConstant(0.25);
    d.base_R.diagonal().tail<3>().setConstant(std::pow(M_PI / 180., 2));
    d.R = d.base_R;
    if (config_.reduced()) {
      d.projection = config_.reducedProjection();
      auto effective = z;
      config_.selectChart(effective);
      if (effective.euler_zyx) {
        d.base_R = d.R = LidarPoseObservation(Eigen::Vector3d::Zero()).linearize(x, effective).R;
      }
    }
    d.reason = "LEGACY_FIXED";
    return d;
  }
  const bool rotation_valid =
      z.R_base.allFinite() &&
      (z.R_base.transpose() * z.R_base - Eigen::Matrix3d::Identity()).norm() < 1e-6 &&
      std::abs(z.R_base.determinant() - 1.) < 1e-6;
  const auto invalid_scalar = [](const std::optional<double>& v) {
    return v && !std::isfinite(*v);
  };
  if (z.stamp_ns <= 0 || z.frame_id != "map" || !z.p_base.allFinite() || !rotation_valid ||
      (z.matcher_valid && !*z.matcher_valid) || (z.converged && !*z.converged) ||
      invalid_scalar(z.fitness) || (z.fitness && *z.fitness < 0.) ||
      invalid_scalar(z.match_score) || invalid_scalar(z.inlier_ratio) ||
      (z.inlier_ratio && (*z.inlier_ratio < 0. || *z.inlier_ratio > 1.)) ||
      invalid_scalar(z.coverage) || (z.coverage && (*z.coverage < 0. || *z.coverage > 1.))) {
    d.quality = Quality::Invalid;
    d.reason = "INVALID_MATCH_OR_METADATA";
    d.usable = false;
    return d;
  }
  { // Quality classification is independent of the fixed/adaptive R selection.
    d.quality = Quality::Degraded;
    d.reason = "QUALITY_UNAVAILABLE";
    if (!config_.fitness_backend.empty() && z.backend == config_.fitness_backend && z.fitness &&
        z.matcher_valid && *z.matcher_valid && z.converged && *z.converged) {
      if (*z.fitness >= config_.fitness_suspect_min) {
        d.quality = Quality::Suspect;
        d.reason = "BACKEND_FITNESS_SUSPECT";
        d.usable = false;
      } else if (*z.fitness <= config_.fitness_good_max) {
        d.quality = Quality::Good;
        d.reason = "BACKEND_FITNESS_GOOD";
      } else {
        d.reason = "BACKEND_FITNESS_DEGRADED";
      }
    }
    if (config_.mode == Mode::QualityAdaptive && d.quality == Quality::Degraded) {
      d.R *= config_.degraded_scale;
    }
  }
  if (config_.enable_direction_weights && z.direction_inflation) {
    const auto& v = *z.direction_inflation;
    if (!v.allFinite() || (v.array() < 1.).any() || (v.array() > config_.maximum_scale).any()) {
      d.usable = false;
      d.quality = Quality::Invalid;
      d.reason = "INVALID_DIRECTION_WEIGHTS";
      return d;
    }
    if (v.maxCoeff() > 1. && d.quality == Quality::Good) {
      d.quality = Quality::Degraded;
      d.reason = "GEOMETRY_DIRECTION_WEIGHTS";
    }
    // Add nonnegative variance on declared residual axes. D*R*D would not
    // guarantee R_new >= R_base for a rotated anisotropic covariance.
    d.R.diagonal() += (v.array() - 1.).matrix().cwiseProduct(d.base_R.diagonal());
  }
  // Bound covariance in the physical position/attitude blocks. No cross-unit eigenvalues.
  // Configured directional and quality factors share one total inflation budget.
  const Eigen::LLT<Eigen::Matrix<double, 6, 6>> base_llt(d.base_R);
  Eigen::Matrix<double, 6, 6> relative = base_llt.matrixL().solve(d.R);
  relative = base_llt.matrixL().solve(relative.transpose().eval()).transpose().eval();
  const double relative_max = relative.cwiseAbs().rowwise().sum().maxCoeff();
  if (relative_max > config_.maximum_scale) {
    d.R = d.base_R + (d.R - d.base_R) * ((config_.maximum_scale - 1.) / (relative_max - 1.));
  }
  // Scalar block ceilings are valid also when body axes rotate in map.
  for (int block = 0; block < 2; ++block) {
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(d.R.block<3, 3>(3 * block, 3 * block));
    const double lo = block == 0 ? config_.position_floor : config_.attitude_floor;
    const double hi = block == 0 ? config_.position_ceiling : config_.attitude_ceiling;
    d.R.block<3, 3>(3 * block, 3 * block) =
        eig.eigenvectors() * eig.eigenvalues().cwiseMax(lo).cwiseMin(hi).asDiagonal() *
        eig.eigenvectors().transpose();
  }
  if (config_.enable_subspace && z.reliable_projection) {
    const auto& A = *z.reliable_projection;
    if (A.rows() < 1 || A.rows() > 6 || A.cols() != 6 || !A.allFinite() ||
        !(A * A.transpose()).isApprox(Eigen::MatrixXd::Identity(A.rows(), A.rows()), 1e-8)) {
      d.usable = false;
      d.quality = Quality::Invalid;
      d.reason = "INVALID_SUBSPACE";
    } else {
      d.projection = A;
    }
  }
  return d;
}

UpdateResult LidarObservationManager::update(Estimate& estimate,
                                             const LidarPoseMeasurement& z,
                                             const LidarPoseObservation& model,
                                             State& s) const
{
  auto d = evaluate(estimate.x, z);
  const bool legacy_reduced =
      config_.mode == Mode::LegacyFixed && config_.reduced();
  LidarPoseMeasurement effective = z;
  if (config_.reduced()) {
    config_.selectChart(effective);
  }
  UpdateResult out;
  out.nis = out.raw_nis = out.raw_model_nis = std::numeric_limits<double>::quiet_NaN();
  {
    // Full 6D base-R NIS before monitor action or bounded inflation.
    auto base_full = model.linearize(estimate.x, effective);
    base_full.R = d.base_R;
    const Eigen::MatrixXd S = base_full.H * estimate.P * base_full.H.transpose() + base_full.R;
    Eigen::LDLT<Eigen::MatrixXd> ldlt(S);
    out.base_nis = (ldlt.info() == Eigen::Success && (ldlt.vectorD().array() > 0.).all())
                       ? base_full.residual.dot(ldlt.solve(base_full.residual))
                       : std::numeric_limits<double>::infinity();
  }
  const auto previous = phaseAt(s, z.stamp_ns);
  if (previous == Phase::Interrupted) {
    s.awaiting_good_recovery = true;
    s.confirmations = 0;
    s.rejected_good = 0;
  }
  const bool recovering = s.awaiting_good_recovery;
  s.last_stamp_ns = z.stamp_ns;
  if (d.quality != Quality::Good) {
    s.rejected_good = 0;
  }
  auto full = model.linearize(estimate.x, effective);
  full.R = d.R;
  full.nis_limit = gates[6];
  full.capture_update_matrices = config_.capture_update_matrices;
  bool monitor_isolate = false;
  auto finish = [&]() {
    out.quality = legacy_reduced ? "UNASSESSED_LEGACY" : name(d.quality);
    out.quality_reason = legacy_reduced ? "LEGACY_FIXED" : d.reason;
    out.fusion_state = legacy_reduced ? "LEGACY" : name(s.phase);
    out.recovery_requested = s.recovery_requested;
    out.raw_innovation = legacy_reduced
                             ? Eigen::VectorXd(d.projection * full.residual)
                             : full.residual;
    out.base_measurement_covariance = d.base_R;
    if (z.input_covariance) {
      out.input_measurement_covariance = *z.input_covariance;
    }
    out.reliable_projection = d.projection;
    if (out.measurement_covariance.size() == 0 && d.usable) {
      out.measurement_covariance = d.projection * d.R * d.projection.transpose();
    }
    out.observation_dimension = d.usable ? static_cast<int>(d.projection.rows()) : 0;
    return out;
  };
  if (!d.usable) {
    s.phase = Phase::PendingRecovery;
    s.confirmations = 0;
    s.awaiting_good_recovery = true;
    s.recovery_requested = d.quality == Quality::Suspect || s.recovery_requested;
    out.reason = d.reason;
    return finish();
  }
  // Per-channel whitened-innovation consistency test. A frame is anomalous
  // when the innovation level |z| exceeds level_threshold, or when the frame
  // increment |z_k - z_{k-1}| exceeds delta_threshold. Increments suppress the
  // condition-dependent innovation means that made a CUSUM unusable here;
  // levels hold a latch while a sustained bias keeps the innovation large.
  // Gap boundaries and the frames right after them are untested.
  if (config_.monitor.enable) {
    const auto& mc = config_.monitor;
    if (s.monitor_stamp_ns > 0 && z.stamp_ns - s.monitor_stamp_ns > config_.interruption_ns) {
      s.monitor_has_last = false;
      s.monitor_faulted = false;
      s.monitor_settle = s.monitor_release = s.monitor_isolated = 0;
    }
    s.monitor_stamp_ns = z.stamp_ns;
    if (full.residual.size() == 6 && full.H.rows() == 6) {
      Eigen::Matrix<double, 6, 6> S = full.H * estimate.P * full.H.transpose() + full.R;
      Eigen::Matrix<double, 6, 6> B = Eigen::Matrix<double, 6, 6>::Identity();
      B.topLeftCorner<3, 3>() = estimate.x.R.transpose();
      const Eigen::Matrix<double, 6, 6> Sb = B * S * B.transpose();
      Eigen::LLT<Eigen::Matrix<double, 6, 6>> llt(Sb);
      if (llt.info() == Eigen::Success) {
        const Eigen::Matrix<double, 6, 1> nu = llt.matrixL().solve(B * full.residual);
        std::array<double, 6> zc{};
        double stat = 0.;
        for (int i = 0; i < 6; ++i) {
          zc[i] = nu[i] / mc.normal_scale[i];
          stat = std::max(stat, std::abs(zc[i]) / mc.level_threshold[i]);
        }
        // The first frame after start/gap and the settling frames are untested:
        // a legitimate post-outage correction must never be isolated.
        const bool tested = s.monitor_has_last && s.monitor_settle == 0;
        if (tested) {
          bool trigger = stat > 1.;
          for (int i = 0; i < 6; ++i) {
            const double step = std::abs(zc[i] - s.monitor_last[i]);
            stat = std::max(stat, step / mc.delta_threshold[i]);
            trigger = trigger || step > mc.delta_threshold[i];
          }
          if (!s.monitor_faulted && trigger) {
            s.monitor_faulted = true;
            s.monitor_isolated = 0;
            s.monitor_release = 0;
          }
          if (s.monitor_faulted) {
            ++s.monitor_isolated;
            if (stat < mc.release_ratio) {
              ++s.monitor_release;
            } else {
              s.monitor_release = 0;
            }
            if (s.monitor_release >= mc.release_frames ||
                s.monitor_isolated >= mc.max_isolation_frames) {
              s.monitor_faulted = false;
              s.monitor_release = s.monitor_isolated = 0;
            }
          }
        } else if (!s.monitor_has_last) {
          s.monitor_settle = mc.settle_frames;
        } else {
          --s.monitor_settle;
        }
        s.monitor_last = zc;
        s.monitor_has_last = true;
        out.monitor_statistic = stat;
      }
    }
    out.monitor_faulted = s.monitor_faulted;
    if (s.monitor_faulted) {
      d.quality = Quality::Degraded;
      d.reason += "_INNOVATION_FAULT";
      if (mc.isolate) {
        monitor_isolate = true;
      } else {
        d.R *= mc.action_scale;
        full.R = d.R;
      }
    }
  }
  if (monitor_isolate) {
    s.phase = Phase::Degraded;
    out.reason = "INNOVATION_MONITOR_ISOLATION";
    out.raw_innovation = full.residual;
    out.measurement_covariance = d.projection * d.R * d.projection.transpose();
    out.nis = std::numeric_limits<double>::quiet_NaN();
    finish();
    out.observation_dimension = 0;
    out.quality = name(Quality::Degraded);
    out.quality_reason = d.reason;
    out.fusion_state = name(Phase::Degraded);
    return out;
  }
  if (config_.fixed_reference_gate) {
    auto reference = full;
    reference.R.setZero();
    reference.R.diagonal().head<3>().setConstant(.25);
    reference.R.diagonal().tail<3>().setConstant(std::pow(M_PI / 180., 2));
    if (effective.euler_zyx) {
      reference.R = d.base_R;
    }
    const Eigen::VectorXd rr = d.projection * reference.residual;
    const Eigen::MatrixXd Hr = d.projection * reference.H,
                          Rr = d.projection * reference.R * d.projection.transpose();
    const Eigen::MatrixXd S = Hr * estimate.P * Hr.transpose() + Rr;
    out.raw_nis = rr.dot(S.ldlt().solve(rr));
    out.gate_measurement_covariance = Rr;
    auto full_z = effective;
    full_z.horizontal_yaw_only = full_z.euler_zyx = false;
    const auto full_reference = model.linearize(estimate.x, full_z);
    auto fullS = full_reference.H * estimate.P * full_reference.H.transpose() + full_reference.R;
    out.full_reference_nis =
        full_reference.residual.dot(fullS.ldlt().solve(full_reference.residual));
    if (!std::isfinite(out.raw_nis) || out.raw_nis > gates[d.projection.rows()]) {
      out.reason = "REFERENCE_GATE";
    }
  }
  auto full_z = effective;
  full_z.horizontal_yaw_only = full_z.euler_zyx = false;
  out.full_physical_gate_pass = model.physicalGate(estimate.x, full_z);
  if (!model.physicalGate(estimate.x, effective, d.projection)) {
    out.reason = "PHYSICAL_GATE";
  }
  if (!out.reason.empty()) {
    s.phase = Phase::PendingRecovery;
    s.confirmations = 0;
    s.awaiting_good_recovery = true;
    if (d.quality == Quality::Good && ++s.rejected_good >= config_.rejected_good_request) {
      s.recovery_requested = true;
    }
    // Report standard NIS under actual update model even on reference rejection.
    auto projected = full;
    projected.residual = d.projection * full.residual;
    projected.H = d.projection * full.H;
    projected.R = d.projection * full.R * d.projection.transpose();
    projected.nis_limit = 0.;
    Estimate probe = estimate;
    const auto stats = josephUpdate(probe, projected);
    out.nis = stats.nis;
    out.raw_model_nis = stats.nis;
    out.measurement_covariance = projected.R;
    return finish();
  }
  if (d.quality == Quality::Good && config_.recovery_confirmations > 0 && recovering) {
    if (++s.confirmations < config_.recovery_confirmations) {
      s.phase = Phase::Confirming;
      out.reason = "RECOVERY_CONFIRMING";
      return finish();
    }
  }
  if (d.quality == Quality::Good && recovering && config_.recovery_scale > 1.) {
    d.R *= config_.recovery_scale;
    for (int block = 0; block < 2; ++block) {
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(d.R.block<3, 3>(3 * block, 3 * block));
      const double ceiling = block == 0 ? config_.position_ceiling : config_.attitude_ceiling;
      d.R.block<3, 3>(3 * block, 3 * block) = eig.eigenvectors() *
                                              eig.eigenvalues().cwiseMin(ceiling).asDiagonal() *
                                              eig.eigenvectors().transpose();
    }
    full.R = d.R;
    d.reason += "_RECOVERY_WEIGHT";
  }
  auto projected = full;
  projected.residual = d.projection * full.residual;
  projected.H = d.projection * full.H;
  projected.R = d.projection * full.R * d.projection.transpose();
  projected.nis_limit = gates[d.projection.rows()];
  auto calculateNis = [&](const Eigen::MatrixXd& R) {
    const Eigen::MatrixXd S = projected.H * estimate.P * projected.H.transpose() + R;
    Eigen::LDLT<Eigen::MatrixXd> ldlt(S);
    if (ldlt.info() != Eigen::Success || (ldlt.vectorD().array() <= 0.).any()) {
      return std::numeric_limits<double>::infinity();
    }
    return projected.residual.dot(ldlt.solve(projected.residual));
  };
  out.raw_model_nis = calculateNis(projected.R);
  if (config_.bounded_xy_inflation && out.raw_model_nis > config_.soft_nis_threshold) {
    const Eigen::Matrix2d base_xy = d.R.topLeftCorner<2, 2>();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> xy_eig(base_xy);
    const double largest = xy_eig.eigenvalues().maxCoeff();
    if (!std::isfinite(largest) || largest <= 0.) {
      out.reason = "INVALID_R";
      out.nis = out.raw_model_nis;
      out.measurement_covariance = projected.R;
      return finish();
    }
    const double lambda_max = std::max(1., config_.maximum_xy_variance / largest);
    auto fullCovarianceAt = [&](double lambda) {
      Eigen::Matrix<double, 6, 6> candidate = d.R;
      candidate.topLeftCorner<2, 2>() = base_xy * lambda;
      return candidate;
    };
    auto covarianceAt = [&](double lambda) {
      const Eigen::Matrix<double, 6, 6> candidate = fullCovarianceAt(lambda);
      return Eigen::MatrixXd(d.projection * candidate * d.projection.transpose());
    };
    const Eigen::MatrixXd cap_R = covarianceAt(lambda_max);
    const double cap_nis = calculateNis(cap_R);
    if (cap_nis > projected.nis_limit || !std::isfinite(cap_nis)) {
      d.inflation_multiplier = lambda_max;
      d.robust_applied = lambda_max > 1.;
      d.R = fullCovarianceAt(lambda_max);
      projected.R = cap_R;
      out.inflation_multiplier = lambda_max;
      out.robust_applied = d.robust_applied;
      out.nis = cap_nis;
      out.measurement_covariance = projected.R;
      out.reason = "NIS_GATE";
      s.phase = Phase::PendingRecovery;
      s.confirmations = 0;
      s.awaiting_good_recovery = true;
      if (d.quality == Quality::Good && ++s.rejected_good >= config_.rejected_good_request) {
        s.recovery_requested = true;
      }
      return finish();
    }
    double lo = 1., hi = lambda_max;
    for (int i = 0; i < 32; ++i) {
      const double mid = 0.5 * (lo + hi);
      if (calculateNis(covarianceAt(mid)) <= projected.nis_limit) {
        hi = mid;
      } else {
        lo = mid;
      }
    }
    d.inflation_multiplier = hi;
    d.robust_applied = hi > 1. + 1e-10;
    d.R = fullCovarianceAt(hi);
    projected.R = covarianceAt(hi);
    projected.nis_limit =
        std::nextafter(projected.nis_limit, std::numeric_limits<double>::infinity());
  }
  out.inflation_multiplier = d.inflation_multiplier;
  out.robust_applied = d.robust_applied;
  out.measurement_covariance = projected.R;
  const double reference_nis = out.raw_nis;
  const double full_reference_nis = out.full_reference_nis;
  const bool full_physical_gate_pass = out.full_physical_gate_pass;
  const auto reference_R = out.gate_measurement_covariance;
  const double raw_model_nis = out.raw_model_nis;
  const double inflation_multiplier = out.inflation_multiplier;
  const bool robust_applied = out.robust_applied;
  const double monitor_statistic = out.monitor_statistic;
  const bool monitor_faulted = out.monitor_faulted;
  const double base_nis = out.base_nis;
  out = josephUpdate(estimate, projected);
  out.monitor_statistic = monitor_statistic;
  out.monitor_faulted = monitor_faulted;
  out.base_nis = base_nis;
  out.raw_nis = reference_nis;
  out.gate_measurement_covariance = reference_R;
  out.full_reference_nis = full_reference_nis;
  out.full_physical_gate_pass = full_physical_gate_pass;
  out.raw_model_nis = raw_model_nis;
  out.inflation_multiplier = inflation_multiplier;
  out.robust_applied = robust_applied;
  if (out.accepted) {
    s.phase = d.quality == Quality::Good ? Phase::Tracking : Phase::Degraded;
    s.rejected_good = 0;
    s.confirmations = 0;
    if (d.quality == Quality::Good) {
      s.awaiting_good_recovery = false;
    }
    // Explicit recovery requests are latched until the existing relocalize/reset contract.
  } else {
    s.phase = Phase::PendingRecovery;
    s.confirmations = 0;
    s.awaiting_good_recovery = true;
    if (d.quality == Quality::Good && ++s.rejected_good >= config_.rejected_good_request) {
      s.recovery_requested = true;
    }
  }
  return finish();
}
} // namespace eskf_localizer
