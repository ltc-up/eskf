#include "lidar_ndt/ndt_registration.h"

#include "pclomp/ndt_omp.h"

#ifdef USE_CUDA_NDT
#include "ndt_gpu_matcher/ndt_gpu_matcher.hpp"
#endif

#include <cmath>
#include <stdexcept>
#include <utility>

namespace a2rl_lidar_ndt
{
namespace
{
#ifdef USE_CUDA_NDT
bool covarianceFiniteAndSymmetric(const Matrix6d & covariance)
{
  return covariance.allFinite() &&
         covariance.isApprox(covariance.transpose(), 1.0e-10);
}

ndt_gpu::NeighborMode toMatcherNeighborMode(NdtNeighborMode mode)
{
  switch (mode) {
    case NdtNeighborMode::DIRECT27:
      return ndt_gpu::NeighborMode::DIRECT27;
    case NdtNeighborMode::RADIUS:
      return ndt_gpu::NeighborMode::RADIUS;
    case NdtNeighborMode::DIRECT7:
    default:
      return ndt_gpu::NeighborMode::DIRECT7;
  }
}

ndt_gpu::NdtGpuConfig toMatcherConfig(const CudaNdtConfig & config)
{
  ndt_gpu::NdtGpuConfig result;
  result.resolution = static_cast<float>(config.resolution);
  result.step_size = config.step_size;
  result.transformation_epsilon = config.transformation_epsilon;
  result.max_iterations = config.max_iterations;
  result.neighbor_mode = toMatcherNeighborMode(config.neighbor_mode);
  result.neighbor_radius = static_cast<float>(config.neighbor_radius);
  result.use_line_search = config.use_line_search;
  if (config.line_search_mode == "gll") {
    result.line_search_mode = ndt_gpu::LineSearchMode::GLL;
  } else if (config.line_search_mode == "zhang_hager") {
    result.line_search_mode = ndt_gpu::LineSearchMode::ZHANG_HAGER;
  } else {
    result.line_search_mode = ndt_gpu::LineSearchMode::MORE_THUENTE;
  }
  result.gll_window_size = config.gll_window_size;
  result.zh_eta = config.zh_eta;
  result.mahalanobis_gate_enabled = config.mahalanobis_gate_enabled;
  result.mahalanobis_threshold_sq = static_cast<float>(config.mahalanobis_threshold_sq);
  result.relative_objective_epsilon = config.relative_objective_epsilon;
  result.covariance_scale = config.covariance_scale;
  result.enable_pcl_fit_score = config.enable_pcl_fit_score;
  result.pcl_fit_max_shell = config.pcl_fit_max_shell;
  return result;
}

ndt_gpu::PointCloud convertCloud(const RegistrationPointCloud & cloud)
{
  ndt_gpu::PointCloud result;
  result.reserve(cloud.size());
  for (const auto & point : cloud.points) {
    result.push_back({point.x, point.y, point.z});
  }
  return result;
}

ndt_gpu::ActiveRegion convertRegion(const RegistrationActiveRegion & region)
{
  ndt_gpu::ActiveRegion output;
  output.shape = region.shape == RegistrationRegionShape::CYLINDER ?
    ndt_gpu::ActiveRegionShape::CYLINDER : ndt_gpu::ActiveRegionShape::BOX;
  output.center_x = region.center.x();
  output.center_y = region.center.y();
  output.center_z = region.center.z();
  output.min_x = region.minimum.x();
  output.min_y = region.minimum.y();
  output.min_z = region.minimum.z();
  output.max_x = region.maximum.x();
  output.max_y = region.maximum.y();
  output.max_z = region.maximum.z();
  output.radius = region.radius;
  output.generation = region.generation;
  output.enabled = region.enabled;
  return output;
}
#endif
}  // namespace

class NdtRegistration::Impl
{
public:
  explicit Impl(const NdtOmpConfig & config)
  : backend_(NdtBackend::NDT_OMP)
  {
    cpu_matcher_.setNumThreads(config.num_threads);
    cpu_matcher_.setNeighborhoodSearchMethod(pclomp::DIRECT7);
    cpu_matcher_.setResolution(config.resolution);
    cpu_matcher_.setTransformationEpsilon(config.transformation_epsilon);
    cpu_matcher_.setMaximumIterations(config.max_iterations);
    cpu_matcher_.setStepSize(config.step_size);
  }

  explicit Impl(const CudaNdtConfig & config)
  : backend_(NdtBackend::CUDA_NDT)
#ifdef USE_CUDA_NDT
  , cuda_matcher_(std::make_unique<ndt_gpu::NdtGpuMatcher>(toMatcherConfig(config)))
  , config_enable_pcl_fit_score_(config.enable_pcl_fit_score)
#endif
  {
#ifndef USE_CUDA_NDT
    (void)config;
    throw std::runtime_error("CUDA NDT backend is not available in this build");
#endif
  }

  NdtBackend backend() const {return backend_;}

  bool initializeGlobalTarget(
    const RegistrationPointCloudConstPtr & target, std::uint64_t version)
  {
    if (backend_ == NdtBackend::NDT_OMP) {
      return true;
    }
#ifdef USE_CUDA_NDT
    if (!target || target->empty()) {
      throw std::invalid_argument("CUDA NDT global target is empty");
    }
    cuda_matcher_->setGlobalTarget(convertCloud(*target), version);
    global_target_initialized_ = true;
    return true;
#else
    (void)target;
    (void)version;
    return false;
#endif
  }

  RegistrationResult align(const RegistrationInput & input)
  {
    if (backend_ == NdtBackend::NDT_OMP) {
      return alignCpu(input);
    }
#ifdef USE_CUDA_NDT
    return alignCuda(input);
#else
    (void)input;
    return RegistrationResult{};
#endif
  }

  void updateConvergenceCriteria(double epsilon, int max_iterations)
  {
    if (backend_ == NdtBackend::NDT_OMP) {
      cpu_matcher_.setTransformationEpsilon(epsilon);
      cpu_matcher_.setMaximumIterations(max_iterations);
      return;
    }
#ifdef USE_CUDA_NDT
    cuda_matcher_->updateConvergenceCriteria(epsilon, max_iterations);
#endif
  }

private:
  using CpuMatcher =
    pclomp::NormalDistributionsTransform<LidarPointType, LidarPointType>;

  RegistrationResult alignCpu(const RegistrationInput & input)
  {
    RegistrationResult result;
    result.backend_name = "cpu_ndt_omp";
    result.source_points = input.source ? input.source->size() : 0;
    if (!input.source || input.source->empty() || !input.target || input.target->empty()) {
      return result;
    }
    cpu_matcher_.setInputSource(input.source);
    const bool target_changed = !cpu_target_initialized_ ||
      input.map_version != cpu_target_version_ || input.target.get() != cpu_target_ptr_;
    if (target_changed) {
      // A throwing target initialization may leave the matcher partially updated.
      cpu_target_initialized_ = false;
      cpu_matcher_.setInputTarget(input.target);
      cpu_target_version_ = input.map_version;
      cpu_target_ptr_ = input.target.get();
      cpu_target_initialized_ = true;
    }
    cpu_matcher_.align(aligned_cloud_, input.initial_guess);
    result.converged = cpu_matcher_.hasConverged();
    result.success = result.converged;
    result.exit_reason = result.converged ? "OPTIMIZER_CONVERGED" : "NOT_CONVERGED";
    if (result.converged) {
      result.fitness_score = cpu_matcher_.getFitnessScore();
      result.match_score = result.fitness_score;
      result.reliable = true;
      result.transformation_probability = cpu_matcher_.getTransformationProbability();
      result.iterations = cpu_matcher_.getFinalNumIteration();
      result.final_transform = cpu_matcher_.getFinalTransformation().template cast<float>();
    }
    return result;
  }

#ifdef USE_CUDA_NDT
  RegistrationResult alignCuda(const RegistrationInput & input)
  {
    RegistrationResult output;
    output.backend_name = "cuda_ndt";
    output.source_points = input.source ? input.source->size() : 0;
    output.exit_reason = "TARGET_NOT_READY";
    if (!input.source || input.source->empty()) {
      output.exit_reason = "EMPTY_SOURCE";
      return output;
    }
    try {
      if (!global_target_initialized_) {
        throw std::runtime_error("CUDA NDT global target is not initialized");
      }
      cuda_matcher_->setActiveRegion(convertRegion(input.active_region));
    } catch (const std::exception & error) {
      output.backend_error = error.what();
      return output;
    }
    const auto result = cuda_matcher_->align(
      convertCloud(*input.source), input.initial_guess, input.frame_id);
    output.converged = result.converged;
    output.candidate_valid = result.candidate_valid;
    output.elapsed_ms = result.elapsed_ms;
    output.stable_iteration_count = result.stable_iteration_count;
    output.oscillation_detected = result.oscillation_detected;
    output.stagnation_detected = result.stagnation_detected;
    output.time_budget_exceeded = result.time_budget_exceeded;
    output.exit_reason = ndt_gpu::toString(result.exit_reason);
    output.final_transform = result.final_transform;
    output.match_score = result.match_score;
    output.pcl_fit_enabled = config_enable_pcl_fit_score_;
    output.pcl_fit_score = result.pcl_fit_score;
    // CUDA's normalized match_score is not PCL fitness. Keep both metrics separate.
    if (output.pcl_fit_enabled && std::isfinite(output.pcl_fit_score)) {
      output.fitness_score = output.pcl_fit_score;
    }
    output.pcl_fit_score_complete = result.pcl_fit_score_complete;
    output.pcl_fit_ms = result.pcl_fit_ms;
    output.pcl_fit_neighbor_found_count = result.pcl_fit_neighbor_found_count;
    output.pcl_fit_miss_count = result.pcl_fit_miss_count;
    output.pcl_fit_max_shell_hit_count = result.pcl_fit_max_shell_hit_count;
    const auto & map_stats = cuda_matcher_->globalMapStatistics();
    output.raw_fit_points = map_stats.raw_fit_points;
    output.raw_fit_voxels = map_stats.raw_fit_voxels;
    output.raw_fit_hash_capacity = map_stats.raw_fit_hash_capacity;
    output.raw_fit_persistent_bytes = map_stats.raw_fit_persistent_bytes;
    output.covariance = result.covariance;
    output.final_score_hessian = result.final_score_hessian;
    output.final_score_hessian_valid = result.final_score_hessian_valid;
    output.reliable =
      result.reliable && result.converged && result.final_transform.allFinite() &&
      std::isfinite(output.match_score) && output.match_score >= 0.0 &&
      output.match_score <= 1.0 && covarianceFiniteAndSymmetric(output.covariance);
    // Backend success is intentionally independent of the diagnostic reliability
    // bit. The node-level measurement gate owns pose/covariance acceptance.
    output.success = result.converged;
    output.iterations = result.iterations;
    output.correspondences = result.valid_neighbor_count;
    output.optimizer_valid_pairs = result.optimizer_valid_pairs;
    output.optimizer_candidate_pairs = result.optimizer_candidate_pairs;
    output.final_step_norm = result.final_step_norm;
    output.final_relative_objective_change = result.final_relative_objective_change;
    if (!result.error.empty()) {output.backend_error = result.error;}
    return output;
  }
#endif

  NdtBackend backend_;
  CpuMatcher cpu_matcher_;
  bool cpu_target_initialized_ = false;
  std::uint64_t cpu_target_version_ = 0;
  // Identity token only; cpu_matcher_ owns the target shared_ptr.
  const RegistrationPointCloud * cpu_target_ptr_ = nullptr;
  RegistrationPointCloud aligned_cloud_;
#ifdef USE_CUDA_NDT
  std::unique_ptr<ndt_gpu::NdtGpuMatcher> cuda_matcher_;
  bool global_target_initialized_ = false;
  bool config_enable_pcl_fit_score_ = false;
#endif
};

NdtRegistration::NdtRegistration(const NdtOmpConfig & config)
: impl_(std::make_unique<Impl>(config)) {}

NdtRegistration::NdtRegistration(const CudaNdtConfig & config)
: impl_(std::make_unique<Impl>(config)) {}

NdtRegistration::~NdtRegistration() = default;
NdtRegistration::NdtRegistration(NdtRegistration &&) noexcept = default;
NdtRegistration & NdtRegistration::operator=(NdtRegistration &&) noexcept = default;

NdtBackend NdtRegistration::backend() const {return impl_->backend();}

bool NdtRegistration::initializeGlobalTarget(
  const RegistrationPointCloudConstPtr & target, std::uint64_t version)
{
  return impl_->initializeGlobalTarget(target, version);
}

RegistrationResult NdtRegistration::align(const RegistrationInput & input)
{
  return impl_->align(input);
}

void NdtRegistration::updateConvergenceCriteria(double epsilon, int max_iterations)
{
  impl_->updateConvergenceCriteria(epsilon, max_iterations);
}

}  // namespace a2rl_lidar_ndt
