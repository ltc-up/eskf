#include "lidar_ndt/gicp_registration.h"
#include <Eigen/Geometry>
#include <chrono>
#include <cmath>
#include <mutex>
#include <stdexcept>
#include <algorithm>
#include <pcl/filters/voxel_grid.h>

#ifdef LIDAR_NDT_SMALL_GICP
#include <small_gicp/ann/kdtree_omp.hpp>
#include <small_gicp/ann/gaussian_voxelmap.hpp>
#ifdef LIDAR_NDT_SMALL_TBB
#include <small_gicp/ann/kdtree_tbb.hpp>
#include <small_gicp/util/normal_estimation_tbb.hpp>
#include <small_gicp/registration/reduction_tbb.hpp>
#include <tbb/task_arena.h>
#endif
#include <small_gicp/points/point_cloud.hpp>
#include <small_gicp/factors/gicp_factor.hpp>
#include <small_gicp/util/normal_estimation_omp.hpp>
#include <small_gicp/registration/reduction_omp.hpp>
#include <small_gicp/registration/registration.hpp>
#endif
#ifdef LIDAR_NDT_FAST_VGICP
#include <fast_gicp/gicp/fast_vgicp.hpp>
#include <fast_gicp/gicp/impl/lsq_registration_impl.hpp>
#include <fast_gicp/gicp/impl/fast_gicp_impl.hpp>
#include <fast_gicp/gicp/impl/fast_vgicp_impl.hpp>
#endif

namespace a2rl_lidar_ndt {
namespace {
using Clock = std::chrono::steady_clock;
double ms(Clock::time_point start) {
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}
void validateCloud(const RegistrationPointCloud & cloud, int knn) {
  if (cloud.size() < static_cast<std::size_t>(knn)) {
    throw std::invalid_argument("INSUFFICIENT_POINTS_FOR_KNN");
  }
  for (const auto & p : cloud) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      throw std::invalid_argument("NONFINITE_INPUT_POINT");
    }
  }
}
#ifdef LIDAR_NDT_FAST_VGICP
/// Reuse official per-align voxelmap reset, covariance, LM and correspondences.
/// Only expose preprocessing and timing; do not replace computeTransformation.
class InstrumentedFastVgicp : public fast_gicp::FastVGICP<LidarPointType, LidarPointType> {
public:
  void prepareSource(const RegistrationPointCloudConstPtr & cloud, double & tree_ms, double & cov_ms) {
    const auto start = Clock::now();
    this->setInputSource(cloud);
    tree_ms = ms(start);
    const auto cov_start = Clock::now();
    if (this->source_covs_.size() != cloud->size()) {
      if (!this->calculate_covariances(cloud, *this->search_source_, this->source_covs_)) {
        throw std::runtime_error("SOURCE_COVARIANCE_FAILED");
      }
    }
    cov_ms = ms(cov_start);
  }
  void prepareTarget(const RegistrationPointCloudConstPtr & cloud, double & tree_ms,
    double & cov_ms) {
    // map_version can change while pointer identity stays the same.
    this->clearTarget();
    const auto start = Clock::now();
    this->setInputTarget(cloud);
    tree_ms = ms(start);
    const auto cov_start = Clock::now();
    if (!this->calculate_covariances(cloud, *this->search_target_, this->target_covs_)) {
      throw std::runtime_error("TARGET_COVARIANCE_FAILED");
    }
    cov_ms = ms(cov_start);
  }
  int nativeIterations() const {return this->nr_iterations_;}
  std::size_t pairCount() const {return this->voxel_correspondences_.size();}
  double voxelBuildMs = 0;
protected:
  double linearize(const Eigen::Isometry3d & trans, Eigen::Matrix<double, 6, 6> * h,
    Eigen::Matrix<double, 6, 1> * b) override {
    if (!this->voxelmap_) {
      const auto start = Clock::now();
      // Identical to the official lazy construction in FastVGICP::linearize.
      this->voxelmap_ = std::make_unique<fast_gicp::GaussianVoxelMap<LidarPointType>>(
        this->voxel_resolution_, this->voxel_mode_);
      this->voxelmap_->create_voxelmap(*this->target_, this->target_covs_);
      voxelBuildMs += ms(start);
    }
    return fast_gicp::FastVGICP<LidarPointType, LidarPointType>::linearize(trans, h, b);
  }
};
#endif
}  // namespace

class GicpRegistration::Impl {
public:
  Impl(Backend backend, const GicpConfig & config) : backend_(backend), config_(config) {
    if (config.covariance_knn < 5 || config.num_threads < 1 || config.max_iterations < 1 ||
      !std::isfinite(config.max_correspondence_distance) || config.max_correspondence_distance <= 0 ||
      !std::isfinite(config.translation_epsilon) || config.translation_epsilon <= 0 ||
      !std::isfinite(config.rotation_epsilon) || config.rotation_epsilon <= 0 ||
      !std::isfinite(config.voxel_resolution) || config.voxel_resolution <= 0) {
      throw std::invalid_argument("Invalid GICP configuration");
    }
    if (config.parallelism != "omp" && config.parallelism != "tbb") {
      throw std::invalid_argument("parallelism must be omp or tbb");
    }
    if (!std::isfinite(config.source_voxel) || config.source_voxel < 0 ||
        !std::isfinite(config.target_voxel) || config.target_voxel < 0 ||
        config.max_source_points < static_cast<std::size_t>(config.covariance_knn) ||
        config.max_target_points < static_cast<std::size_t>(config.covariance_knn)) {
      throw std::invalid_argument("Invalid voxel or cache capacity");
    }
    if (backend == Backend::SMALL_VGICP && config.neighbor_search != "DIRECT1" &&
        config.neighbor_search != "DIRECT7" && config.neighbor_search != "DIRECT27") {
      throw std::invalid_argument("small VGICP requires DIRECT1/7/27");
    }
    if (backend != Backend::FAST_VGICP) {
#ifdef LIDAR_NDT_SMALL_TBB
      if (config.parallelism == "tbb") {arena_ = std::make_unique<tbb::task_arena>(config.num_threads);}
#else
      if (config.parallelism == "tbb") {throw std::runtime_error("TBB not enabled at build time");}
#endif
#ifndef LIDAR_NDT_SMALL_GICP
      throw std::runtime_error("small_gicp was not enabled at build time");
#endif
    } else {
#ifdef LIDAR_NDT_FAST_VGICP
      fast_.setNumThreads(config.num_threads);
      fast_.setCorrespondenceRandomness(config.covariance_knn);
      fast_.setMaximumIterations(config.max_iterations);
      fast_.setTransformationEpsilon(config.translation_epsilon);
      fast_.setRotationEpsilon(config.rotation_epsilon);
      fast_.setResolution(config.voxel_resolution);
      // This version's VGICP ignores the inherited distance gate. Do not imply it works.
      fast_.setMaxCorrespondenceDistance(config.max_correspondence_distance);
      if (config.neighbor_search == "DIRECT1") {
        fast_.setNeighborSearchMethod(fast_gicp::NeighborSearchMethod::DIRECT1);
      } else if (config.neighbor_search == "DIRECT7") {
        fast_.setNeighborSearchMethod(fast_gicp::NeighborSearchMethod::DIRECT7);
      } else if (config.neighbor_search == "DIRECT27") {
        fast_.setNeighborSearchMethod(fast_gicp::NeighborSearchMethod::DIRECT27);
      } else {throw std::invalid_argument("CPU VGICP requires DIRECT1/7/27");}
#else
      throw std::runtime_error("FastVGICP was not enabled at build time");
#endif
    }
  }

  RegistrationResult align(const RegistrationInput & input) {
    std::lock_guard<std::mutex> lock(mutex_);
#ifdef LIDAR_NDT_SMALL_TBB
    if (arena_) {return arena_->execute([&] {return alignLocked(input);});}
#endif
    return alignLocked(input);
  }

  RegistrationResult alignLocked(const RegistrationInput & input) {
    const auto start = Clock::now();
    RegistrationResult out;
    out.backend_name = backend_ == Backend::SMALL_GICP ? "small_gicp_gicp" :
      (backend_ == Backend::SMALL_VGICP ? "small_gicp_vgicp" : "fast_vgicp_cpu");
    out.final_transform = input.initial_guess;
    out.source_points = input.source ? input.source->size() : 0;
    auto & d = out.diagnostics;
    d.source_preprocess_ms = d.target_build_ms = d.source_tree_ms = d.source_covariance_ms = 0;
    d.target_tree_ms = d.target_covariance_ms = d.target_voxelmap_ms = 0;
    d.raw_score_kind = backend_ != Backend::FAST_VGICP ? "gicp_mahalanobis_sum" : "vgicp_weighted_mahalanobis_sum";
    d.correspondence_distance_applied = backend_ != Backend::FAST_VGICP;
    d.target_points = input.target ? input.target->size() : 0;
    try {
      if (!input.source || !input.target) {throw std::invalid_argument("MISSING_SOURCE_OR_TARGET");}
      const auto & seed = input.initial_guess;
      if (!seed.allFinite() || !seed.row(3).isApprox(Eigen::RowVector4f(0, 0, 0, 1), 1e-5F) ||
        !((seed.block<3,3>(0,0).transpose() * seed.block<3,3>(0,0)).isApprox(Eigen::Matrix3f::Identity(), 1e-4F)) ||
        std::abs(seed.block<3,3>(0,0).determinant() - 1.0F) > 1e-4F) {
        throw std::invalid_argument("INVALID_RIGID_SEED");
      }
      if (input.source->size() > config_.max_source_points || input.target->size() > config_.max_target_points) {
        throw std::invalid_argument("INPUT_EXCEEDS_CACHE_POINT_LIMIT");
      }
      const bool region_changed = region_.enabled != input.active_region.enabled ||
        region_.shape != input.active_region.shape || region_.generation != input.active_region.generation ||
        region_.radius != input.active_region.radius || region_.center != input.active_region.center ||
        region_.minimum != input.active_region.minimum || region_.maximum != input.active_region.maximum;
      const bool target_changed = !config_.cache_target || region_changed || !target_owner_ || target_owner_.get() != input.target.get() ||
        target_version_ != input.map_version || region_generation_ != input.active_region.generation;
      const bool source_changed = !source_owner_ || source_owner_.get() != input.source.get() ||
        source_frame_ != input.frame_id;
      d.target_cache_hit = !target_changed;
      d.source_cache_hit = !source_changed;
      if (source_changed) {validateCloud(*input.source, config_.covariance_knn);}
      if (target_changed) {validateCloud(*input.target, config_.covariance_knn);}
      // Drop identity tokens before mutation: exceptions cannot leave a false cache hit.
      if (target_changed) {target_owner_.reset();}
      if (source_changed) {source_owner_.reset();}
      if (backend_ != Backend::FAST_VGICP) {
#ifdef LIDAR_NDT_SMALL_GICP
        if (target_changed) {
          const auto t = Clock::now();
          // One active target only; release old structures before allocating the next ROI.
          target_tree_.reset(); voxelmap_.reset(); target_small_.reset();
          target_small_ = convert(input.target, config_.target_voxel);
          const auto tree = Clock::now();
          target_tree_ = buildTree(target_small_);
          d.target_tree_ms = ms(tree);
          const auto cov = Clock::now();
          estimateCovariances(*target_small_, *target_tree_);
          d.target_covariance_ms = ms(cov);
          if (backend_ == Backend::SMALL_VGICP) {
            const auto voxel_start = Clock::now();
            voxelmap_ = std::make_shared<small_gicp::GaussianVoxelMap>(config_.voxel_resolution);
            voxelmap_->set_search_offsets(config_.neighbor_search == "DIRECT1" ? 1 :
              config_.neighbor_search == "DIRECT7" ? 7 : 27);
            voxelmap_->insert(*target_small_);  // Static target: never insert live Source.
            d.target_voxelmap_ms = ms(voxel_start);
          }
          d.target_build_ms = ms(t);
        }
        if (source_changed) {
          const auto t = Clock::now();
          source_small_ = convert(input.source, config_.source_voxel);
          const auto tree = Clock::now();
          auto source_tree = buildTree(source_small_);
          d.source_tree_ms = ms(tree);
          const auto cov = Clock::now();
          estimateCovariances(*source_small_, *source_tree);
          d.source_covariance_ms = ms(cov);
          d.source_preprocess_ms = ms(t);
        }
        const auto optimization = Clock::now();
        small_gicp::RegistrationResult result;
#ifdef LIDAR_NDT_SMALL_TBB
        if (arena_) {result = solve<small_gicp::ParallelReductionTBB>(seed);}
        else
#endif
        {result = solve<small_gicp::ParallelReductionOMP>(seed);}
        d.optimization_ms = ms(optimization);
        out.final_transform = result.T_target_source.matrix().cast<float>();
        out.converged = result.converged;
        out.iterations = static_cast<int>(result.iterations);
        out.correspondences = result.num_inliers;
        out.match_score = result.error;
        out.final_score_hessian = result.H;
        out.final_score_hessian_valid = result.H.allFinite();
        d.correspondences_available = true;
        d.iterations_available = true;
#endif
      } else {
#ifdef LIDAR_NDT_FAST_VGICP
        if (target_changed) {
          const auto t = Clock::now();
          fast_.prepareTarget(input.target, d.target_tree_ms, d.target_covariance_ms);
          d.target_build_ms = ms(t);
        }
        if (source_changed) {
          const auto t = Clock::now();
          // Force invalidation when frame_id changes on the same pointer.
          fast_.clearSource();
          fast_.prepareSource(input.source, d.source_tree_ms, d.source_covariance_ms);
          d.source_preprocess_ms = ms(t);
        }
        const auto optimization = Clock::now();
        fast_.voxelBuildMs = 0;
        fast_.align(aligned_, seed);
        const double align_ms = ms(optimization);
        d.target_voxelmap_ms = fast_.voxelBuildMs;
        d.target_build_ms += d.target_voxelmap_ms;
        d.optimization_ms = std::max(0.0, align_ms - d.target_voxelmap_ms);
        out.final_transform = fast_.getFinalTransformation();
        out.converged = fast_.hasConverged();
        out.iterations = fast_.nativeIterations();
        // Refresh native cost/pairs at FINAL pose, outside timed optimization.
        const auto score = Clock::now();
        out.match_score = fast_.evaluateCost(out.final_transform);
        d.score_evaluation_ms = ms(score);
        out.correspondences = fast_.pairCount();
        d.correspondences_available = true;
        d.iterations_available = true;
#endif
      }
      target_owner_ = input.target;
      target_version_ = input.map_version;
      region_generation_ = input.active_region.generation;
      region_ = input.active_region;
      source_owner_ = input.source;
      source_frame_ = input.frame_id;
      out.candidate_valid = out.final_transform.allFinite() &&
        out.final_transform.row(3).isApprox(Eigen::RowVector4f(0,0,0,1), 1e-5F) &&
        (out.final_transform.block<3,3>(0,0).transpose()*out.final_transform.block<3,3>(0,0)).isApprox(Eigen::Matrix3f::Identity(),1e-4F) &&
        std::abs(out.final_transform.block<3,3>(0,0).determinant()-1.0F)<1e-4F &&
        std::isfinite(out.match_score) && out.correspondences > 0;
      out.success = out.converged && out.candidate_valid;
      // No production reliability/covariance calibration for experimental backends.
      out.exit_reason = out.correspondences == 0 ? "NO_CORRESPONDENCES" :
        (out.success ? "OPTIMIZER_CONVERGED" : "NOT_CONVERGED_OR_INVALID");
      d.seed_translation_correction = (out.final_transform.block<3,1>(0,3) - seed.block<3,1>(0,3)).cast<double>();
      const double yaw_final = std::atan2(out.final_transform(1,0), out.final_transform(0,0));
      d.seed_yaw_correction = std::remainder(yaw_final - std::atan2(seed(1,0), seed(0,0)), 2 * std::acos(-1.0));
    } catch (const std::exception & error) {
      target_owner_.reset();
      source_owner_.reset();
      out.success = out.converged = out.candidate_valid = false;
      out.exit_reason = "BACKEND_EXCEPTION";
      out.backend_error = error.what();
    }
    out.elapsed_ms = ms(start);
    return out;
  }
private:
#ifdef LIDAR_NDT_SMALL_GICP
  using SmallTree = small_gicp::KdTree<small_gicp::PointCloud>;
  small_gicp::PointCloud::Ptr convert(const RegistrationPointCloudConstPtr & raw, double voxel) {
    RegistrationPointCloud filtered;
    if (voxel > 0) {
      pcl::VoxelGrid<LidarPointType> filter;
      filter.setInputCloud(raw); filter.setLeafSize(voxel,voxel,voxel); filter.filter(filtered);
    }
    const auto & input = voxel > 0 ? filtered : *raw;
    validateCloud(input, config_.covariance_knn);
    auto output = std::make_shared<small_gicp::PointCloud>();
    output->resize(input.size());
    for (std::size_t i = 0; i < input.size(); ++i) {
      output->point(i) << input[i].x, input[i].y, input[i].z, 1.0;
    }
    return output;
  }
  std::shared_ptr<SmallTree> buildTree(const small_gicp::PointCloud::Ptr & cloud) {
#ifdef LIDAR_NDT_SMALL_TBB
    if (arena_) {return std::make_shared<SmallTree>(cloud, small_gicp::KdTreeBuilderTBB());}
#endif
    return std::make_shared<SmallTree>(cloud, small_gicp::KdTreeBuilderOMP(config_.num_threads));
  }
  void estimateCovariances(small_gicp::PointCloud & cloud, SmallTree & tree) {
#ifdef LIDAR_NDT_SMALL_TBB
    if (arena_) {small_gicp::estimate_covariances_tbb(cloud, tree, config_.covariance_knn); return;}
#endif
    small_gicp::estimate_covariances_omp(cloud, tree, config_.covariance_knn, config_.num_threads);
  }
  template<typename Reduction> small_gicp::RegistrationResult solve(const Eigen::Matrix4f & seed) {
    small_gicp::Registration<small_gicp::GICPFactor, Reduction> registration;
    if constexpr (std::is_same_v<Reduction,small_gicp::ParallelReductionOMP>) {
      registration.reduction.num_threads = config_.num_threads;
    }
    registration.rejector.max_dist_sq = config_.max_correspondence_distance*config_.max_correspondence_distance;
    registration.optimizer.max_iterations = config_.max_iterations;
    registration.criteria.translation_eps = config_.translation_epsilon;
    registration.criteria.rotation_eps = config_.rotation_epsilon;
    const Eigen::Isometry3d initial(seed.cast<double>());
    if (backend_ == Backend::SMALL_VGICP) {
      return registration.align(*voxelmap_, *source_small_, *voxelmap_, initial);
    }
    return registration.align(*target_small_, *source_small_, *target_tree_, initial);
  }
  small_gicp::GaussianVoxelMap::Ptr voxelmap_;
#ifdef LIDAR_NDT_SMALL_TBB
  std::unique_ptr<tbb::task_arena> arena_;
#endif
  small_gicp::PointCloud::Ptr target_small_, source_small_;
  std::shared_ptr<SmallTree> target_tree_;
#endif
#ifdef LIDAR_NDT_FAST_VGICP
  InstrumentedFastVgicp fast_;
  RegistrationPointCloud aligned_;
#endif
  Backend backend_;
  GicpConfig config_;
  RegistrationActiveRegion region_;
  std::mutex mutex_;
  RegistrationPointCloudConstPtr target_owner_, source_owner_;
  std::uint64_t target_version_ = 0, region_generation_ = 0, source_frame_ = 0;
};
GicpRegistration::GicpRegistration(Backend backend, const GicpConfig & config)
: impl_(std::make_unique<Impl>(backend, config)) {}
GicpRegistration::~GicpRegistration() = default;
RegistrationResult GicpRegistration::align(const RegistrationInput & input) {return impl_->align(input);}
}  // namespace a2rl_lidar_ndt
