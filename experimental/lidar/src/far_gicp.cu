#include "eskf_lidar/registration.hpp"
#include <cuda_runtime.h>
#include <thrust/device_vector.h>
#include <thrust/copy.h>
#include <map_handler/voxel_hash_map.cuh>
#include <registration_handler/gicp.cuh>
#include <chrono>
#include <mutex>
#include <stdexcept>

namespace eskf_lidar {
namespace {
namespace far=tam::core::state;
using Type=far::types::CUDA_GICP_EXT;
using Point=far::types::Point<Type>;
using Clock=std::chrono::steady_clock;
double elapsed(Clock::time_point t) {return std::chrono::duration<double,std::milli>(Clock::now()-t).count();}
void check(cudaError_t e) {if(e!=cudaSuccess)throw std::runtime_error(std::string("CUDA_ERROR: ")+cudaGetErrorString(e));}
struct Stream {
  cudaStream_t value=nullptr;
  Stream(){check(cudaStreamCreateWithFlags(&value,cudaStreamNonBlocking));}
  ~Stream(){if(value)cudaStreamDestroy(value);}
};
struct Events {
  cudaEvent_t first=nullptr,last=nullptr;
  Events(){check(cudaEventCreate(&first));check(cudaEventCreate(&last));}
  ~Events(){if(first)cudaEventDestroy(first);if(last)cudaEventDestroy(last);}
};
class Far final : public Registration {
  Config c_; Stream stream_; Events events_;
  Target owner_;
  std::unique_ptr<far::MapHandler<Type>> target_;
  std::unique_ptr<far::RegistrationHandler<Type>> reg_;
  std::vector<Point> host_;
  thrust::device_vector<Point> source_;
  std::mutex mutex_;
public:
  explicit Far(const Config& c):c_(c) {
    validate(c);int count=0;check(cudaGetDeviceCount(&count));
    if(!count)throw std::runtime_error("CUDA_NO_DEVICE");check(cudaFree(nullptr));
    far::types::RegistrationConfig config;
    config.max_iter=c.max_iterations;config.max_time=c.far_max_time_ms;
    config.convergence_criterion=c.far_step_epsilon;  // native mixed SE3 step norm
    config.solver_type="GaussNewton"; // native default, no new damping policy
    reg_=far::cuda::GICP<Type>::from_config(config,far::types::RegistrationDebug{});
    reg_->init(c.threads);
    far::types::MapConfig map_config; map_config.voxel_size=c.far_voxel_m;
    map_config.cov_regularization="SVD"; // native FAR default, not small_gicp absolute covariance
    reg_->init_frame_map(map_config);
    host_.reserve(c.max_source_points);source_.reserve(c.max_source_points);
    check(cudaGetLastError());check(cudaDeviceSynchronize());
  }
  ~Far() override {cudaStreamSynchronize(stream_.value);}
  Result align(const Target& target,const Cloud& cloud,const ScanHeader& header,const Eigen::Isometry3d& seed) override {
    std::lock_guard<std::mutex> lock(mutex_);
    Result out;out.header=header;out.backend="far_cuda_gicp";out.T_map_base=seed;
    out.objective_kind="final_correspondence_euclidean_squared_sum_diagnostic_only";
    auto start=Clock::now();
    try {
      validateSeed(seed);validateCloud(cloud,c_.covariance_neighbors,c_.max_source_points);
      if(header.stamp_ns<=0 || header.frame_id.empty())throw std::invalid_argument("INVALID_ORIGINAL_HEADER");
      if(!target.points)throw std::invalid_argument("MISSING_TARGET");
      out.target_cache_hit=target_ && owner_.points==target.points && owner_.version==target.version && owner_.generation==target.generation;
      if(!out.target_cache_hit) {
        auto t=Clock::now();validateCloud(*target.points,c_.covariance_neighbors,c_.max_target_points);
        far::types::MapConfig cfg;cfg.voxel_size=c_.far_voxel_m;cfg.cov_regularization="SVD";
        auto next=far::cuda::VoxelHashMap<Type>::from_config(cfg,far::types::MapDebug{});
        next->init(c_.threads,false);
        std::vector<far::types::Point<far::types::Point_XYZ>> points(target.points->size());
        for(size_t i=0;i<points.size();++i)points[i].pos=(*target.points)[i].cast<float>();
        next->add_points(points,far::types::POINT_NORMAL::MAX_POINTS_PER_VOXEL,1,Type::NUM_NEIGHBORS,stream_.value);
        check(cudaStreamSynchronize(stream_.value));check(cudaGetLastError());
        if(next->empty())throw std::runtime_error("EMPTY_GPU_TARGET");
        target_=std::move(next);owner_=target;
        out.timing.target_prepare_ms=elapsed(t);
      }
      auto t=Clock::now();host_.resize(cloud.size());
      for(size_t i=0;i<cloud.size();++i){host_[i].pos=cloud[i].cast<float>();host_[i].cov.setZero();host_[i].normal.setZero();}
      out.source_points=cloud.size();out.timing.source_preprocess_ms=elapsed(t);
      t=Clock::now();source_.resize(host_.size());
      check(cudaMemcpyAsync(thrust::raw_pointer_cast(source_.data()),host_.data(),host_.size()*sizeof(Point),cudaMemcpyHostToDevice,stream_.value));
      check(cudaStreamSynchronize(stream_.value));out.timing.h2d_ms=elapsed(t);
      check(cudaEventRecord(events_.first,stream_.value));t=Clock::now();
      Sophus::SE3f guess(seed.linear().cast<float>(),seed.translation().cast<float>());
      auto pose=reg_->register_frame(source_,target_.get(),guess,static_cast<float>(c_.correspondence_distance_m),
          static_cast<float>(c_.far_kernel_scale_m),stream_.value);
      out.timing.optimize_ms=elapsed(t);
      check(cudaEventRecord(events_.last,stream_.value));t=Clock::now();
      check(cudaEventSynchronize(events_.last));out.timing.synchronize_ms=elapsed(t);
      float gpu_ms=0;check(cudaEventElapsedTime(&gpu_ms,events_.first,events_.last));out.timing.gpu_elapsed_ms=gpu_ms;
      check(cudaGetLastError());out.T_map_base.matrix()=pose.matrix().cast<double>();validateSeed(out.T_map_base);
      const auto status=reg_->get_registration_status();out.converged=status.converged;out.iterations=static_cast<int>(status.num_iter)+1;
      // Native API only exposes host correspondence diagnostics. This readback is explicit and timed in total_ms.
      const auto pairs=reg_->get_correspondences(source_,target_.get(),pose,static_cast<float>(c_.correspondence_distance_m),stream_.value);
      out.objective=0;
      for(const auto& pair:pairs)if(std::isfinite(pair.distance) && pair.distance<c_.correspondence_distance_m){++out.correspondences;out.objective+=pair.distance*pair.distance;}
      out.correspondence_ratio=double(out.correspondences)/cloud.size();
      out.valid=out.converged && out.correspondences>=c_.min_correspondences && std::isfinite(out.objective);
      out.termination=out.correspondences<c_.min_correspondences?"INSUFFICIENT_CORRESPONDENCES":
        (out.valid?"CONVERGED":(status.duration>=c_.far_max_time_ms?"TIME_BUDGET":(out.iterations>=c_.max_iterations?"MAX_ITERATIONS":"INVALID_OR_STOP")));
      out.seed_delta_position=seed.linear().transpose()*(out.T_map_base.translation()-seed.translation());
      out.seed_delta_angle_rad=Eigen::AngleAxisd(seed.linear().transpose()*out.T_map_base.linear()).angle();
    } catch(const std::exception& e){out.valid=false;out.converged=false;out.termination=e.what();}
    out.timing.total_ms=elapsed(start);return out;
  }
};
}
std::unique_ptr<Registration> makeFarGicp(const Config& c){return std::make_unique<Far>(c);}
}  // namespace eskf_lidar
