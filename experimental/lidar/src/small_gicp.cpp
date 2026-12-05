// I10 standalone Eigen contract adapter to the existing ndt_test implementation.
// Runtime ROS path calls GicpRegistration directly on PCL clouds, avoiding this conversion.
#include "eskf_lidar/registration.hpp"
#include "lidar_ndt/gicp_registration.h"
#include <mutex>
#include <chrono>
namespace eskf_lidar {
namespace {
namespace native=a2rl_lidar_ndt;
class Small final : public Registration {
  Config c_;
  native::GicpRegistration reg_;
  Target owner_;
  native::RegistrationPointCloud::Ptr target_;
  std::mutex mutex_;
  static native::GicpConfig config(const Config& c){
    validate(c);native::GicpConfig n;n.parallelism=c.parallelism;n.num_threads=c.threads;n.covariance_knn=c.covariance_neighbors;
    n.max_iterations=c.max_iterations;n.max_correspondence_distance=c.correspondence_distance_m;
    n.translation_epsilon=c.translation_epsilon_m;n.rotation_epsilon=c.rotation_epsilon_rad;
    n.source_voxel=c.source_leaf_m;n.target_voxel=c.target_leaf_m;
    n.max_source_points=c.max_source_points;n.max_target_points=c.max_target_points;return n;
  }
  static native::RegistrationPointCloud::Ptr convert(const Cloud& cloud){
    auto p=std::make_shared<native::RegistrationPointCloud>();p->resize(cloud.size());
    for(size_t i=0;i<cloud.size();++i){(*p)[i].x=cloud[i].x();(*p)[i].y=cloud[i].y();(*p)[i].z=cloud[i].z();}return p;
  }
public:
  explicit Small(const Config& c):c_(c),reg_(native::GicpRegistration::Backend::SMALL_GICP,config(c)){}
  Result align(const Target& target,const Cloud& source,const ScanHeader& h,const Eigen::Isometry3d& seed) override {
    std::lock_guard<std::mutex> lock(mutex_);const auto started=std::chrono::steady_clock::now();Result out;out.header=h;out.backend="small_gicp";out.T_map_base=seed;
    out.objective_kind="native_mahalanobis_half_sum";
    try {
      validateSeed(seed);validateCloud(source,c_.covariance_neighbors,c_.max_source_points);
      if(h.stamp_ns<=0 || h.frame_id.empty())throw std::invalid_argument("INVALID_ORIGINAL_HEADER");
      if(!target.points)throw std::invalid_argument("MISSING_TARGET");
      if(!target_ || owner_.points!=target.points || owner_.version!=target.version || owner_.generation!=target.generation){
        validateCloud(*target.points,c_.covariance_neighbors,c_.max_target_points);target_=convert(*target.points);owner_=target;
      }
      native::RegistrationInput in;in.source=convert(source);in.target=target_;in.map_version=target.version;
      in.active_region.generation=target.generation;in.frame_id=h.observation_id;in.initial_guess=seed.matrix().cast<float>();
      auto n=reg_.align(in);out.T_map_base.matrix()=n.final_transform.cast<double>();
      out.valid=n.success && n.correspondences>=c_.min_correspondences;out.converged=n.converged;
      out.termination=out.valid?"CONVERGED":n.exit_reason;out.iterations=n.iterations+1;
      out.correspondences=n.correspondences;out.correspondence_ratio=double(n.correspondences)/source.size();out.source_points=n.source_points;
      out.hessian=n.final_score_hessian;out.hessian_tangent="right_SE3_rotation_translation_last_native_linearization";out.objective=n.match_score;out.target_cache_hit=n.diagnostics.target_cache_hit;
      out.timing.source_preprocess_ms=n.diagnostics.source_preprocess_ms;
      out.timing.source_tree_ms=n.diagnostics.source_tree_ms;out.timing.source_covariance_ms=n.diagnostics.source_covariance_ms;
      out.timing.target_prepare_ms=n.diagnostics.target_build_ms;out.timing.optimize_ms=n.diagnostics.optimization_ms;out.timing.total_ms=n.elapsed_ms;
      out.seed_delta_position=seed.linear().transpose()*(out.T_map_base.translation()-seed.translation());
      out.seed_delta_angle_rad=Eigen::AngleAxisd(seed.linear().transpose()*out.T_map_base.linear()).angle();
    }catch(const std::exception& e){out.valid=false;out.converged=false;out.termination=e.what();}
    out.timing.total_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
    return out;
  }
};
}
std::unique_ptr<Registration> makeSmallGicp(const Config& c){return std::make_unique<Small>(c);}
}
