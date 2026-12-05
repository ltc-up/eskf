#include "lidar_ndt/experimental_registration.h"
#include <stdexcept>
namespace a2rl_lidar_ndt {
ExperimentalRegistration::ExperimentalRegistration(const std::string& name,const GicpConfig& small,const eskf_lidar::Config& far) {
  if(name=="small_gicp")small_=std::make_unique<GicpRegistration>(GicpRegistration::Backend::SMALL_GICP,small);
  else if(name=="far_cuda_gicp")far_=eskf_lidar::makeFarGicp(far);
  else throw std::invalid_argument("Unknown experimental backend");
}
RegistrationResult ExperimentalRegistration::align(const RegistrationInput& in) {
  if(small_) {
    if(in.sensor_stamp_ns<=0 || in.sensor_frame_id.empty()) {RegistrationResult out;out.exit_reason="INVALID_ORIGINAL_HEADER";return out;}
    auto out=small_->align(in);
    out.diagnostics.correspondence_ratio=in.source && !in.source->empty()?double(out.correspondences)/in.source->size():0;
    return out;
  }
  if(!in.source || !in.target) {RegistrationResult out;out.exit_reason="MISSING_SOURCE_OR_TARGET";return out;}
  if(target_owner_!=in.target || target_.version!=in.map_version || target_.generation!=in.active_region.generation) {
    auto cloud=std::make_shared<eskf_lidar::Cloud>();cloud->reserve(in.target->size());
    for(const auto& p:*in.target)cloud->emplace_back(p.x,p.y,p.z);
    target_={cloud,in.map_version,in.active_region.generation};target_owner_=in.target;
  }
  source_.clear();source_.reserve(in.source->size());for(const auto& p:*in.source)source_.emplace_back(p.x,p.y,p.z);
  Eigen::Isometry3d seed(in.initial_guess.cast<double>());
  auto r=far_->align(target_,source_,{in.sensor_stamp_ns,in.frame_id,in.sensor_frame_id},seed);
  RegistrationResult out;out.backend_name=r.backend;out.final_transform=r.T_map_base.matrix().cast<float>();
  out.converged=r.converged;out.success=r.valid;out.candidate_valid=r.valid;out.exit_reason=r.termination;
  out.iterations=r.iterations;out.correspondences=r.correspondences;out.source_points=r.source_points;
  out.match_score=r.objective;out.elapsed_ms=r.timing.total_ms;
  auto& d=out.diagnostics;d.target_cache_hit=r.target_cache_hit;d.target_build_ms=r.timing.target_prepare_ms;
  d.source_preprocess_ms=r.timing.source_preprocess_ms;d.optimization_ms=r.timing.optimize_ms;
  d.raw_score_kind=r.objective_kind;d.correspondences_available=true;d.iterations_available=true;
  d.correspondence_distance_applied=true;d.target_points=in.target->size();d.seed_translation_correction=r.seed_delta_position;
  d.h2d_ms=r.timing.h2d_ms;d.gpu_elapsed_ms=r.timing.gpu_elapsed_ms;d.synchronize_ms=r.timing.synchronize_ms;
  d.correspondence_ratio=r.correspondence_ratio;return out;
}
}  // namespace a2rl_lidar_ndt
