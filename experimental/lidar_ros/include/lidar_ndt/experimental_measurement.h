#pragma once
#include "lidar_ndt/measurement_policy.h"
#include <eskf_localizer/msg/lidar_match.hpp>
namespace a2rl_lidar_ndt {
inline CpuMeasurementPolicyResult applyExperimentalMeasurementPolicy(const RegistrationResult& n) {
  CpuMeasurementPolicyResult out;
  out.measurement_valid=n.success && n.converged && n.candidate_valid && n.final_transform.allFinite() && n.correspondences>=6;
  if(out.measurement_valid){out.output_covariance.fill(0);out.output_covariance[0]=out.output_covariance[7]=out.output_covariance[14]=0.25;
    const double angle=std::acos(-1.0)/180;out.output_covariance[21]=out.output_covariance[28]=out.output_covariance[35]=angle*angle;}
  return out;
}
inline eskf_localizer::msg::LidarMatch makeExperimentalAtomicMatch(const RegistrationResult& n,
    const geometry_msgs::msg::PoseWithCovarianceStamped& pose,uint64_t id,bool valid) {
  eskf_localizer::msg::LidarMatch out;out.pose=pose;out.observation_id=id;out.backend=n.backend_name;
  out.matcher_valid=valid;out.converged=n.converged;
  // Native sums retain backend identity; no CPU-PCL fitness or Hessian-derived R is fabricated.
  out.score_available=valid && std::isfinite(n.match_score);out.score=n.match_score;
  out.correspondences_available=n.diagnostics.correspondences_available;out.correspondences=n.correspondences;
  return out;
}
}
