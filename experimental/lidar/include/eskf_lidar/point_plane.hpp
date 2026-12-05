#pragma once
#include "eskf_localizer/kalman_filter/eskf_state.hpp"
#include "eskf_lidar/registration.hpp"
#include <functional>
namespace eskf_lidar {
using eskf_localizer::Matrix15;
using eskf_localizer::Vector15;
using eskf_localizer::EskfState;
struct Plane {Eigen::Vector3d normal=Eigen::Vector3d::Zero(); double offset=0;};
// Reject collinear neighborhoods; planarity is a relative geometric test, not pose confidence.
bool fitPlane(const Cloud&, double max_distance_m, double max_eigen_ratio, Plane&);
struct Row {
  double residual_m=0;  // h(x)=n'(p+R*(R_IL*q+t_IL))+d, measurement zero
  Eigen::Matrix<double,1,15> J=Eigen::Matrix<double,1,15>::Zero();
};
Row linearize(const EskfState&,const Eigen::Vector3d& point_lidar,const Eigen::Isometry3d& T_imu_lidar,const Plane&);
struct Information {
  Matrix15 H=Matrix15::Zero();
  Vector15 b=Vector15::Zero();
  double cost=0;
  size_t rows=0;
  void add(const Row&,double variance_m2);
};
struct IterationResult {
  eskf_localizer::Estimate posterior;
  bool valid=false;
  int iterations=0;
  std::string reason="NOT_RUN";
};
// Standalone experimental MAP update. Callback relinearizes in current right tangent.
// Input prior remains constant through all iterations. No production filter/replay mutation.
IterationResult iterate(const eskf_localizer::Estimate& prior,
  const std::function<Information(const EskfState&)>& model,int max_iterations=10,double tolerance=1e-6);
// Transaction-local one-shot guard. Replays must reconstruct this object from the event prior,
// never carry this guard forward from a different history revision.
enum class ScanFusionRoute { Pose, PointPlane };
// Caller-owned, snapshot/replay with the historical prior. A physical scan may
// only enter its selected route once; historical replay restores an older receipt.
struct ScanFusionReceipt {
  ScanFusionRoute route = ScanFusionRoute::PointPlane;
  int64_t last_stamp_ns = 0;
  uint64_t last_observation_id = 0;
};
struct ScanTransaction {
  ScanHeader header;
  uint64_t prior_revision=0;
  bool consumed=false;
  bool commit(eskf_localizer::Estimate& live,const IterationResult&,uint64_t& revision, ScanFusionReceipt& receipt);
};
}  // namespace eskf_lidar
