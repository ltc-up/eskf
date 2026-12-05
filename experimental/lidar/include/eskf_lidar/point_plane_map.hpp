#pragma once
#include "eskf_lidar/point_plane.hpp"
namespace eskf_lidar {
struct PlaneConfig {
  int neighbors=5;
  double neighbor_radius_m=2.0;
  double plane_tolerance_m=0.1;
  double max_plane_eigen_ratio=0.1;
  double max_residual_m=0.3;
  double variance_m2=0.01; // experimental effective noise; does not assert independent scan points
};
struct PlaneDiagnostics {
  size_t queried=0, support_rejected=0, plane_rejected=0, residual_rejected=0;
  double search_and_fit_ms=0;
};
class PlaneMap {
public:
  PlaneMap(const Target&,const PlaneConfig&);
  ~PlaneMap();
  PlaneMap(const PlaneMap&)=delete;
  Information build(const EskfState&,const Cloud& lidar_points,const Eigen::Isometry3d& T_imu_lidar,PlaneDiagnostics&) const;
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
