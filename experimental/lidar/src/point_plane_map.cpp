#include "eskf_lidar/point_plane_map.hpp"
#include <small_gicp/points/point_cloud.hpp>
#include <small_gicp/ann/kdtree.hpp>
#include <chrono>
#include <stdexcept>
namespace eskf_lidar {
struct PlaneMap::Impl {
  Target owner;
  PlaneConfig config;
  std::shared_ptr<small_gicp::PointCloud> points;
  std::unique_ptr<small_gicp::KdTree<small_gicp::PointCloud>> tree;
  Impl(const Target& t,const PlaneConfig& c):owner(t),config(c) {
    if(!t.points || c.neighbors<5 || !std::isfinite(c.neighbor_radius_m) || c.neighbor_radius_m<=0 ||
      !std::isfinite(c.plane_tolerance_m) || c.plane_tolerance_m<=0 || !std::isfinite(c.variance_m2) || c.variance_m2<=0 ||
      !std::isfinite(c.max_residual_m) || c.max_residual_m<=0 || !std::isfinite(c.max_plane_eigen_ratio) ||
      c.max_plane_eigen_ratio<=0 || c.max_plane_eigen_ratio>=1)throw std::invalid_argument("INVALID_PLANE_MAP_CONFIG");
    validateCloud(*t.points,c.neighbors,3000000);
    points=std::make_shared<small_gicp::PointCloud>();points->resize(t.points->size());
    for(size_t i=0;i<t.points->size();++i)points->point(i)=(*t.points)[i].homogeneous();
    tree=std::make_unique<small_gicp::KdTree<small_gicp::PointCloud>>(points);
  }
};
PlaneMap::PlaneMap(const Target& t,const PlaneConfig& c):impl_(std::make_unique<Impl>(t,c)){}
PlaneMap::~PlaneMap()=default;
Information PlaneMap::build(const EskfState& x,const Cloud& cloud,const Eigen::Isometry3d& ext,PlaneDiagnostics& diag) const {
  auto begin=std::chrono::steady_clock::now();diag=PlaneDiagnostics{};Information out;
  const auto& c=impl_->config;validateSeed(ext);
  std::vector<size_t> ids(c.neighbors);std::vector<double> distances(c.neighbors);Cloud neighbors;neighbors.reserve(c.neighbors);
  for(const auto& q:cloud) {
    ++diag.queried;if(!q.allFinite()){++diag.support_rejected;continue;}
    Eigen::Vector3d map=x.p+x.R*(ext*q);
    if(!map.allFinite())throw std::invalid_argument("NONFINITE_MAP_QUERY");
    auto n=impl_->tree->knn_search(map.homogeneous(),c.neighbors,ids.data(),distances.data());
    if(n<static_cast<size_t>(c.neighbors) || distances[n-1]>c.neighbor_radius_m*c.neighbor_radius_m){++diag.support_rejected;continue;}
    neighbors.clear();for(auto id:ids)neighbors.push_back(impl_->points->point(id).head<3>());
    Plane plane;if(!fitPlane(neighbors,c.plane_tolerance_m,c.max_plane_eigen_ratio,plane)){++diag.plane_rejected;continue;}
    auto row=linearize(x,q,ext,plane);
    if(std::abs(row.residual_m)>c.max_residual_m){++diag.residual_rejected;continue;}
    out.add(row,c.variance_m2);
  }
  diag.search_and_fit_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();return out;
}
}
