#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>
#include <memory>
#include <limits>
#include <string>
#include <vector>
#include <stdexcept>
#include <cmath>

namespace eskf_lidar {
using Cloud = std::vector<Eigen::Vector3d>;
using Matrix6 = Eigen::Matrix<double, 6, 6>;
struct ScanHeader {
  int64_t stamp_ns = 0;
  uint64_t observation_id = 0;
  std::string frame_id;  // original sensor Header, never replaced by wall time
};
struct Target {
  std::shared_ptr<const Cloud> points;  // immutable for the entire generation
  uint64_t version = 0;
  uint64_t generation = 0;  // LocalMapManager ROI generation
};
struct Config {
  int threads = 4;
  std::string parallelism = "omp"; // G1: existing ndt_test omp or bounded tbb arena
  int covariance_neighbors = 20;
  int max_iterations = 30;
  double source_leaf_m = 0.0;
  double target_leaf_m = 0.0;
  double correspondence_distance_m = 2.0;
  double translation_epsilon_m = 0.001;
  double rotation_epsilon_rad = 0.0017453292519943296;
  size_t min_correspondences = 10;
  size_t max_source_points = 200000;
  size_t max_target_points = 3000000;
  // FAR-specific native map/solver controls, not equivalent to G1's controls.
  double far_voxel_m = 1.0;
  double far_kernel_scale_m = 1.0;
  double far_max_time_ms = 150.0;
  double far_step_epsilon = 0.005;
};
struct Timing {
  double target_prepare_ms = 0;
  double source_preprocess_ms = 0;
  double source_tree_ms = std::numeric_limits<double>::quiet_NaN();
  double source_covariance_ms = std::numeric_limits<double>::quiet_NaN();
  double optimize_ms = std::numeric_limits<double>::quiet_NaN();
  double h2d_ms = std::numeric_limits<double>::quiet_NaN();
  double gpu_elapsed_ms = std::numeric_limits<double>::quiet_NaN();
  double synchronize_ms = std::numeric_limits<double>::quiet_NaN();
  double total_ms = 0;
};
struct Result {
  ScanHeader header;
  Eigen::Isometry3d T_map_base = Eigen::Isometry3d::Identity();
  std::string backend;
  std::string termination = "NOT_RUN";
  bool converged = false;
  bool valid = false;  // numeric/convergence/support checks, not global correctness
  bool target_cache_hit = false;
  size_t source_points = 0;
  size_t correspondences = 0;
  double correspondence_ratio = 0;
  int iterations = 0;
  double objective = std::numeric_limits<double>::quiet_NaN();
  std::string objective_kind;
  Matrix6 hessian = Matrix6::Constant(std::numeric_limits<double>::quiet_NaN());
  std::string hessian_tangent;  // never treated as absolute pose covariance
  Eigen::Vector3d seed_delta_position = Eigen::Vector3d::Zero();
  double seed_delta_angle_rad = 0;
  Timing timing;
};
class Registration {
public:
  virtual ~Registration() = default;
  virtual Result align(const Target&, const Cloud&, const ScanHeader&, const Eigen::Isometry3d&) = 0;
};
void validate(const Config&);
inline void validateCloud(const Cloud& p, size_t minimum, size_t maximum) {
  if (p.size() < minimum) throw std::invalid_argument("INSUFFICIENT_POINTS");
  if (p.size() > maximum) throw std::invalid_argument("POINT_CAPACITY_EXCEEDED");
  for (const auto& v : p) if (!v.allFinite()) throw std::invalid_argument("NONFINITE_POINT");
}
inline void validateSeed(const Eigen::Isometry3d& t) {
  if (!t.matrix().allFinite() ||
      !t.matrix().row(3).isApprox(Eigen::RowVector4d(0,0,0,1),1e-8) ||
      !(t.linear().transpose()*t.linear()).isApprox(Eigen::Matrix3d::Identity(),1e-6) ||
      std::abs(t.linear().determinant()-1)>1e-6) throw std::invalid_argument("INVALID_RIGID_SEED");
}

std::unique_ptr<Registration> makeSmallGicp(const Config&);
std::unique_ptr<Registration> makeFarGicp(const Config&);  // throws if CUDA not built/available
}  // namespace eskf_lidar
