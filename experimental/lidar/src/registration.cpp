#include "eskf_lidar/registration.hpp"
#include <cmath>
#include <stdexcept>
namespace eskf_lidar {
void validate(const Config& c) {
  const auto pos = [](double x) {return std::isfinite(x) && x > 0;};
  if ((c.parallelism!="omp" && c.parallelism!="tbb") || c.threads < 1 || c.threads > 256 || c.covariance_neighbors < 5 ||
      c.max_iterations < 1 || (!std::isfinite(c.source_leaf_m) || c.source_leaf_m<0) || (!std::isfinite(c.target_leaf_m) || c.target_leaf_m<0) ||
      !pos(c.correspondence_distance_m) || !pos(c.translation_epsilon_m) ||
      !pos(c.rotation_epsilon_rad) || !pos(c.far_voxel_m) ||
      !pos(c.far_kernel_scale_m) || !pos(c.far_max_time_ms) || !pos(c.far_step_epsilon) ||
      c.min_correspondences < 6 || c.max_source_points < static_cast<size_t>(c.covariance_neighbors) ||
      c.max_target_points < static_cast<size_t>(c.covariance_neighbors))
    throw std::invalid_argument("INVALID_REGISTRATION_CONFIG");
}
#ifndef ESKF_LIDAR_HAS_FAR
std::unique_ptr<Registration> makeFarGicp(const Config&) {
  throw std::runtime_error("FAR_CUDA_BACKEND_NOT_BUILT");
}
#endif
}  // namespace eskf_lidar
