#ifndef LIDAR_NDT_GICP_REGISTRATION_H_
#define LIDAR_NDT_GICP_REGISTRATION_H_
#include "lidar_ndt/ndt_registration.h"

namespace a2rl_lidar_ndt {

struct GicpConfig {
  int covariance_knn = 20;
  int num_threads = 4;
  int max_iterations = 50;
  double max_correspondence_distance = 4.0;
  double translation_epsilon = 1.0e-3;
  double rotation_epsilon = 1.7453292519943296e-3;
  double voxel_resolution = 1.0;
  std::string neighbor_search = "DIRECT7";
  std::string parallelism = "omp";  // omp or tbb; TBB bounded by a local task_arena
  double source_voxel = 0.0;  // 0: use caller's already downsampled coordinates unchanged
  double target_voxel = 0.0;
  bool cache_target = true;  // false: official direct-call control for offline comparison
  std::size_t max_source_points = 100000;
  std::size_t max_target_points = 500000;
};

/// Official solver adapters sharing the production RegistrationInput/Result contract.
/// Default voxel=0 preserves frozen input coordinates; optional voxels are explicit.
/// One instance is serialized internally; independent instances may run concurrently.
/// Input clouds must be immutable. Change pointer or map_version/ROI generation on update.
class GicpRegistration {
public:
  enum class Backend { SMALL_GICP, FAST_VGICP, SMALL_VGICP };
  explicit GicpRegistration(Backend backend, const GicpConfig & config = {});
  ~GicpRegistration();
  GicpRegistration(const GicpRegistration &) = delete;
  GicpRegistration & operator=(const GicpRegistration &) = delete;
  RegistrationResult align(const RegistrationInput & input);
private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace a2rl_lidar_ndt
#endif
