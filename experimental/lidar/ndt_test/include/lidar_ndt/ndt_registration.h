#ifndef LIDAR_NDT_NDT_REGISTRATION_H_
#define LIDAR_NDT_NDT_REGISTRATION_H_

#include <Eigen/Core>

#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "lidar_ndt/point_types.h"

namespace a2rl_lidar_ndt
{

using RegistrationPointCloud = pcl::PointCloud<LidarPointType>;
using RegistrationPointCloudConstPtr = RegistrationPointCloud::ConstPtr;
using Matrix6d = Eigen::Matrix<double, 6, 6>;

enum class NdtBackend
{
  NDT_OMP,
  CUDA_NDT,
};

enum class NdtNeighborMode
{
  DIRECT7,
  DIRECT27,
  RADIUS,
};

enum class RegistrationRegionShape
{
  BOX,
  CYLINDER,
};

struct RegistrationActiveRegion
{
  /// Region is expressed in the persistent PCD-map frame.
  RegistrationRegionShape shape = RegistrationRegionShape::BOX;
  Eigen::Vector3f center = Eigen::Vector3f::Zero();
  Eigen::Vector3f minimum = Eigen::Vector3f::Zero();
  Eigen::Vector3f maximum = Eigen::Vector3f::Zero();
  float radius = 0.0F;
  std::uint64_t generation = 0;
  bool enabled = false;
};

struct RegistrationInput
{
  /// Source is base_link; target and initial_guess are in the PCD-map frame.
  RegistrationPointCloudConstPtr source;
  RegistrationPointCloudConstPtr target;
  Eigen::Matrix4f initial_guess = Eigen::Matrix4f::Identity();
  std::uint64_t frame_id = 0;
  std::uint64_t map_version = 0;
  RegistrationActiveRegion active_region;
  std::int64_t sensor_stamp_ns = 0;
  std::string sensor_frame_id;
};

/// Optional experimental diagnostics. NaN means unavailable, never a measured zero.
struct RegistrationDiagnostics
{
  double source_preprocess_ms = std::numeric_limits<double>::quiet_NaN();
  double source_tree_ms = std::numeric_limits<double>::quiet_NaN();
  double source_covariance_ms = std::numeric_limits<double>::quiet_NaN();
  double target_build_ms = std::numeric_limits<double>::quiet_NaN();
  double target_tree_ms = std::numeric_limits<double>::quiet_NaN();
  double target_covariance_ms = std::numeric_limits<double>::quiet_NaN();
  double target_voxelmap_ms = std::numeric_limits<double>::quiet_NaN();
  double optimization_ms = std::numeric_limits<double>::quiet_NaN();
  double score_evaluation_ms = std::numeric_limits<double>::quiet_NaN();
  Eigen::Vector3d seed_translation_correction = Eigen::Vector3d::Constant(
    std::numeric_limits<double>::quiet_NaN());
  double seed_yaw_correction = std::numeric_limits<double>::quiet_NaN();
  std::size_t target_points = 0;
  bool target_cache_hit = false;
  bool source_cache_hit = false;
  bool correspondences_available = false;
  bool iterations_available = false;
  bool correspondence_distance_applied = false;
  std::string raw_score_kind = "backend_native_unspecified";
  double h2d_ms = std::numeric_limits<double>::quiet_NaN();
  double gpu_elapsed_ms = std::numeric_limits<double>::quiet_NaN();
  double synchronize_ms = std::numeric_limits<double>::quiet_NaN();
  double correspondence_ratio = std::numeric_limits<double>::quiet_NaN();
};

struct RegistrationResult
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  /// Final PCD-map <- base_link transform returned by the selected backend.
  Eigen::Matrix4f final_transform = Eigen::Matrix4f::Identity();
  /// Backend-native score; CUDA uses normalized match score, CPU uses fitness score.
  double match_score = 0.0;
  /// Native 6-DoF covariance. CPU NDT-OMP intentionally leaves this unavailable.
  Matrix6d covariance = Matrix6d::Constant(
    std::numeric_limits<double>::quiet_NaN());
  Matrix6d final_score_hessian = Matrix6d::Constant(
    std::numeric_limits<double>::quiet_NaN());
  bool final_score_hessian_valid = false;
  /// Native backend quality decision; measurement acceptance remains node-owned.
  bool reliable = false;
  /// Stable diagnostic reason for success, convergence failure, or backend failure.
  std::string exit_reason = "NONE";
  int iterations = 0;
  /// Backend completed a converged registration without throwing.
  bool success = false;
  bool candidate_valid = false;
  bool converged = false;
  /// Backend-reported duration in milliseconds when the backend provides it.
  double elapsed_ms = 0.0;
  int stable_iteration_count = 0;
  bool oscillation_detected = false;
  bool stagnation_detected = false;
  bool time_budget_exceeded = false;
  /// `cuda_ndt` or `cpu_ndt_omp`; used only for backend-specific supervision.
  std::string backend_name = "unknown";
  double fitness_score = std::numeric_limits<double>::infinity();
  bool pcl_fit_enabled = false;
  double pcl_fit_score = std::numeric_limits<double>::quiet_NaN();
  bool pcl_fit_score_complete = false;
  double pcl_fit_ms = 0.0;
  std::uint64_t pcl_fit_neighbor_found_count = 0;
  std::uint64_t pcl_fit_miss_count = 0;
  std::uint64_t pcl_fit_max_shell_hit_count = 0;
  std::size_t raw_fit_points = 0;
  std::size_t raw_fit_voxels = 0;
  std::size_t raw_fit_hash_capacity = 0;
  std::size_t raw_fit_persistent_bytes = 0;
  double transformation_probability = 0.0;
  std::size_t source_points = 0;
  std::size_t correspondences = 0;
  std::uint64_t optimizer_valid_pairs = 0;
  std::uint64_t optimizer_candidate_pairs = 0;
  double final_step_norm = std::numeric_limits<double>::quiet_NaN();
  double final_relative_objective_change = std::numeric_limits<double>::quiet_NaN();
  std::string backend_error;
  RegistrationDiagnostics diagnostics;
};

struct NdtOmpConfig
{
  /// pclomp DIRECT7 parameters; units are metres and radians where applicable.
  double resolution = 1.0;
  double step_size = 0.1;
  double transformation_epsilon = 0.01;
  int max_iterations = 30;
  int num_threads = 1;
};

struct CudaNdtConfig
{
  /// CUDA matcher configuration. Runtime production policy fixes the neighbor mode.
  double resolution = 1.0;
  double step_size = 0.1;
  double transformation_epsilon = 0.01;
  int max_iterations = 30;
  NdtNeighborMode neighbor_mode = NdtNeighborMode::DIRECT7;
  double neighbor_radius = 0.0;
  bool use_line_search = false;
  std::string line_search_mode = "more_thuente";
  int gll_window_size = 3;
  double zh_eta = 0.85;
  bool mahalanobis_gate_enabled = true;
  double mahalanobis_threshold_sq = 50.0;
  double relative_objective_epsilon = 1.0e-3;
  bool enable_debug = false;
  double covariance_scale = 1.0;
  bool enable_pcl_fit_score = false;
  int pcl_fit_max_shell = 3;
};

class NdtRegistration
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  explicit NdtRegistration(const NdtOmpConfig & config);
  explicit NdtRegistration(const CudaNdtConfig & config);
  ~NdtRegistration();

  NdtRegistration(const NdtRegistration &) = delete;
  NdtRegistration & operator=(const NdtRegistration &) = delete;
  NdtRegistration(NdtRegistration &&) noexcept;
  NdtRegistration & operator=(NdtRegistration &&) noexcept;

  /// Returns the immutable backend selected during construction/fallback.
  NdtBackend backend() const;
  /// Initializes backend-owned global target resources for the supplied map version.
  bool initializeGlobalTarget(
    const RegistrationPointCloudConstPtr & target, std::uint64_t version);
  /// Runs one registration using a PCD-map-frame initial guess.
  RegistrationResult align(const RegistrationInput & input);
  void updateConvergenceCriteria(double epsilon, int max_iterations);

private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace a2rl_lidar_ndt

#endif  // LIDAR_NDT_NDT_REGISTRATION_H_
