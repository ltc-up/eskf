#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include "lidar_ndt/ndt_registration.h"
#include <thread>

namespace a2rl_lidar_ndt
{
struct RuntimeProfilingRecord
{
  std::int64_t sensor_stamp_ns = 0, seed_stamp_ns = 0, target_generation_stamp_ns = 0;
  std::uint64_t frame_id = 0, map_version = 0, queue_drop_total = 0, queue_drop_since_last = 0;
  std::size_t raw_points = 0, source_points = 0, target_points = 0;
  double seed_dt_ms = 0.0, input_interval_ms = 0.0, processed_interval_ms = 0.0;
  double seed_x = 0.0, seed_y = 0.0, seed_z = 0.0, seed_roll = 0.0, seed_pitch = 0.0, seed_yaw = 0.0;
  double target_center_x = 0.0, target_center_y = 0.0, target_center_z = 0.0, target_age_ms = 0.0;
  double ndt_x = 0.0, ndt_y = 0.0, ndt_z = 0.0, ndt_roll = 0.0, ndt_pitch = 0.0, ndt_yaw = 0.0;
  double corr_body_x = 0.0, corr_body_y = 0.0, corr_body_z = 0.0, corr_roll = 0.0, corr_pitch = 0.0, corr_yaw = 0.0;
  double fitness_score = 0.0, match_score = 0.0, transformation_probability = 0.0;
  bool pcl_fit_enabled = false, pcl_fit_score_complete = false;
  double pcl_fit_score = 0.0, pcl_fit_ms = 0.0;
  std::uint64_t pcl_fit_neighbor_found_count = 0, pcl_fit_miss_count = 0,
    pcl_fit_max_shell_hit_count = 0;
  std::size_t raw_fit_points = 0, raw_fit_voxels = 0, raw_fit_hash_capacity = 0,
    raw_fit_persistent_bytes = 0;
  int iterations = 0; bool converged = false, success = false, measurement_valid = false;
  double preprocess_ms = 0.0, align_ms = 0.0, matching_total_ms = 0.0;
  double cov_x = 0.0, cov_y = 0.0, cov_z = 0.0, cov_roll = 0.0, cov_pitch = 0.0, cov_yaw = 0.0;
  std::string backend, seed_source, target_shape, exit_reason;
  RegistrationDiagnostics registration;
  std::size_t correspondences = 0;
};

class RuntimeProfilingWriter
{
public:
  RuntimeProfilingWriter() = default;
  ~RuntimeProfilingWriter();
  void start(const std::string & directory, bool enabled);
  void stop();
  void enqueue(RuntimeProfilingRecord record) noexcept;
  std::uint64_t droppedRecords() const noexcept { return dropped_.load(); }
private:
  void run();
  std::atomic<bool> enabled_{false}, stopping_{false};
  std::atomic<std::uint64_t> dropped_{0};
  std::mutex mutex_; std::condition_variable cv_;
  std::deque<RuntimeProfilingRecord> queue_;
  std::thread writer_; std::string directory_;
};
}  // namespace a2rl_lidar_ndt
