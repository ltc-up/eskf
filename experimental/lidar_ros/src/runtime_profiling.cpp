#include "lidar_ndt/runtime_profiling.h"

#include <chrono>
#include <fstream>
#include <utility>

namespace a2rl_lidar_ndt
{
RuntimeProfilingWriter::~RuntimeProfilingWriter()
{
  stop();
}

void RuntimeProfilingWriter::start(const std::string & directory, bool enabled)
{
  if (!enabled) {
    return;
  }
  directory_ = directory;
  stopping_ = false;
  enabled_ = true;
  writer_ = std::thread(&RuntimeProfilingWriter::run, this);
}

void RuntimeProfilingWriter::stop()
{
  if (!enabled_.exchange(false)) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  cv_.notify_all();
  if (writer_.joinable()) {
    writer_.join();
  }
}

void RuntimeProfilingWriter::enqueue(RuntimeProfilingRecord record) noexcept
{
  if (!enabled_) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (queue_.size() >= 4096) {
    ++dropped_;
    return;
  }
  queue_.emplace_back(std::move(record));
  cv_.notify_one();
}

void RuntimeProfilingWriter::run()
{
  const auto now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::ofstream out(
    directory_ + "/lidar_ndt_runtime_profiling_" + std::to_string(now) + ".csv");
  out <<
    "sensor_stamp_ns,frame_id,backend,raw_points,source_points,input_interval_ms,"
    "processed_interval_ms,queue_drop_total,queue_drop_since_last,seed_source,"
    "seed_stamp_ns,seed_dt_ms,seed_x,seed_y,seed_z,seed_roll,seed_pitch,seed_yaw,map_version,"
    "target_points,target_generation_stamp_ns,target_age_ms,target_center_x,target_center_y,"
    "target_center_z,target_shape,converged,success,measurement_valid,exit_reason,fitness_score,"
    "match_score,pcl_fit_enabled,pcl_fit_score,pcl_fit_score_complete,pcl_fit_ms,"
    "pcl_fit_neighbor_found_count,pcl_fit_miss_count,pcl_fit_max_shell_hit_count,raw_fit_points,"
    "raw_fit_voxels,raw_fit_hash_capacity,raw_fit_persistent_bytes,transformation_probability,"
    "iterations,ndt_x,ndt_y,ndt_z,ndt_roll,ndt_pitch,ndt_yaw,corr_body_x,corr_body_y,"
    "corr_body_z,corr_roll,corr_pitch,corr_yaw,preprocess_ms,align_ms,matching_total_ms,"
    "cov_x,cov_y,cov_z,cov_roll,cov_pitch,cov_yaw,profiling_dropped_records,source_tree_ms,source_covariance_ms,target_build_ms,target_tree_ms,target_covariance_ms,optimization_ms,h2d_ms,gpu_elapsed_ms,synchronize_ms,correspondences,correspondence_ratio,target_cache_hit,raw_score_kind\n";

  for (;;) {
    RuntimeProfilingRecord record;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait(lock, [&] {return stopping_ || !queue_.empty();});
      if (queue_.empty() && stopping_) {
        break;
      }
      record = std::move(queue_.front());
      queue_.pop_front();
    }
    out << record.sensor_stamp_ns << ',' << record.frame_id << ',' << record.backend << ','
        << record.raw_points << ',' << record.source_points << ',' << record.input_interval_ms << ','
        << record.processed_interval_ms << ',' << record.queue_drop_total << ','
        << record.queue_drop_since_last << ',' << record.seed_source
        << ',' << record.seed_stamp_ns << ',' << record.seed_dt_ms << ',' << record.seed_x << ','
        << record.seed_y << ',' << record.seed_z << ',' << record.seed_roll << ','
        << record.seed_pitch << ',' << record.seed_yaw << ',' << record.map_version << ','
        << record.target_points << ',' << record.target_generation_stamp_ns << ','
        << record.target_age_ms << ',' << record.target_center_x << ',' << record.target_center_y
        << ',' << record.target_center_z << ',' << record.target_shape << ',' << record.converged
        << ',' << record.success << ',' << record.measurement_valid << ',' << record.exit_reason
        << ',' << record.fitness_score << ',' << record.match_score << ',' << record.pcl_fit_enabled
        << ',' << record.pcl_fit_score << ',' << record.pcl_fit_score_complete << ','
        << record.pcl_fit_ms << ',' << record.pcl_fit_neighbor_found_count << ','
        << record.pcl_fit_miss_count << ',' << record.pcl_fit_max_shell_hit_count << ','
        << record.raw_fit_points << ',' << record.raw_fit_voxels << ','
        << record.raw_fit_hash_capacity << ',' << record.raw_fit_persistent_bytes << ','
        << record.transformation_probability << ',' << record.iterations << ',' << record.ndt_x
        << ',' << record.ndt_y << ',' << record.ndt_z << ',' << record.ndt_roll << ','
        << record.ndt_pitch << ',' << record.ndt_yaw << ',' << record.corr_body_x << ','
        << record.corr_body_y << ',' << record.corr_body_z << ',' << record.corr_roll << ','
        << record.corr_pitch << ',' << record.corr_yaw << ',' << record.preprocess_ms << ','
        << record.align_ms << ',' << record.matching_total_ms << ','
        << record.cov_x << ',' << record.cov_y << ',' << record.cov_z << ',' << record.cov_roll
        << ',' << record.cov_pitch << ',' << record.cov_yaw << ',' << dropped_.load()
        << ',' << record.registration.source_tree_ms << ',' << record.registration.source_covariance_ms
        << ',' << record.registration.target_build_ms << ',' << record.registration.target_tree_ms
        << ',' << record.registration.target_covariance_ms << ',' << record.registration.optimization_ms
        << ',' << record.registration.h2d_ms << ',' << record.registration.gpu_elapsed_ms
        << ',' << record.registration.synchronize_ms << ',' << record.correspondences
        << ',' << record.registration.correspondence_ratio << ',' << record.registration.target_cache_hit
        << ',' << record.registration.raw_score_kind << '\n';
  }
  out.flush();
}
}  // namespace a2rl_lidar_ndt
