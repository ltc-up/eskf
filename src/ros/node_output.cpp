#include <chrono>
#include <functional>
#include <utility>

#include "eskf_localizer/ros/eskf_node.hpp"

namespace eskf_localizer {

/** @brief Create diagnostics publishers and the periodic status timer. */
void EskfNode::createPublishers()
{
  state_pub_ = create_publisher<std_msgs::msg::String>("/eskf_state", 10);
  diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("diagnostics", 10);
  diagnostics_ = std::make_unique<Diagnostics>(get_logger(), state_pub_, diag_pub_);
  status_timer_ =
      create_wall_timer(std::chrono::milliseconds(100), std::bind(&EskfNode::runStatusTick, this));
}

/** @brief Advance lifecycle state independently of whether diagnostics are published. */
void EskfNode::runStatusTick()
{
  DiagnosticsInput report;
  const auto stamp = now();
  const int64_t now_ns = stamp.nanoseconds();
  const auto steady_now = std::chrono::steady_clock::now();
  report.stamp = stamp;
  report.now_ns = now_ns;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    logInitializationReport();
    if (activation_requested_) {
      tryActivate();
    }
    const bool sim_paused = updateSimulationClockState(now_ns, steady_now);
    const auto active_elapsed = activeElapsedNs(now_ns, steady_now);
    report.health = estimator_->status(now_ns,
                                       steady_now,
                                       active_,
                                       active_elapsed,
                                       sim_paused,
                                       use_legacy_wheel_twist_.load(),
                                       plannerTrajectory(now_ns),
                                       planner_s_,
                                       activation_requested_,
                                       activation_wait_reason_);
    const auto modes = estimator_->modes();
    report.lidar_enabled = modes.use_lidar_pose;
    report.gnss_mode = modes.use_gnss;
    report.odometry_ns = output_->lastOdometryStamp();
    report.rewinds = clock_rewinds_;
    {
      std::lock_guard<std::mutex> queue_lock(imu_queue_mutex_);
      report.dropped_total = input_queue_dropped_total_;
    }
    report.lidar_policy_phase =
        lidar_preserve_invalid_
            ? LidarObservationManager::name(estimator_->lidarObservationPhaseAt(now_ns))
            : "LEGACY";
    report.lidar_recovery_requested = estimator_->lidarObservationState().recovery_requested;
    report.summary_ready = last_diagnostics_summary_.time_since_epoch().count() == 0 ||
                           steady_now - last_diagnostics_summary_ >= std::chrono::seconds(1);
    if (report.summary_ready) {
      last_diagnostics_summary_ = steady_now;
      const auto rear = estimator_->rearStatus();
      if (rear.imu) {
        RCLCPP_INFO(get_logger(), "Rear NHC applied=%llu reason=%d last_ns=%lld",
                    static_cast<unsigned long long>(rear.applied), int(rear.reason),
                    static_cast<long long>(rear.last));
      }
      report.lidar_fused = std::exchange(lidar_fused_window_, 0);
      report.lidar_rejected = std::exchange(lidar_rejected_window_, 0);
      report.lidar_deferred = std::exchange(lidar_deferred_window_, 0);
      report.lidar_reject_reasons.swap(lidar_reject_reasons_window_);
      report.lidar_covariance_stamp_ns = estimator_->fusion().lidar_stamp_ns;
      report.lidar_covariance = {estimator_->fusion().lidar_covariance.x(),
                                 estimator_->fusion().lidar_covariance.y(),
                                 estimator_->fusion().lidar_covariance.z()};
      report.lidar_nis = estimator_->fusion().lidar_nis;
      report.replay_max_ms = std::exchange(max_replay_elapsed_ms_window_, 0.0);
      std::lock_guard<std::mutex> queue_lock(imu_queue_mutex_);
      report.imu_received = std::exchange(imu_receive_count_window_, 0);
      report.imu_dropped = std::exchange(imu_queue_dropped_window_, 0);
      report.input_dropped = std::exchange(input_queue_dropped_window_, 0);
      report.queue_max_depth = std::exchange(max_imu_queue_depth_window_, imu_queue_.size());
      report.receive_gap_ms = std::exchange(max_imu_receive_gap_ms_window_, 0.0);
      report.queue_wait_ms = std::exchange(max_imu_queue_wait_ms_window_, 0.0);
      report.input_wait_ms = std::exchange(max_input_queue_wait_ms_window_, 0.0);
      if (!imu_queue_.empty()) {
        report.oldest_input_ms =
            std::chrono::duration<double, std::milli>(steady_now - imu_queue_.front().received)
                .count();
      }
    }
  }
  diagnostics_->publish(report);
}

} // namespace eskf_localizer
