#include <utility>

#include "eskf_localizer/ros/eskf_node.hpp"

namespace eskf_localizer {

/** @brief Emit one event-level record per initialization decision. */
void EskfNode::logInitializationReport()
{
  const auto& report = estimator_->initializationReport();
  if (report.serial == 0 || report.serial == last_init_report_serial_) {
    return;
  }
  last_init_report_serial_ = report.serial;
  if (!report.accepted) {
    RCLCPP_ERROR(get_logger(),
                 "ESKF_INITIALIZATION_REJECTED reason=%s pose_header_ns=%ld pose_age_ms=%.1f",
                 report.rejection.c_str(),
                 static_cast<long>(report.pose_stamp_ns),
                 report.pose_age_ns * 1e-6);
    return;
  }
  RCLCPP_INFO(get_logger(),
              "ESKF_INITIALIZED pose_header_ns=%ld state_stamp_ns=%ld pose_age_ms=%.1f "
              "repropagated=%d aligned=%d seed=%s seed_vx=%.2f",
              static_cast<long>(report.pose_stamp_ns),
              static_cast<long>(report.state_stamp_ns),
              report.pose_age_ns * 1e-6,
              report.repropagated ? 1 : 0,
              report.aligned ? 1 : 0,
              report.seed_source.c_str(),
              report.seed_vx);
}

/** @brief Update aggregate/source diagnostics and publish after accepted filter events. */
void EskfNode::recordEventResult(const StateEstimator::CompletedEvent& completed)
{
  const auto& event = completed.event;
  const auto& source = completed.source;
  const auto& result = completed.result;
  if (source == "GNSS") {
    RCLCPP_INFO(get_logger(),
                "GNSS target_ns=%ld fused=%d reason=%s nis=%.6f limit=%.6f",
                event.stamp_ns, completed.fused, result.reason.c_str(),
                result.update.nis, result.update.nis_limit);
  }
  if (source == "LIDAR") {
    logLidarEvent(completed.fused, result.reason);
  }
  if (completed.imu_gap) {
    RCLCPP_WARN_THROTTLE(get_logger(),
                         *get_clock(),
                         1000,
                         "IMU replay gap: incoming=%ld current=%ld delta_ms=%.3f",
                         static_cast<long>(event.stamp_ns),
                         static_cast<long>(completed.current.x.stamp_ns),
                         (event.stamp_ns - completed.current.x.stamp_ns) * 1e-6);
  }
  if (completed.publish_estimate && !formal_100hz_) {
    output_->publishEstimate(completed.current, completed.current_imu);
  }
}

/** @brief Accumulate one final LiDAR event outcome for the one-second production summary. */
void EskfNode::logLidarEvent(bool fused, const std::string& reason)
{
  if (fused) {
    ++lidar_fused_window_;
  } else {
    ++lidar_rejected_window_;
    ++lidar_reject_reasons_window_[reason.empty() ? "UNKNOWN" : reason];
  }
}

} // namespace eskf_localizer
