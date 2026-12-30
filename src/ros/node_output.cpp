#include <chrono>
#include <functional>
#include <utility>

#include "eskf_localizer/ros/eskf_node.hpp"

namespace eskf_localizer {

/** Internal first-order velocity predictor for rear tracking.
 *  Advance only from selected IMU and its aligned posterior; do not modify posterior.
 */
void EskfNode::publishC20Shadow(const ImuSample& imu, bool source_switched, const Estimate* formal, TrackingState state)
{

  const bool gap = shadow_last_imu_ns_ > 0 &&
      (imu.stamp_ns <= shadow_last_imu_ns_ || imu.stamp_ns - shadow_last_imu_ns_ > 50000000LL);
  const auto pose_epoch = estimator_->lastRelocalizedPose();
  const bool pose_reset = pose_epoch > 0 && pose_epoch != shadow_pose_epoch_ns_;
  shadow_last_imu_ns_ = imu.stamp_ns;
  shadow_pose_epoch_ns_ = pose_epoch;
  if (pose_reset) {
    d_begin_ = true;
  }
  Estimate posterior;
  if (!estimator_->outputAt(imu.stamp_ns, posterior)) {
    if (d_status_) reportD(imu.stamp_ns, RearTracker::BadInput);
    c20_shadow_->reset(Estimate{}, ImuSample{});
    return;
  }
  if (source_switched || gap || pose_reset || !c20_shadow_->ready()) {
    c20_shadow_->reset(posterior, imu);
  } else if (!c20_shadow_->advance(imu, posterior)) {
    if (d_status_) reportD(imu.stamp_ns, RearTracker::BadInput);
    c20_shadow_->reset(Estimate{}, ImuSample{});
    return;
  }
  if (!active_ || state == TrackingState::LOST) {
    if (d_status_ && d_.status != RearTracker::Inactive)
      reportD(imu.stamp_ns, RearTracker::Inactive);
    c20_shadow_->reset(posterior, imu);
    return;
  }
  if (d_status_ && formal) trackD(imu, *formal, posterior, source_switched, state);
}


void EskfNode::reportD(int64_t stamp, RearTracker::Status status, double residual, bool stale, TrackingState state)
{
  if (!stale) d_.status = status;
  if (status == RearTracker::Inactive) d_begin_ = true;
  diagnostic_msgs::msg::DiagnosticArray msg;
  msg.header.stamp = rclcpp::Time(stamp);
  auto& s = msg.status.emplace_back();
  s.name = "rear_tracker";
  s.hardware_id = "research";
  static constexpr const char* names[] = {"VALID", "BAD_INPUT", "GAP", "EXCESS", "INACTIVE"};
  const auto block = trust_.reason() ? trust_.reason() :
                     state == TrackingState::TRACKING ? nullptr : "TRACKING_UNAVAILABLE";
  const bool valid = !stale && status == RearTracker::Valid && !block;
  s.message = stale ? "DELIVERY_TIMEOUT" :
              status == RearTracker::Valid && block ? block : names[status];
  s.level = valid ? s.OK : s.ERROR;
  auto field = [&](const char* name, double value) {
    auto& kv = s.values.emplace_back();
    kv.key = name;
    kv.value = std::to_string(value);
  };
  field("valid", valid);
  field("status", stale ? 5 : status == RearTracker::Valid && block ? 6 : static_cast<int>(status));
  field("residual_m", residual);
  field("correction_x_m", d_.correction.x());
  field("correction_y_m", d_.correction.y());
  field("covariance_available", 0);
  d_status_->publish(msg);
}

void EskfNode::trackD(const ImuSample& imu, const Estimate& formal,
                      const Estimate& aligned, bool switched, TrackingState state)
{
  const auto t = imu.stamp_ns;
  const auto slot = formal.x.stamp_ns;
  Estimate shadow;
  ImuSample u;
  if (slot < t || slot - t > 50000000LL || !c20_shadow_->at(t, shadow, u)) {
    reportD(slot, RearTracker::BadInput);
    return;
  }
  const auto rear = [&](const Estimate& e) -> Eigen::Vector2d {
    return (e.x.p - e.x.R * imu_in_base_).head<2>();
  };
  auto update = [&](const Estimate& e, bool begin) {
    const auto& x = shadow.x;
    const Eigen::Vector3d v = x.v - x.R * ((u.omega - x.bg).cross(imu_in_base_));
    return d_.update(e.x.stamp_ns, begin, true, rear(e), v.head<2>(),
                     std::atan2(x.R(1, 0), x.R(0, 0)));
  };
  if (!d_begin_ && switched && slot - d_.last > 50000000LL && t > d_.last && t < slot)
    update(aligned, false);
  const int count = static_cast<int>(std::ceil((slot - t) * 1e-9 / .025));
  for (int i = 0; i < count; ++i) {
    if (!propagate(shadow, u, (slot - t) * 1e-9 / count, ImuNoise{})) {
      reportD(slot, RearTracker::BadInput);
      return;
    }
  }
  shadow.x.stamp_ns = slot;
  const auto status = update(formal, d_begin_);
  d_begin_ = false;
  d_input_ns_ = now().nanoseconds();
  reportD(slot, status, (rear(formal) - d_.p).norm(), false, state);
  if (status != RearTracker::Valid) return;
  shadow.x.p.head<2>() = d_.p + (shadow.x.R * imu_in_base_).head<2>();
  output_->publishD(shadow, u);
}

// A missed delivery deadline invalidates consumption immediately. It is not
// itself a gap in physical IMU time. Only a checked update can restore OK.
// Physical gaps and excess residuals remain latched by RearTracker.
void EskfNode::checkDDelivery(int64_t t)
{
  if (!d_status_ || d_.status != RearTracker::Valid) return;
  if (t < d_input_ns_) reportD(t, RearTracker::Gap);
  else if (t - d_input_ns_ > 50000000LL)
    reportD(t, RearTracker::Gap, -1., true);
}

/** @brief Create diagnostics publishers and the periodic status timer. */
void EskfNode::createPublishers()
{
  if (get_parameter("shadow.d_enabled").as_bool()) {
    d_status_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("shadow/D_health", 20);
    d_watchdog_ = create_wall_timer(std::chrono::milliseconds(10), [this] {
      std::lock_guard<std::mutex> lock(mutex_);
      checkDDelivery(now().nanoseconds());
    });
  }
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
    if (restart_reason_) {
      report.health.state = TrackingState::LOST;
      report.health.sensor_message = restart_reason_;
    }
    const auto modes = estimator_->modes();
    report.lidar_enabled = modes.use_lidar_pose;
    report.gnss_mode = modes.use_gnss;
    report.odometry_ns = output_->lastOdometryStamp();
    // Independent wall timer also supervises Raw-only deployments without IMU callbacks.
    if (active_ && !sim_paused && report.health.state == TrackingState::LOST)
      trust_.markLost(now_ns);
    const bool fresh = report.odometry_ns > 0 && report.odometry_ns <= now_ns &&
                       now_ns - report.odometry_ns <= 50000000LL;
    if (restart_reason_) report.output_block = restart_reason_;
    else if (trust_.reason()) report.output_block = trust_.reason();
    else if (!active_) report.output_block = "DISABLED";
    else if (!fresh || sim_paused) report.output_block = "DELIVERY_UNAVAILABLE";
    else if (report.health.state != TrackingState::TRACKING)
      report.output_block = "TRACKING_UNAVAILABLE";
    report.rewinds = clock_rewinds_;
    {
      std::lock_guard<std::mutex> queue_lock(imu_queue_mutex_);
      report.dropped_total = input_queue_dropped_total_;
    }
    const auto map = estimator_->mapHealth();
    report.full_map_ns = map.full_ns;
    report.map_rows = map.rows;
    report.forward_information = map.forward;
    report.lateral_information = map.lateral;
    report.map_heading = map.heading;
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
