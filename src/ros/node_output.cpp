#include <chrono>
#include <functional>
#include <utility>

#include "eskf_localizer/ros/eskf_node.hpp"

namespace eskf_localizer {

/** FA20 independent first-order 20ms feedback, zero-slot-delay B/C20 pair.
 *  Advance only from selected IMU and its aligned posterior; do not modify posterior.
 */
void EskfNode::publishC20Shadow(const ImuSample& imu, bool source_switched, const Estimate* formal)
{
  constexpr int64_t period_ns = 10000000LL;
  const bool gap = shadow_last_imu_ns_ > 0 &&
      (imu.stamp_ns <= shadow_last_imu_ns_ || imu.stamp_ns - shadow_last_imu_ns_ > 50000000LL);
  const auto pose_epoch = estimator_->lastRelocalizedPose();
  const bool pose_reset = pose_epoch > 0 && pose_epoch != shadow_pose_epoch_ns_;
  shadow_last_imu_ns_ = imu.stamp_ns;
  shadow_pose_epoch_ns_ = pose_epoch;
  if (pose_reset) d_begin_ = true;
  Estimate posterior;
  if (!estimator_->outputAt(imu.stamp_ns, posterior)) {
    if (d_status_) reportD(imu.stamp_ns, RearTracker::BadInput);
    c20_shadow_->reset(Estimate{}, ImuSample{});
    shadow_next_ns_ = 0;
    return;
  }
  if (source_switched || gap || pose_reset || !c20_shadow_->ready()) {
    c20_shadow_->reset(posterior, imu);
    shadow_next_ns_ = 0;
  } else if (!c20_shadow_->advance(imu, posterior)) {
    if (d_status_) reportD(imu.stamp_ns, RearTracker::BadInput);
    c20_shadow_->reset(Estimate{}, ImuSample{});
    shadow_next_ns_ = 0;
    return;
  }
  if (!active_ || trackingState(imu.stamp_ns) == TrackingState::LOST) {
    if (d_status_ && d_.status != RearTracker::Inactive)
      reportD(imu.stamp_ns, RearTracker::Inactive);
    c20_shadow_->reset(posterior, imu);
    shadow_next_ns_ = 0;
    return;
  }
  if (d_status_ && formal) trackD(imu, *formal, posterior, source_switched);
  if (!c20_shadow_->ready()) return;
  if (!shadow_next_ns_) shadow_next_ns_ = ((imu.stamp_ns + period_ns - 1) / period_ns) * period_ns;
  shadow_next_ns_ = c20_shadow_->reachableSlot(shadow_next_ns_, period_ns, false);
  while (shadow_next_ns_ <= imu.stamp_ns) {
    Estimate b, c;
    ImuSample b_imu, c_imu;
    if (!estimator_->outputAt(shadow_next_ns_, b, &b_imu) ||
        !c20_shadow_->at(shadow_next_ns_, c, c_imu)) break;
    output_->publishC20Shadow(b, b_imu, c, c_imu);
    shadow_next_ns_ += period_ns;
  }
}


void EskfNode::reportD(int64_t stamp, RearTracker::Status status, double residual, bool stale)
{
  if (!stale) d_.status = status;
  if (status == RearTracker::Inactive) d_begin_ = true;
  diagnostic_msgs::msg::DiagnosticArray msg;
  msg.header.stamp = rclcpp::Time(stamp);
  auto& s = msg.status.emplace_back();
  s.name = "rear_tracker";
  s.hardware_id = "research";
  static constexpr const char* names[] = {"VALID", "BAD_INPUT", "GAP", "EXCESS", "INACTIVE"};
  s.message = stale ? "DELIVERY_TIMEOUT" : names[status];
  s.level = status == RearTracker::Valid ? s.OK : s.ERROR;
  auto field = [&](const char* name, double value) {
    auto& kv = s.values.emplace_back();
    kv.key = name;
    kv.value = std::to_string(value);
  };
  field("valid", status == RearTracker::Valid);
  field("status", stale ? 5 : static_cast<int>(status));
  field("residual_m", residual);
  field("correction_x_m", d_.correction.x());
  field("correction_y_m", d_.correction.y());
  field("covariance_available", 0);
  d_status_->publish(msg);
}

void EskfNode::trackD(const ImuSample& imu, const Estimate& formal,
                      const Estimate& aligned, bool switched)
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
  if (get_parameter("shadow.local_enabled").as_bool()) {
    const auto& x = shadow.x;
    const Eigen::Vector3d w = u.omega - x.bg;
    const Eigen::Vector3d vb = x.R.transpose() * x.v - w.cross(imu_in_base_);
    const Eigen::Vector3d gb = formal.x.p - formal.x.R * imu_in_base_;
    if (local_.step(slot, gb, formal.x.R, vb, w)) {
      Estimate local = shadow, control = shadow;
      local.x.R = local_.R;
      local.x.p = local_.p + local.x.R * imu_in_base_;
      local.x.v = local.x.R * (vb + w.cross(imu_in_base_));
      const auto Z = so3Exp(Eigen::Vector3d(0., 0., local_.yaw_offset));
      control.x.R = Z * local.x.R;
      Eigen::Vector3d cp = local_.p;
      cp.head<2>() = LocalMotion::rot(local_.yaw_offset) * local_.p.head<2>() + local_.translation;
      control.x.p = cp + control.x.R * imu_in_base_;
      control.x.v = Z * local.x.v;
      output_->publishLocal(local, control, u);
      output_->publishMapOdom(slot, local_.exactMap(gb, formal.x.R));
      if (local_status_) {
        diagnostic_msgs::msg::DiagnosticArray msg;
        msg.header.stamp = rclcpp::Time(slot);
        auto& st = msg.status.emplace_back();
        st.name = "local_motion_research";
        const double residual = local_.residual(gb);
        const double local_gap = (gb - local_.p).head<2>().norm();
        const bool consistent = residual <= .30 && local_gap <= .30;
        st.level = consistent ? st.OK : st.ERROR;
        st.message = consistent ? "RELATIVE_ONLY" : "GLOBAL_DISAGREEMENT";
        auto& kv = st.values.emplace_back();
        kv.key = "global_disagreement_m";
        kv.value = std::to_string(residual);
        auto& cov = st.values.emplace_back();
        cov.key = "covariance_available";
        cov.value = "false";
        auto& gap = st.values.emplace_back();
        gap.key = "initial_frame_local_gap_m";
        gap.value = std::to_string(local_gap);
        local_status_->publish(msg);
      }
    }
  }
  const auto status = update(formal, d_begin_);
  d_begin_ = false;
  d_input_ns_ = now().nanoseconds();
  reportD(slot, status, (rear(formal) - d_.p).norm());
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
  if (get_parameter("shadow.local_enabled").as_bool())
    local_status_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("shadow/Local_health", 20);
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
    report.stationary = estimator_->stationaryStatus();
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
      const auto stationary = estimator_->stationaryStatus();
      if (stationary.enabled) {
        RCLCPP_INFO(get_logger(),
                    "Stationary state=%s sources=%d imu_fresh=%d imu_quiet=%d static_quiet=%d "
                    "zupt=%llu static_updates=%llu zupt_reject=%llu static_reject=%llu",
                    stationaryStateName(stationary.state), stationary.stop_sources,
                    stationary.imu_fresh ? 1 : 0, stationary.imu_quiet ? 1 : 0,
                    stationary.imu_static_quiet ? 1 : 0,
                    static_cast<unsigned long long>(stationary.zupt_applied),
                    static_cast<unsigned long long>(stationary.static_applied),
                    static_cast<unsigned long long>(stationary.zupt_rejected),
                    static_cast<unsigned long long>(stationary.static_rejected));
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
