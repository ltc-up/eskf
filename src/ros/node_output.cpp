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

/** Generate candidate slots from committed IMU Header time; no wall-clock prediction. */
void EskfNode::publishScheduledCandidate(const ImuSample& imu, bool source_switched)
{
  if (output_mode_ == 'A' || !estimator_->initialized()) {
    return;
  }
  constexpr int64_t period_ns = 10000000LL;
  Estimate posterior;
  const auto current = estimator_->current();
  const int64_t pose_epoch_ns = estimator_->lastRelocalizedPose();
  const bool pose_epoch_reset = pose_epoch_ns > 0 && pose_epoch_ns != last_candidate_pose_epoch_ns_;
  last_candidate_pose_epoch_ns_ = pose_epoch_ns;
  const bool input_epoch_reset =
      last_candidate_imu_ns_ > 0 && (imu.stamp_ns <= last_candidate_imu_ns_ ||
                                     imu.stamp_ns - last_candidate_imu_ns_ > 50000000LL);
  last_candidate_imu_ns_ = imu.stamp_ns;
  if (output_predictor_) {
    if (current.x.stamp_ns == imu.stamp_ns) {
      posterior = current;
    } else if (!estimator_->outputAt(imu.stamp_ns, posterior)) {
      output_predictor_->reset(Estimate{}, ImuSample{});
      next_output_ns_ = 0;
      return;
    }
    if (source_switched || input_epoch_reset || pose_epoch_reset || !output_predictor_->ready()) {
      output_predictor_->reset(posterior, imu);
      next_output_ns_ = 0;
    } else if (!output_predictor_->advance(imu, posterior)) {
      output_predictor_->reset(Estimate{}, ImuSample{});
      next_output_ns_ = 0;
    }
    if (!output_predictor_->ready()) {
      return;
    }
  } else if (source_switched || input_epoch_reset || pose_epoch_reset) {
    next_output_ns_ = 0;
  }
  if (output_mode_ == 'X' || output_mode_ == 'Y' || output_mode_ == 'Z') {
    if (current.x.stamp_ns == imu.stamp_ns) {
      posterior = current;
    } else if (!estimator_->outputAt(imu.stamp_ns, posterior)) {
      for (auto& predictor : comparison_predictors_) {
        if (predictor) {
          predictor->reset(Estimate{}, ImuSample{});
        }
      }
      if (joint_comparison_predictor_) {
        joint_comparison_predictor_->reset(Estimate{}, ImuSample{});
      }
      comparison_next_ns_.fill(0);
      return;
    }
    if (source_switched || input_epoch_reset || pose_epoch_reset) {
      for (auto& predictor : comparison_predictors_) {
        if (predictor) {
          predictor->reset(posterior, imu);
        }
      }
      if (joint_comparison_predictor_) {
        joint_comparison_predictor_->reset(posterior, imu);
      }
      comparison_next_ns_.fill(0);
    } else {
      for (auto& predictor : comparison_predictors_) {
        if (predictor && !predictor->advance(imu, posterior)) {
          predictor->reset(Estimate{}, ImuSample{});
        }
      }
      if (joint_comparison_predictor_ && !joint_comparison_predictor_->advance(imu, posterior)) {
        joint_comparison_predictor_->reset(Estimate{}, ImuSample{});
      }
    }
    if (trackingState(imu.stamp_ns) == TrackingState::LOST) {
      for (auto& predictor : comparison_predictors_) {
        if (predictor) {
          predictor->reset(posterior, imu);
        }
      }
      if (joint_comparison_predictor_) {
        joint_comparison_predictor_->reset(posterior, imu);
      }
      comparison_next_ns_.fill(0);
      return;
    }
    publishComparisonCandidates(imu, source_switched || input_epoch_reset || pose_epoch_reset);
    return;
  }
  if (trackingState(imu.stamp_ns) == TrackingState::LOST) {
    if (output_predictor_) {
      output_predictor_->reset(posterior, imu);
    }
    next_output_ns_ = 0;
    return;
  }
  if (next_output_ns_ == 0) {
    next_output_ns_ = ((imu.stamp_ns + period_ns - 1) / period_ns) * period_ns;
  }
  // One old slot may have become unreachable after a source gap or replay reset.
  if (imu.stamp_ns - next_output_ns_ > 50000000LL) {
    next_output_ns_ = ((imu.stamp_ns + period_ns - 1) / period_ns) * period_ns;
  }
  if (output_predictor_) {
    next_output_ns_ = output_predictor_->reachableSlot(next_output_ns_, period_ns, false);
  }
  // Hold one output period so events with the same Header can reach the
  // compute queue before this slot is published. Late replay never republishes.
  while (next_output_ns_ <= imu.stamp_ns - period_ns) {
    Estimate candidate;
    ImuSample held;
    if (output_mode_ == 'B') {
      if (!estimator_->outputAt(next_output_ns_, candidate, &held)) {
        break;
      }
    } else if (!output_predictor_->at(next_output_ns_, candidate, held)) {
      break;
    }
    output_->publishCandidate(candidate, held, output_mode_ == 'B');
    const auto error =
        output_predictor_ ? output_predictor_->error() : OutputPredictor::TrackingError{};
    RCLCPP_DEBUG_THROTTLE(get_logger(),
                          *get_clock(),
                          1000,
                          "ESKF output mode=%c stamp_ns=%ld frontier_ns=%ld err_p_m=%.4f "
                          "err_v_mps=%.4f err_R_rad=%.4f correction_p_m=%.4f correction_R_rad=%.4f",
                          output_mode_,
                          static_cast<long>(next_output_ns_),
                          static_cast<long>(current.x.stamp_ns),
                          error.position_m,
                          error.velocity_m_s,
                          error.attitude_rad,
                          error.correction_position_m,
                          error.correction_attitude_rad);
    next_output_ns_ += period_ns;
  }
}

void EskfNode::publishComparisonCandidates(const ImuSample& imu, bool reset_epoch)
{
  constexpr int64_t period_ns = 10000000LL;
  constexpr int64_t delayed_ns = 10000000LL;
  const std::array<size_t, 3> ab4_streams{0, 2, 4};
  const std::array<size_t, 4> abcd_streams{0, 2, 4, 10};
  if (reset_epoch) {
    comparison_next_ns_.fill(0);
  }
  const int64_t first_slot = ((imu.stamp_ns + period_ns - 1) / period_ns) * period_ns;
  if (output_mode_ == 'Y' || output_mode_ == 'Z') {
    for (const auto stream : ab4_streams) {
      if (comparison_next_ns_[stream] == 0) {
        comparison_next_ns_[stream] = first_slot;
      }
    }
    if (output_mode_ == 'Z' && comparison_next_ns_[10] == 0) {
      comparison_next_ns_[10] = first_slot;
    }
  } else {
    for (auto& next : comparison_next_ns_) {
      if (next == 0) {
        next = first_slot;
      }
    }
  }
  const auto publish_stream = [this, &imu, period_ns, delayed_ns](size_t stream) {
    const bool is_c = stream >= 2;
    const bool delayed = (stream % 2) == 1;
    const int64_t delay_ns = delayed ? delayed_ns : 0;
    auto& next = comparison_next_ns_[stream];
    if (is_c) {
      const auto& predictor = stream == 10 ? joint_comparison_predictor_
                                           : comparison_predictors_[(stream - 2) / 2];
      if (!predictor || !predictor->ready()) {
        return;
      }
      next = predictor->reachableSlot(next, period_ns, delayed);
    }
    while (next <= imu.stamp_ns - delay_ns) {
      Estimate candidate;
      ImuSample held;
      if (stream == 10) {
        if (!joint_comparison_predictor_ ||
            !joint_comparison_predictor_->at(next, candidate, held)) {
          break;
        }
      } else if (!is_c) {
        if (!estimator_->outputAt(next, candidate, &held)) {
          break;
        }
      } else if (delayed) {
        Estimate final_posterior;
        if (!estimator_->outputAt(next, final_posterior, &held) ||
            !comparison_predictors_[(stream - 2) / 2]->correctedAt(
                next, final_posterior, candidate, held)) {
          break;
        }
      } else if (!comparison_predictors_[(stream - 2) / 2]->at(next, candidate, held)) {
        break;
      }
      output_->publishComparisonCandidate(stream, candidate, held, !is_c);
      next += period_ns;
    }
  };
  if (output_mode_ == 'Y') {
    for (const auto stream : ab4_streams) {
      publish_stream(stream);
    }
  } else if (output_mode_ == 'Z') {
    for (const auto stream : abcd_streams) {
      publish_stream(stream);
    }
  } else {
    for (size_t stream = 0; stream < comparison_next_ns_.size(); ++stream) {
      publish_stream(stream);
    }
  }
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
                                       planner_traj_,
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
    recordResearchState(now_ns, steady_now);
    report.lidar_policy_phase =
        lidar_preserve_invalid_
            ? LidarObservationManager::name(estimator_->lidarObservationPhaseAt(now_ns))
            : "LEGACY";
    report.lidar_recovery_requested = estimator_->lidarObservationState().recovery_requested;
    report.summary_ready = last_diagnostics_summary_.time_since_epoch().count() == 0 ||
                           steady_now - last_diagnostics_summary_ >= std::chrono::seconds(1);
    if (report.summary_ready) {
      last_diagnostics_summary_ = steady_now;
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
