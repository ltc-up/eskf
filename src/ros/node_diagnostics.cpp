#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <limits>
#include <sstream>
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
    std::optional<LidarEntryDiagnostic> entry;
    if (const auto& z_key = std::get<LidarPoseMeasurement>(event.data);
        z_key.observation_id != 0) {
      const auto it = lidar_entry_diag_.find(z_key.observation_id);
      if (it != lidar_entry_diag_.end()) {
        entry = it->second;
        lidar_entry_diag_.erase(it);
      }
    }
    if (lidar_observation_pub_) {
      const auto& z = std::get<LidarPoseMeasurement>(event.data);
      const auto& u = result.update;
      diagnostic_msgs::msg::DiagnosticArray array;
      array.header.stamp = rclcpp::Time(z.stamp_ns);
      array.header.frame_id = z.frame_id;
      diagnostic_msgs::msg::DiagnosticStatus status;
      status.name = "eskf_localizer/lidar_observation";
      status.hardware_id = z.backend;
      status.level = completed.fused ? 0 : 1;
      status.message = result.reason;
      const auto put = [&](const std::string& key, const std::string& value) {
        diagnostic_msgs::msg::KeyValue kv;
        kv.key = key;
        kv.value = value;
        status.values.push_back(kv);
      };
      const auto matrix = [&](const std::string& key, const auto& value) {
        std::ostringstream text;
        text << std::setprecision(17) << value;
        put(key, text.str());
      };
      put("observation_id", std::to_string(z.observation_id));
      put("event_id", std::to_string(event.id));
      put("header_ns", std::to_string(z.stamp_ns));
      put("backend", z.backend);
      put("quality", u.quality);
      put("quality_reason", u.quality_reason);
      put("matcher_valid",
          z.matcher_valid ? (*z.matcher_valid ? "true" : "false")
                          : (entry && entry->metadata_available
                                 ? (entry->metadata.measurement_valid ? "true" : "false")
                                 : "missing"));
      put("converged",
          z.converged ? (*z.converged ? "true" : "false")
                      : (entry && entry->metadata_available
                             ? (entry->metadata.converged ? "true" : "false")
                             : "missing"));
      put("fitness",
          z.fitness ? std::to_string(*z.fitness)
                    : (entry && entry->metadata_available
                           ? std::to_string(entry->metadata.fitness_score)
                           : "missing"));
      put("match_score", z.match_score ? std::to_string(*z.match_score) : "missing");
      put("correspondences", z.correspondences ? std::to_string(*z.correspondences) : "missing");
      put("coverage", z.coverage ? std::to_string(*z.coverage) : "missing");
      put("inlier_ratio", z.inlier_ratio ? std::to_string(*z.inlier_ratio) : "missing");
      put("fusion_state", u.fusion_state);
      put("recovery_requested", u.recovery_requested ? "true" : "false");
      put("dimension", std::to_string(u.observation_dimension));
      put("nis", std::to_string(u.nis));
      put("raw_nis", std::to_string(u.raw_model_nis));
      put("reference_statistic", std::to_string(u.raw_nis));
      put("reference_gate_statistic", std::to_string(u.raw_nis));
      put("counterfactual_full6d_reference_nis", std::to_string(u.full_reference_nis));
      put("counterfactual_full6d_physical_gate", u.full_physical_gate_pass ? "pass" : "reject");
      put("downweighted_nis", std::to_string(u.nis));
      put("inflation_multiplier", std::to_string(u.inflation_multiplier));
      put("stationary_ndt_horizontal_variance_scale",
          std::to_string(u.stationary_ndt_horizontal_variance_scale));
      put("forward_information", std::to_string(u.forward_information));
      put("lateral_information", std::to_string(u.lateral_information));
      put("stationary_ndt_scale_mode", u.stationary_ndt_scale_mode);
      put("stationary_state_at_observation", u.stationary_state_at_observation);
      put("robust_applied", u.robust_applied ? "true" : "false");
      put("monitor_statistic", std::to_string(u.monitor_statistic));
      put("monitor_faulted", u.monitor_faulted ? "true" : "false");
      put("acceptance_reason",
          u.accepted && u.robust_applied ? "ACCEPT_ROBUST_INFLATION" : u.reason);
      const bool xyz_yaw_axes =
          z.horizontal_yaw_only ||
          (u.observation_dimension == 4 && u.reliable_projection.rows() == 4 &&
           u.reliable_projection.cols() == 6 &&
           u.reliable_projection.isApprox(LidarPoseObservation::xyzYawProjection(), 1e-12));
      if (u.stationary_ndt_scale_mode == "horizontal_projection" ||
          u.stationary_ndt_scale_mode == "directional_projection") {
        put("reference_semantics", "fixed_6d_reference");
        put("residual_axes", u.observation_dimension == 4 ?
            "map_z_m,so3_rad" : "forward_m,map_z_m,so3_rad");
      } else if (u.observation_dimension == 5 && u.reliable_projection.cols() == 6 &&
          u.reliable_projection.rows() == 5 && u.reliable_projection(4, 5) == 1. &&
          (u.reliable_projection(3, 3) == 1. || u.reliable_projection(3, 4) == 1.)) {
        const bool roll = u.reliable_projection(3, 3) == 1.;
        put("reference_semantics", roll ? "fixed_xyz_roll_yaw" : "fixed_xyz_pitch_yaw");
        put("residual_axes", roll ? "map_position_m,zyx_roll_yaw_rad"
                                  : "map_position_m,zyx_pitch_yaw_rad");
      } else {
        put("reference_semantics",
            u.observation_dimension == 6
                ? "fixed_6d_reference"
                : (xyz_yaw_axes ? "fixed_xyz_yaw_reference"
                                : "projected_subspace_reference"));
        put("residual_axes",
            xyz_yaw_axes ? "map_position_m,map_horizontal_yaw_rad"
                         : "map_position_m,prior_body_right_attitude_rad");
      }
      matrix("input_covariance", u.input_measurement_covariance);
      matrix("base_R", u.base_measurement_covariance);
      matrix("update_R", u.measurement_covariance);
      matrix("reference_R", u.gate_measurement_covariance);
      matrix("projection", u.reliable_projection);
      matrix("raw_innovation", u.raw_innovation);
      matrix("kalman_gain", u.kalman_gain);
      if (u.prior_state_covariance.size() != 0) {
        matrix("prior_state_covariance", u.prior_state_covariance);
        matrix("observation_jacobian", u.observation_jacobian);
        matrix("innovation_covariance", u.innovation_covariance);
      }
      matrix("header_joseph_dp_map", u.position_correction);
      matrix("header_joseph_dp_body", u.body_position_correction);
      put("frontier_before_ns", std::to_string(completed.frontier_before_ns));
      put("frontier_after_ns", std::to_string(completed.current.x.stamp_ns));
      if (completed.has_trace_before) {
        matrix("frontier_delta_including_propagation_and_replay",
               completed.current.x.p - completed.p_before);
      }
      if (entry) {
        const auto number = [](double value) {
          if (!std::isfinite(value)) {
            return std::string("missing");
          }
          std::ostringstream text;
          text << std::setprecision(9) << value;
          return text.str();
        };
        put("metadata_status", entry->metadata_status);
        put("metadata_available", entry->metadata_available ? "true" : "false");
        if (entry->metadata_available) {
          const auto& meta = entry->metadata;
          put("iterations", number(meta.iterations));
          put("corr_body_x", number(meta.corr_body_x));
          put("corr_body_y", number(meta.corr_body_y));
          put("corr_body_z", number(meta.corr_body_z));
          put("corr_body_xy_norm_m", number(meta.corrBodyXYNorm()));
          put("profile_fitness_score", number(meta.fitness_score));
          put("seed_dt_ms", number(meta.seed_dt_ms));
          put("matching_total_ms", number(meta.matching_total_ms));
          put("profile_measurement_valid", meta.measurement_valid ? "true" : "false");
          put("profile_converged", meta.converged ? "true" : "false");
        } else {
          for (const char* key : {"iterations", "corr_body_x", "corr_body_y", "corr_body_z",
                                  "corr_body_xy_norm_m", "profile_fitness_score", "seed_dt_ms",
                                  "matching_total_ms"}) {
            put(key, "missing");
          }
        }
        put("ndt_stuck_gate", entry->gate_status);
        put("ndt_stuck_suspect", entry->stuck_suspect ? "true" : "false");
        put("stuck_gate_evaluated", entry->gate_evaluated ? "true" : "false");
        put("stuck_gate_high_speed_valid", entry->high_speed_valid ? "true" : "false");
        put("stuck_gate_history_size", std::to_string(entry->history_size));
        put("stuck_gate_residual_m", number(entry->residual_m));
        put("stuck_gate_median_offset_x_m", number(entry->median_offset_x_m));
        put("stuck_gate_median_offset_y_m", number(entry->median_offset_y_m));
        put("stuck_gate_offset_x_m", number(entry->offset_x_m));
        put("stuck_gate_offset_y_m", number(entry->offset_y_m));
        put("stuck_gate_speed_mps", number(entry->speed_mps));
        put("stuck_gate_iterations", number(entry->iterations));
        put("stuck_gate_corr_xy_m", number(entry->corr_xy_m));
      }
      array.status.push_back(std::move(status));
      lidar_observation_pub_->publish(array);
    }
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
