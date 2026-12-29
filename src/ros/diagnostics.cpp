#include "eskf_localizer/ros/diagnostics.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

namespace eskf_localizer {

namespace {
const char* color(const std::string& state)
{
  if (state == "TRACKING" || state == "ACTIVE" || state == "RX") {
    return "\033[32m";
  }
  if (state == "DEGRADED" || state == "WAIT" || state == "WARN" || state == "PAUSED" ||
      state == "STANDBY") {
    return "\033[33m";
  }
  if (state == "LOST" || state == "INVALID" || state == "NO_RX" || state == "STALE") {
    return "\033[31m";
  }
  return "\033[90m";
}

std::string tagged(const char* label, const std::string& state)
{
  return std::string(color(state)) + label + "=" + state + "\033[0m";
}

void value(diagnostic_msgs::msg::DiagnosticStatus& status, const char* key, const std::string& text)
{
  diagnostic_msgs::msg::KeyValue kv;
  kv.key = key;
  kv.value = text;
  status.values.push_back(std::move(kv));
}
} // namespace

Diagnostics::Diagnostics(
    rclcpp::Logger logger,
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub,
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub)
    : logger_(logger), state_pub_(std::move(state_pub)), diag_pub_(std::move(diag_pub))
{
}

void Diagnostics::publish(const DiagnosticsInput& input)
{
  const auto& h = input.health;
  const std::string state_text = trackingStateName(h.state);
  std_msgs::msg::String state;
  state.data = state_text;
  state_pub_->publish(state);
  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = input.stamp;
  diagnostic_msgs::msg::DiagnosticStatus lidar_policy;
  lidar_policy.name = "eskf_localizer/lidar_policy";
  lidar_policy.hardware_id = "a2rl";
  lidar_policy.level = input.lidar_recovery_requested ? 1 : 0;
  lidar_policy.message = input.lidar_policy_phase;
  value(lidar_policy, "recovery_requested", input.lidar_recovery_requested ? "true" : "false");
  value(lidar_policy, "semantics", "observation_lifecycle_only_not_global_localization_validity");
  array.status.push_back(std::move(lidar_policy));
  for (const auto& item : h.sources) {
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "eskf_localizer/" + item.first;
    status.hardware_id = "a2rl";
    status.level = h.source_ros_level.at(item.first);
    status.message = item.second.last_reason;
    value(status, "accepted", std::to_string(item.second.accepted));
    value(status, "rejected", std::to_string(item.second.rejected));
    value(status,
          "age_s",
          item.second.last_good_ns > 0
              ? std::to_string(std::max(0.0, (input.now_ns - item.second.last_good_ns) * 1e-9))
              : "unreceived");
    value(status,
          "last_good_age_s",
          item.second.last_good_ns > 0
              ? std::to_string((input.now_ns - item.second.last_good_ns) * 1e-9)
              : "unreceived");
    value(status,
          "event_header_age_s",
          item.second.last_event_header_ns > 0
              ? std::to_string((input.now_ns - item.second.last_event_header_ns) * 1e-9)
              : "unobserved");
    array.status.push_back(std::move(status));
  }
  for (const auto& item : h.receives) {
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "eskf_localizer/receive/" + item.first;
    status.hardware_id = "a2rl";
    const auto current = h.receive_status.at(item.first);
    status.level = h.receive_level.at(item.first);
    status.message = current == "RX"       ? "RECEIVING"
                     : current == "PAUSED" ? "SIM_CLOCK_PAUSED"
                     : current == "NO_RX"  ? "NEVER_RECEIVED"
                                           : "RECEIVE_TIMEOUT";
    value(status, "received", std::to_string(item.second.received));
    value(status,
          "receive_age_s",
          item.second.received > 0
              ? std::to_string(
                    std::chrono::duration<double>(h.steady_now - item.second.last_receive).count())
              : "unreceived");
    value(status, "timeout_s", std::to_string(h.receive_timeout_s.at(item.first)));
    array.status.push_back(std::move(status));
  }
  diagnostic_msgs::msg::DiagnosticStatus overall;
  overall.name = "eskf_localizer/state";
  overall.hardware_id = "a2rl";
  overall.message = state_text;
  overall.level = h.overall_level;
  // Tracking describes propagation. Report reduced observability separately.
  value(overall, "lateral_velocity_available", h.vy_fresh ? "true" : "false");
  if (!h.vy_fresh && h.state == TrackingState::TRACKING) {
    overall.level = std::max<uint8_t>(overall.level, overall.WARN);
  }
  value(overall,
        "odometry_age_s",
        input.odometry_ns > 0 ? std::to_string((input.now_ns - input.odometry_ns) * 1e-9)
                              : "unpublished");
  value(overall,
        "clock",
        input.now_ns <= 0 ? "NOT_READY" : (h.simulation_clock_paused ? "PAUSED" : "RUNNING"));
  value(overall, "clock_rewinds", std::to_string(input.rewinds));
  value(overall, "input_dropped_total", std::to_string(input.dropped_total));
  value(overall, "use_lidar_pose", input.lidar_enabled ? "true" : "false");
  value(overall, "use_gnss", std::to_string(input.gnss_mode));
  value(overall,
        "last_imu_age_s",
        h.committed_imu_ns > 0 ? std::to_string((input.now_ns - h.committed_imu_ns) * 1e-9)
                               : "unreceived");
  value(overall,
        "first_position_observation",
        h.first_position_waiting ? "WAITING" : "SEEN_OR_INACTIVE");
  value(overall, "initialized", h.initialized ? "true" : "false");
  value(overall, "publication_active", h.publication_active ? "true" : "false");
  value(overall, "activation", h.activation);
  value(overall, "activation_requested", h.activation_requested ? "true" : "false");
  value(overall,
        "activation_wait_reason",
        h.activation_wait_reason.empty() ? "none" : h.activation_wait_reason);
  array.status.push_back(std::move(overall));
  diagnostic_msgs::msg::DiagnosticStatus sensor;
  sensor.name = "eskf_localizer/sensor_health";
  sensor.hardware_id = "a2rl";
  sensor.message = h.sensor_message;
  sensor.level = h.sensor_level;
  value(sensor,
        "vx_source",
        h.vx_source == "Wheel"     ? "wheel"
        : h.vx_source == "Radar" ? "radar"
        : h.vx_source == "Kistler" ? "kistler"
                                   : "none");
  value(sensor, "vy_valid", h.vy_fresh ? "true" : "false");
  value(sensor,"vy_source",h.vy_source=="Radar"?"radar":h.vy_source=="Kistler"?"kistler":"none");
  value(sensor, "imu_valid", h.imu_fresh ? "true" : "false");
  value(sensor, "lidar_position_valid", h.lidar_fresh ? "true" : "false");
  value(sensor,
        "imu_source",
        h.imu_source == "Bosch"       ? "bosch"
        : h.imu_source == "VectorNav" ? "vectornav"
                                      : "none");
  value(sensor, "vectornav_calibration_pairs", std::to_string(h.vectornav_calibration_pairs));
  array.status.push_back(std::move(sensor));
  if (input.stationary.enabled) {
    diagnostic_msgs::msg::DiagnosticStatus stop;
    stop.name = "eskf_localizer/stationary";
    stop.hardware_id = "a2rl";
    stop.message = stationaryStateName(input.stationary.state);
    stop.level = input.stationary.stop_evidence ? 0 : 1;
    value(stop, "stop_sources", std::to_string(input.stationary.stop_sources));
    value(stop, "radar_fresh_complete", input.stationary.radar_fresh_complete ? "true" : "false");
    value(stop, "radar_header_ns", std::to_string(input.stationary.radar_stamp_ns));
    value(stop, "radar_available_ns", std::to_string(input.stationary.radar_available_ns));
    value(stop, "conflict", input.stationary.conflict ? "true" : "false");
    value(stop, "zupt_applied", std::to_string(input.stationary.zupt_applied));
    value(stop, "first_zupt_header_ns", std::to_string(input.stationary.first_zupt_header_ns));
    value(stop, "first_zupt_half", input.stationary.first_zupt_half ? "true" : "false");
    value(stop, "first_zupt_base_nis", std::to_string(input.stationary.first_zupt_base_nis));
    value(stop, "first_zupt_update_nis", std::to_string(input.stationary.first_zupt_update_nis));
    value(stop, "first_zupt_base_delta_x", std::to_string(input.stationary.first_zupt_base_delta_map.x()));
    value(stop, "first_zupt_base_delta_y", std::to_string(input.stationary.first_zupt_base_delta_map.y()));
    value(stop, "first_zupt_base_delta_z", std::to_string(input.stationary.first_zupt_base_delta_map.z()));
    value(stop, "zupt_rejected", std::to_string(input.stationary.zupt_rejected));
    array.status.push_back(std::move(stop));
  }
  diag_pub_->publish(array);

  if (last_state_ != state_text) {
    if (h.state == TrackingState::LOST) {
      RCLCPP_ERROR(logger_, "ESKF_STATE %s", state_text.c_str());
    } else if (h.state == TrackingState::DEGRADED) {
      RCLCPP_WARN(logger_, "ESKF_STATE %s", state_text.c_str());
    } else {
      RCLCPP_INFO(logger_, "ESKF_STATE %s", state_text.c_str());
    }
  }
  last_state_ = state_text;
  for (const auto& item : h.source_status) {
    auto& previous = last_source_status_[item.first];
    if (!previous.empty() && previous != item.second) {
      if (item.second == "ACTIVE") {
        RCLCPP_INFO(logger_, "SENSOR %s active", item.first.c_str());
      } else if (item.second == "INVALID" || item.second == "STALE") {
        RCLCPP_WARN(logger_, "SENSOR %s %s", item.first.c_str(), item.second.c_str());
      }
    }
    previous = item.second;
  }
  for (const auto& item : h.receive_status) {
    auto& previous = last_receive_status_[item.first];
    if (!previous.empty() && previous != item.second &&
        (item.second == "RX" || item.second == "STALE")) {
      if (item.second == "RX") {
        RCLCPP_INFO(logger_, "SENSOR_RECEIVE %s recovered", item.first.c_str());
      } else {
        RCLCPP_WARN(logger_, "SENSOR_RECEIVE %s timeout", item.first.c_str());
      }
    }
    previous = item.second;
  }

  if (!input.summary_ready) {
    return;
  }
  const auto status = [&h](const char* name) {
    const auto it = h.source_status.find(name);
    return it == h.source_status.end() ? std::string("WAIT") : it->second;
  };
  RCLCPP_INFO(logger_,
              "%sESKF health %s\033[0m %s %s %s %s %s %s active=%s clock=%s activation=%s%s%s",
              color(state_text),
              state_text.c_str(),
              tagged("Bosch", status("IMU_BOSCH")).c_str(),
              tagged("VectorNav", status("IMU_VECTORNAV")).c_str(),
              tagged("Kistler", status("KISTLER")).c_str(),
              tagged("Wheel", status("WHEEL")).c_str(),
              tagged("LiDAR", status("LIDAR")).c_str(),
              tagged("GNSS", status("GNSS")).c_str(),
              h.publication_active ? "YES" : "NO",
              h.simulation_clock_paused ? "PAUSED" : "RUNNING",
              h.activation.c_str(),
              h.activation_wait_reason.empty() ? "" : " ",
              h.activation_wait_reason.c_str());
  std::string reject_reason = "none";
  uint64_t reject_count = 0;
  for (const auto& item : input.lidar_reject_reasons) {
    if (item.second > reject_count) {
      reject_reason = item.first;
      reject_count = item.second;
    }
  }
  std::string covariance = "none";
  if (input.lidar_covariance_stamp_ns > 0 &&
      input.now_ns - input.lidar_covariance_stamp_ns >= -25000000LL &&
      input.now_ns - input.lidar_covariance_stamp_ns <= 3000000000LL) {
    char value_text[128];
    std::snprintf(value_text,
                  sizeof(value_text),
                  "[%.4g,%.4g,%.4g]",
                  input.lidar_covariance[0],
                  input.lidar_covariance[1],
                  input.lidar_covariance[2]);
    covariance = value_text;
  }
  const char* phase = !h.initialized              ? "WAIT_INIT"
                      : h.simulation_clock_paused ? "PAUSED"
                      : !h.publication_active     ? "WAIT_ACTIVE"
                      : h.first_position_waiting  ? "WAIT_FIRST_POSITION"
                                                  : "RUNNING";
  const double imu_age_ms =
      h.committed_imu_ns > 0 ? (input.now_ns - h.committed_imu_ns) * 1e-6 : -1.0;
  RCLCPP_INFO(logger_,
              "ESKF fusion %s IMU=%s frontier_age_ms=%.2f VX=%s VY=%s "
              "LiDAR=fused/rejected/deferred:%lu/%lu/%lu Rxy_yaw=%s NIS=%.3f reject=%s:%lu",
              phase,
              h.imu_source.c_str(),
              imu_age_ms,
              h.vx_source.c_str(),
              h.vy_source.c_str(),
              static_cast<unsigned long>(input.lidar_fused),
              static_cast<unsigned long>(input.lidar_rejected),
              static_cast<unsigned long>(input.lidar_deferred),
              covariance.c_str(),
              input.lidar_nis,
              reject_reason.c_str(),
              static_cast<unsigned long>(reject_count));
  if (input.imu_dropped || input.input_dropped || input.replay_max_ms > 10.0) {
    RCLCPP_WARN(
        logger_,
        "ESKF timing receive=%lu queue_max=%zu queue_dropped=%lu input_dropped=%lu "
        "receive_gap_ms=%.2f queue_wait_ms=%.2f input_wait_ms=%.2f oldest_input_ms=%.2f replay_max_ms=%.2f",
        static_cast<unsigned long>(input.imu_received),
        input.queue_max_depth,
        static_cast<unsigned long>(input.imu_dropped),
        static_cast<unsigned long>(input.input_dropped),
        input.receive_gap_ms,
        input.queue_wait_ms,
        input.input_wait_ms,
        input.oldest_input_ms,
        input.replay_max_ms);
  }
}

} // namespace eskf_localizer
