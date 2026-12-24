#pragma once

#include <array>
#include <chrono>
#include <map>
#include <string>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "eskf_localizer/manager/state_machine.hpp"
#include "eskf_localizer/estimation/stationary_detection.hpp"

namespace eskf_localizer {

struct DiagnosticsInput
{
  bool summary_ready = false;
  StateMachine::StatusSnapshot health;
  StationaryStatus stationary;
  builtin_interfaces::msg::Time stamp;
  int64_t now_ns = 0;
  int64_t odometry_ns = 0;
  uint64_t dropped_total = 0;
  uint64_t rewinds = 0;
  bool lidar_enabled = false;
  int gnss_mode = 0;
  std::string lidar_policy_phase;
  bool lidar_recovery_requested = false;
  uint64_t lidar_fused = 0;
  uint64_t lidar_rejected = 0;
  uint64_t lidar_deferred = 0;
  std::map<std::string, uint64_t> lidar_reject_reasons;
  int64_t lidar_covariance_stamp_ns = 0;
  std::array<double, 3> lidar_covariance{};
  double lidar_nis = 0.0;
  uint64_t imu_received = 0;
  uint64_t imu_dropped = 0;
  uint64_t input_dropped = 0;
  size_t queue_max_depth = 0;
  double receive_gap_ms = 0.0;
  double queue_wait_ms = 0.0;
  double input_wait_ms = 0.0;
  double oldest_input_ms = 0.0;
  double replay_max_ms = 0.0;
};

/** ROS reporting only. Decisions arrive as an immutable StateMachine snapshot. */
class Diagnostics
{
public:
  Diagnostics(rclcpp::Logger logger,
              rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub,
              rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub);
  void publish(const DiagnosticsInput& input);

private:
  rclcpp::Logger logger_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  std::string last_state_;
  std::map<std::string, std::string> last_source_status_;
  std::map<std::string, std::string> last_receive_status_;
};

} // namespace eskf_localizer
