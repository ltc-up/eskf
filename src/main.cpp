#include "eskf_localizer/ros/eskf_node.hpp"

/** @brief Initialize ROS, spin the single ESKF node and shut down cleanly. */
int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<eskf_localizer::EskfNode>();
  // A dedicated mutually-exclusive IMU receive group stays schedulable beside
  // LiDAR callbacks; queueing and the node mutex preserve single-state ownership.
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
