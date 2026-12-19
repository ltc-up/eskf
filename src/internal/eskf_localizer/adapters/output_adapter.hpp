#pragma once

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <atomic>
#include <array>

#include "eskf_localizer/kalman_filter/eskf_state.hpp"
#include "eskf_localizer/kalman_filter/imu_propagation.hpp"

namespace eskf_localizer {
/**
 * @brief Publish compatible Odometry and sensor-motion outputs.
 *
 * State is at the IMU origin while production outputs describe `base_link`.
 * The adapter applies the fixed IMU-to-base lever arm to position, body
 * velocity and covariance. It does not broadcast dynamic TF.
 */
class OutputAdapter
{
public:
  /** @param node ROS node owning publishers and output topic parameters.
   *  @param imu_in_base IMU origin in base_link coordinates, metres. */
  OutputAdapter(rclcpp::Node& node, const Eigen::Vector3d& imu_in_base);

  /** @brief Publish map/base_link Odometry at the estimate Header time. */
  void publishEstimate(const Estimate& e, const ImuSample& imu);
  /** Candidate stream is isolated from production Odometry and NDT Seed. */
  void publishCandidate(const Estimate& e, const ImuSample& imu, bool covariance_available);
  /** Publish one isolated I7 comparison stream; stream ordering is fixed in the node. */
  void publishComparisonCandidate(size_t stream,
                                  const Estimate& e,
                                  const ImuSample& imu,
                                  bool covariance_available);

  /** @brief Gate formal localization and compatibility output independently of filtering. */
  void setPublishingEnabled(bool enabled)
  {
    publishing_enabled_.store(enabled);
  }

  /// Read under the same node mutex as publishEstimate. Excludes seed and prediction.
  int64_t lastOdometryStamp() const
  {
    return last_odometry_ns_;
  }

  /** @brief Publish the internal initialization seed for NDT cold start.
   *  Deliberately independent of the formal publication gate. */
  void publishSeed(const Estimate& e, const ImuSample& imu);

  /** @brief Publish selected sensor motion before ESKF bias correction for observer consumers. */
  void publishRawMotion(const ImuSample& imu, const Eigen::Vector2d* velocity_xy, double variance);

private:
  /// Production-compatible fused state and raw selected-motion publishers.
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_cov_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr filtered_twist_;
  rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr filtered_twist_cov_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr seed_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr candidate_;
  std::array<rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr, 11> comparison_candidates_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr prediction_pose_;
  rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr twist_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr acc_;
  /// IMU origin in base_link axes, metres, for reference-point conversion.
  Eigen::Vector3d lever_;
  int64_t last_odometry_ns_ = 0;
  std::atomic_bool publishing_enabled_{false};
  void publishOdometry(const Estimate& e,
                       const ImuSample& imu,
                       bool candidate,
                       bool covariance_available,
                       const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr& target = {});
};
} // namespace eskf_localizer
