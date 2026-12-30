#pragma once
#include "eskf_localizer/adapters/message_utils.hpp"

#include <deque>
#include <optional>
#include <string>
#include <vector>

#include <sensor_msgs/msg/imu.hpp>
#include <vectornav_msgs/msg/imu_group.hpp>

#include "eskf_localizer/kalman_filter/imu_propagation.hpp"

namespace eskf_localizer {
/**
 * @brief Convert Bosch or VectorNav ROS messages into base-axis IMU samples.
 * @note Message Header time is preserved; angular rate is rad/s and specific
 * force is m/s^2. No bias is removed here.
 */
class ImuAdapter
{
public:
  /** @param R_base_sensor Fixed rotation from sensor axes into base_link axes. */
  explicit ImuAdapter(const Eigen::Matrix3d& R_base_sensor) : R_(R_base_sensor)
  {
  }

  static bool validFrame(const sensor_msgs::msg::Imu& msg)
  {
    return msg.header.frame_id == "imu_bosch";
  }

  static bool validFrame(const vectornav_msgs::msg::ImuGroup& msg)
  {
    return msg.header.frame_id == "vectornav";
  }

  /** @brief Convert Bosch raw values while preserving the Header timestamp. */
  ImuSample bosch(const sensor_msgs::msg::Imu& msg) const;

  /** @brief Convert VectorNav uncompensated values at their native sample rate. */
  ImuSample vectorNav(const vectornav_msgs::msg::ImuGroup& msg) const;

private:
  /// Fixed sensor-to-base rotation; translation does not affect vector quantities.
  Eigen::Matrix3d R_;
};

/** @brief Rotate Bosch angular rate and specific force into the ESKF body axes. */
inline ImuSample ImuAdapter::bosch(const sensor_msgs::msg::Imu& m) const
{
  ImuSample s;
  s.stamp_ns = stampNs(m.header.stamp);
  s.omega = R_ * Eigen::Vector3d(m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z);
  s.force = R_ * Eigen::Vector3d(
                     m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z);
  return s;
}

/** @brief Rotate VectorNav uncompensated channels and retain their Header time. */
inline ImuSample ImuAdapter::vectorNav(const vectornav_msgs::msg::ImuGroup& m) const
{
  ImuSample s;
  s.stamp_ns = stampNs(m.header.stamp);
  s.omega = R_ * Eigen::Vector3d(m.uncompgyro.x, m.uncompgyro.y, m.uncompgyro.z);
  s.force = R_ * Eigen::Vector3d(m.uncompaccel.x, m.uncompaccel.y, m.uncompaccel.z);
  return s;
}
} // namespace eskf_localizer
