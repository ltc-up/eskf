#include "eskf_localizer/adapters/imu_adapter.hpp"
#include "eskf_localizer/adapters/sensor_adapter.hpp"

namespace eskf_localizer {

/** @brief Rotate Bosch angular rate and specific force into the ESKF body axes. */
ImuSample ImuAdapter::bosch(const sensor_msgs::msg::Imu& m) const
{
  ImuSample s;
  s.stamp_ns = stampNs(m.header.stamp);
  s.omega = R_ * Eigen::Vector3d(m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z);
  s.force = R_ * Eigen::Vector3d(
                     m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z);
  return s;
}

/** @brief Rotate VectorNav uncompensated channels and retain their Header time. */
ImuSample ImuAdapter::vectorNav(const vectornav_msgs::msg::ImuGroup& m) const
{
  ImuSample s;
  s.stamp_ns = stampNs(m.header.stamp);
  s.omega = R_ * Eigen::Vector3d(m.uncompgyro.x, m.uncompgyro.y, m.uncompgyro.z);
  s.force = R_ * Eigen::Vector3d(m.uncompaccel.x, m.uncompaccel.y, m.uncompaccel.z);
  return s;
}

} // namespace eskf_localizer
