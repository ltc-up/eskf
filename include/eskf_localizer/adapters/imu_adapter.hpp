#pragma once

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

  /** @brief Convert Bosch raw values while preserving the Header timestamp. */
  ImuSample bosch(const sensor_msgs::msg::Imu& msg) const;

  /** @brief Convert VectorNav uncompensated values at their native sample rate. */
  ImuSample vectorNav(const vectornav_msgs::msg::ImuGroup& msg) const;

private:
  /// Fixed sensor-to-base rotation; translation does not affect vector quantities.
  Eigen::Matrix3d R_;
};

} // namespace eskf_localizer
