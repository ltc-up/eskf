#pragma once

#include <string>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>

#include "eskf_localizer/measurements/lidar_pose.hpp"

namespace eskf_localizer {
/** @brief Convert the matcher map/base pose and reject its invalid sentinel. */
class LidarPoseAdapter
{
public:
  explicit LidarPoseAdapter(bool horizontal_yaw_only = false)
      : horizontal_yaw_only_(horizontal_yaw_only)
  {
  }

  void setHorizontalYawOnly(bool horizontal_yaw_only)
  {
    horizontal_yaw_only_ = horizontal_yaw_only;
  }

  /**
   * @brief Validate frame, Header time, quaternion and covariance sentinel.
   * @param msg LiDAR `map -> base_link` observation.
   * @param out Converted observation retaining the message Header time.
   * @return True when the message is a usable matcher result.
   */
  bool convert(const geometry_msgs::msg::PoseWithCovarianceStamped& msg,
               LidarPoseMeasurement& out,
               std::string& reason) const;

private:
  bool horizontal_yaw_only_ = false;
};
} // namespace eskf_localizer
