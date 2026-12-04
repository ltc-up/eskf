#pragma once

#include <string>
#include "eskf_localizer/msg/lidar_match.hpp"

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>

#include "eskf_localizer/measurements/lidar_pose.hpp"

namespace eskf_localizer {
/** @brief Convert the matcher map/base pose and reject its invalid sentinel. */
class LidarPoseAdapter
{
public:
  /**
   * @brief Validate frame, Header time, quaternion and covariance sentinel.
   * @param msg LiDAR `map -> base_link` observation.
   * @param out Converted observation retaining the message Header time.
   * @return True when the message is a usable matcher result.
   */
  bool convert(const msg::LidarMatch& match, LidarPoseMeasurement& out,
               std::string& reason, bool preserve_invalid_match = false) const;
  bool convert(const geometry_msgs::msg::PoseWithCovarianceStamped& msg,
               LidarPoseMeasurement& out,
               std::string& reason) const;
private:
  bool convertPose(const geometry_msgs::msg::PoseWithCovarianceStamped& msg,
                   LidarPoseMeasurement& out, std::string& reason, bool check_sentinel) const;
};
} // namespace eskf_localizer
