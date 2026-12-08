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
  /// How the message covariance sentinel diagonal is handled (§8.2, C1).
  enum class SentinelPolicy {
    /// Baseline: any diagonal entry above the sentinel rejects the message.
    Reject,
    /// Skip only the sentinel-threshold rejection; the calibrated observation R
    /// is substituted and `LidarPoseMeasurement::covariance_sentinel` is set.
    /// Non-finite and non-positive entries are still rejected.
    SubstituteCalibratedR,
  };
  LidarPoseAdapter() = default;
  explicit LidarPoseAdapter(SentinelPolicy policy) : sentinel_policy_(policy) {}
  void setSentinelPolicy(SentinelPolicy policy) { sentinel_policy_ = policy; }
  SentinelPolicy sentinelPolicy() const { return sentinel_policy_; }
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
  SentinelPolicy sentinel_policy_ = SentinelPolicy::Reject;
};
} // namespace eskf_localizer
