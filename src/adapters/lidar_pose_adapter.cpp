#include "eskf_localizer/adapters/lidar_pose_adapter.hpp"
#include "eskf_localizer/adapters/message_utils.hpp"

#include <cmath>
#include <sstream>

namespace eskf_localizer {

namespace {
constexpr double kMaximumPositionCovarianceSentinel = 100.0;
constexpr double kMaximumAngleCovarianceSentinel = 50.0;
} // namespace

/**
 * @brief Validate a map-frame base pose and convert it to a core measurement.
 * @param m Pose message whose covariance diagonal carries match validity limits.
 * @param z Receives base_link position/orientation and the original Header stamp.
 * @return False on invalid frame, stamp, covariance diagonal or quaternion.
 */
bool LidarPoseAdapter::convert(const geometry_msgs::msg::PoseWithCovarianceStamped& m,
                               LidarPoseMeasurement& z,
                               std::string& reason) const
{
  if (m.header.frame_id != "map") {
    reason = "FRAME_ID_NOT_MAP";
    return false;
  }
  if (stampNs(m.header.stamp) <= 0) {
    reason = "INVALID_HEADER_STAMP";
    return false;
  }
  for (int i = 0; i < 6; ++i) {
    const double c = m.pose.covariance[i * 7];
    const double invalid_sentinel =
        i < 3 ? kMaximumPositionCovarianceSentinel : kMaximumAngleCovarianceSentinel;
    if (!std::isfinite(c) || c <= 0.) {
      std::ostringstream message;
      message << "COVARIANCE_DIAGONAL_INVALID index=" << i << " value=" << c
              << " sentinel=" << invalid_sentinel;
      reason = message.str();
      return false;
    }
    if (c >= invalid_sentinel) {
      std::ostringstream message;
      message << "COVARIANCE_DIAGONAL_INVALID index=" << i << " value=" << c
              << " sentinel=" << invalid_sentinel;
      reason = message.str();
      return false;
    }
  }
  try {
    z = LidarPoseMeasurement{};
    z.stamp_ns = stampNs(m.header.stamp);
    z.frame_id = m.header.frame_id;
    z.horizontal_yaw_only = horizontal_yaw_only_;
    Eigen::Matrix<double, 6, 6> raw;
    for (int r = 0; r < 6; ++r) {
      for (int c = 0; c < 6; ++c) {
        raw(r, c) = m.pose.covariance[r * 6 + c];
      }
    }
    z.input_covariance = raw; // provenance only, never used as observation R
    z.p_base =
        Eigen::Vector3d(m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z);
    const auto& q = m.pose.pose.orientation;
    z.R_base = checkedQuaternion(q.x, q.y, q.z, q.w).toRotationMatrix();
    if (!z.p_base.allFinite()) {
      reason = "NONFINITE_POSITION";
      return false;
    }
    reason = "VALID";
    return true;
  } catch (const std::invalid_argument&) {
    reason = "INVALID_QUATERNION";
    return false;
  }
}
} // namespace eskf_localizer
