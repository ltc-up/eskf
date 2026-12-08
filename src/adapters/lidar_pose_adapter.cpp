#include "eskf_localizer/adapters/lidar_pose_adapter.hpp"
#include "eskf_localizer/adapters/sensor_adapter.hpp"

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
bool LidarPoseAdapter::convertPose(const geometry_msgs::msg::PoseWithCovarianceStamped& m,
                               LidarPoseMeasurement& z,
                               std::string& reason, bool check_sentinel) const
{
  if (m.header.frame_id != "map") {
    reason = "FRAME_ID_NOT_MAP";
    return false;
  }
  if (stampNs(m.header.stamp) <= 0) {
    reason = "INVALID_HEADER_STAMP";
    return false;
  }
  bool residual_sentinel = false;
  for (int i = 0; check_sentinel && i < 6; ++i) {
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
      // C1 may substitute the calibrated observation R for the sentinel
      // threshold only. Non-finite/non-positive entries were rejected above.
      if (sentinel_policy_ == SentinelPolicy::SubstituteCalibratedR) {
        residual_sentinel = true;
        continue;
      }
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
    Eigen::Matrix<double, 6, 6> raw;
    for (int r = 0; r < 6; ++r)
      for (int c = 0; c < 6; ++c) raw(r,c) = m.pose.covariance[r*6+c];
    z.input_covariance = raw; // provenance only, never used as observation R
    z.p_base =
        Eigen::Vector3d(m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z);
    const auto& q = m.pose.pose.orientation;
    z.R_base = checkedQuaternion(q.x, q.y, q.z, q.w).toRotationMatrix();
    if (!z.p_base.allFinite()) {
      reason = "NONFINITE_POSITION";
      return false;
    }
    z.covariance_sentinel = residual_sentinel;
    reason = residual_sentinel ? "VALID_SENTINEL_SUBSTITUTED" : "VALID";
    return true;
  } catch (const std::invalid_argument&) {
    reason = "INVALID_QUATERNION";
    return false;
  }
}
bool LidarPoseAdapter::convert(const geometry_msgs::msg::PoseWithCovarianceStamped& m,
    LidarPoseMeasurement& z, std::string& reason) const {
  return convertPose(m,z,reason,true);
}
bool LidarPoseAdapter::convert(const msg::LidarMatch& m, LidarPoseMeasurement& z,
                               std::string& reason, bool preserve_invalid_match) const {
  if (!convertPose(m.pose,z,reason,!(preserve_invalid_match && !m.matcher_valid))) return false;
  z.observation_id=m.observation_id; z.backend=m.backend;
  z.matcher_valid=m.matcher_valid; z.converged=m.converged;
  if(m.fitness_available) z.fitness=m.fitness;
  if(m.score_available) z.match_score=m.score;
  if(m.correspondences_available) z.correspondences=m.correspondences;
  return true;
}
} // namespace eskf_localizer
