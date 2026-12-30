#pragma once
#include <string>
#include <vectornav_msgs/msg/gps_group.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include "eskf_localizer/measurements/gnss_position.hpp"
#include "eskf_localizer/measurements/lidar_pose.hpp"

namespace eskf_localizer {
/**
 * @brief Convert VectorNav GPS position/uncertainty into the configured ENU map.
 * @note LLA is degrees/metres; the source Header time and fix validity are preserved.
 */
class GnssAdapter
{
public:
  /**
   * @brief Set the fixed WGS84 origin used for LLA-to-ENU conversion.
   * @param lat_deg Origin latitude in degrees.
   * @param lon_deg Origin longitude in degrees.
   * @param alt_m Origin ellipsoid altitude in metres.
   */
  GnssAdapter(double lat_deg, double lon_deg, double alt_m)
      : lat_(lat_deg), lon_(lon_deg), alt_(alt_m)
  {
  }

  /** @brief Convert GPS position and PosU into an independent 3D observation. */
  GnssMeasurement convert(const vectornav_msgs::msg::GpsGroup& msg) const;

  /** @brief Convert WGS84 latitude/longitude/altitude to ENU metres. */
  Eigen::Vector3d llaToEnu(double lat_deg, double lon_deg, double alt_m) const;

private:
  double lat_;
  double lon_;
  double alt_;
};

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
  bool convert(const geometry_msgs::msg::PoseWithCovarianceStamped& msg,
               LidarPoseMeasurement& out,
               std::string& reason) const;

};
} // namespace eskf_localizer
