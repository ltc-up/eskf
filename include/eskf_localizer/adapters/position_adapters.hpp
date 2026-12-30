#pragma once
#include <cmath>
#include <sstream>
#include "eskf_localizer/adapters/message_utils.hpp"
#include <string>
#include <vectornav_msgs/msg/gps_group.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include "eskf_localizer/measurements/position.hpp"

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

namespace position_adapter_detail {
inline constexpr double kWgs84SemiMajorAxisM = 6378137.0;
inline constexpr double kWgs84Flattening = 1.0 / 298.257223563;
inline constexpr double kMaximumEnuEastNorthM = 1000.0;

/** @brief Convert WGS84 geodetic coordinates to Earth-centred Cartesian metres. */
inline Eigen::Vector3d ecef(double lat, double lon, double alt)
{
  const double latitude_rad = lat * M_PI / 180.0;
  const double longitude_rad = lon * M_PI / 180.0;
  const double eccentricity_squared =
      position_adapter_detail::kWgs84Flattening * (2.0 - position_adapter_detail::kWgs84Flattening);
  const double prime_vertical_radius_m =
      position_adapter_detail::kWgs84SemiMajorAxisM /
      std::sqrt(1.0 - eccentricity_squared * std::sin(latitude_rad) * std::sin(latitude_rad));
  return {(prime_vertical_radius_m + alt) * std::cos(latitude_rad) * std::cos(longitude_rad),
          (prime_vertical_radius_m + alt) * std::cos(latitude_rad) * std::sin(longitude_rad),
          (prime_vertical_radius_m * (1.0 - eccentricity_squared) + alt) * std::sin(latitude_rad)};
}
} // namespace position_adapter_detail

/**
 * @brief Convert WGS84 LLA to local ENU about the configured fixed origin.
 * @param lat Latitude in degrees.
 * @param lon Longitude in degrees.
 * @param alt Ellipsoid height in metres.
 * @return East/north/up displacement in metres.
 */
inline Eigen::Vector3d GnssAdapter::llaToEnu(double lat, double lon, double alt) const
{
  // Rotate the ECEF offset at the fixed reference into local east/north/up axes.
  const double reference_latitude_rad = lat_ * M_PI / 180.0;
  const double reference_longitude_rad = lon_ * M_PI / 180.0;
  Eigen::Matrix3d R;
  R << -std::sin(reference_longitude_rad), std::cos(reference_longitude_rad), 0.,
      -std::sin(reference_latitude_rad) * std::cos(reference_longitude_rad),
      -std::sin(reference_latitude_rad) * std::sin(reference_longitude_rad),
      std::cos(reference_latitude_rad),
      std::cos(reference_latitude_rad) * std::cos(reference_longitude_rad),
      std::cos(reference_latitude_rad) * std::sin(reference_longitude_rad),
      std::sin(reference_latitude_rad);
  return R * (position_adapter_detail::ecef(lat, lon, alt) -
              position_adapter_detail::ecef(lat_, lon_, alt_));
}

inline GnssMeasurement GnssAdapter::convert(const vectornav_msgs::msg::GpsGroup& m) const
{
  // Require position and uncertainty groups before reading them. VectorNav
  // provides N/E/D standard deviations in metres, not variances.
  GnssMeasurement z;
  z.stamp_ns = stampNs(m.header.stamp);
  z.fix_valid = z.stamp_ns > 0 && m.fix == 8 && (m.group_fields & m.GPSGROUP_POSLLA) &&
                (m.group_fields & m.GPSGROUP_POSU) && std::isfinite(m.poslla.x) &&
                std::isfinite(m.poslla.y) && std::isfinite(m.posu.x) && std::isfinite(m.posu.y) &&
                m.posu.x > 0. && m.posu.y > 0. && std::abs(m.poslla.x) <= 90. &&
                std::abs(m.poslla.y) <= 180.;
  if (!z.fix_valid) {
    return z;
  }
  // The measurement is horizontal only. Project at the map datum altitude so
  // an invalid or differently referenced GNSS height cannot affect this XY fix.
  z.position_map = llaToEnu(m.poslla.x, m.poslla.y, alt_);
  if (std::abs(z.position_map.x()) > position_adapter_detail::kMaximumEnuEastNorthM ||
      std::abs(z.position_map.y()) > position_adapter_detail::kMaximumEnuEastNorthM) {
    z.fix_valid = false;
    return z;
  }
  // VectorNav PosU carries N,E,D standard deviations in metres. Convert to
  // ENU variance and retain only horizontal axes.
  const Eigen::Vector3d sigma(m.posu.y, m.posu.x, m.posu.z);
  z.covariance = sigma.head<2>().array().square().matrix().asDiagonal();
  return z;
}

namespace position_adapter_detail {
inline constexpr double kMaximumPositionCovarianceSentinel = 100.0;
inline constexpr double kMaximumAngleCovarianceSentinel = 50.0;
} // namespace position_adapter_detail

/**
 * @brief Validate a map-frame base pose and convert it to a core measurement.
 * @param m Pose message whose covariance diagonal carries match validity limits.
 * @param z Receives base_link position/orientation and the original Header stamp.
 * @return False on invalid frame, stamp, covariance diagonal or quaternion.
 */
inline bool LidarPoseAdapter::convert(const geometry_msgs::msg::PoseWithCovarianceStamped& m,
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
        i < 3 ? position_adapter_detail::kMaximumPositionCovarianceSentinel
              : position_adapter_detail::kMaximumAngleCovarianceSentinel;
    if (!std::isfinite(c) || c <= 0. || c >= invalid_sentinel) {
      std::ostringstream message;
      message << "COVARIANCE_DIAGONAL_INVALID index=" << i << " value=" << c
              << " sentinel=" << invalid_sentinel;
      reason = message.str();
      return false;
    }
  }
  for (double entry : m.pose.covariance) {
    if (!std::isfinite(entry)) {
      reason = "NONFINITE_COVARIANCE";
      return false;
    }
  }
  try {
    z = LidarPoseMeasurement{};
    z.stamp_ns = stampNs(m.header.stamp);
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
