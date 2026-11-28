#include <cmath>

#include "eskf_localizer/adapters/gnss_adapter.hpp"
#include "eskf_localizer/adapters/sensor_adapter.hpp"

namespace eskf_localizer {

namespace {
constexpr double kWgs84SemiMajorAxisM = 6378137.0;
constexpr double kWgs84Flattening = 1.0 / 298.257223563;
constexpr double kMaximumEnuEastNorthM = 1000.0;
} // namespace

/** @brief Convert WGS84 geodetic coordinates to Earth-centred Cartesian metres. */
static Eigen::Vector3d ecef(double lat, double lon, double alt)
{
  const double latitude_rad = lat * M_PI / 180.0;
  const double longitude_rad = lon * M_PI / 180.0;
  const double eccentricity_squared = kWgs84Flattening * (2.0 - kWgs84Flattening);
  const double prime_vertical_radius_m =
      kWgs84SemiMajorAxisM /
      std::sqrt(1.0 - eccentricity_squared * std::sin(latitude_rad) * std::sin(latitude_rad));
  return {(prime_vertical_radius_m + alt) * std::cos(latitude_rad) * std::cos(longitude_rad),
          (prime_vertical_radius_m + alt) * std::cos(latitude_rad) * std::sin(longitude_rad),
          (prime_vertical_radius_m * (1.0 - eccentricity_squared) + alt) * std::sin(latitude_rad)};
}

/**
 * @brief Convert WGS84 LLA to local ENU about the configured fixed origin.
 * @param lat Latitude in degrees.
 * @param lon Longitude in degrees.
 * @param alt Ellipsoid height in metres.
 * @return East/north/up displacement in metres.
 */
Eigen::Vector3d GnssAdapter::llaToEnu(double lat, double lon, double alt) const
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
  return R * (ecef(lat, lon, alt) - ecef(lat_, lon_, alt_));
}

GnssMeasurement GnssAdapter::convert(const vectornav_msgs::msg::GpsGroup& m) const
{
  // Require position and uncertainty groups before reading them. VectorNav
  // provides N/E/D standard deviations in metres, not variances.
  GnssMeasurement z;
  z.stamp_ns = stampNs(m.header.stamp);
  z.fix_valid = z.stamp_ns > 0 && m.fix == 8 && (m.group_fields & m.GPSGROUP_POSLLA) &&
                (m.group_fields & m.GPSGROUP_POSU) && std::isfinite(m.poslla.x) &&
                std::isfinite(m.poslla.y) && std::isfinite(m.posu.x) &&
                std::isfinite(m.posu.y) && m.posu.x > 0. && m.posu.y > 0. &&
                std::abs(m.poslla.x) <= 90. &&
                std::abs(m.poslla.y) <= 180.;
  if (!z.fix_valid) {
    return z;
  }
  // The measurement is horizontal only. Project at the map datum altitude so
  // an invalid or differently referenced GNSS height cannot affect this XY fix.
  z.position_map = llaToEnu(m.poslla.x, m.poslla.y, alt_);
  if (std::abs(z.position_map.x()) > kMaximumEnuEastNorthM ||
      std::abs(z.position_map.y()) > kMaximumEnuEastNorthM) {
    z.fix_valid = false;
    return z;
  }
  // VectorNav PosU carries N,E,D standard deviations in metres. Convert to
  // ENU variance and retain only horizontal axes.
  const Eigen::Vector3d sigma(m.posu.y, m.posu.x, m.posu.z);
  z.covariance = sigma.head<2>().array().square().matrix().asDiagonal();
  return z;
}
} // namespace eskf_localizer
