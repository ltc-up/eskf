#pragma once

#include <cstdint>
#include <string>

#include <eav25_bsu_msgs/msg/kistler.hpp>
#include <eav25_bsu_msgs/msg/kistler_status.hpp>
#include <eav26_bsu_msgs/msg/wheel_speed.hpp>
#include <eav26_bsu_msgs/msg/psa_status.hpp>

#include "eskf_localizer/measurements/optical_velocity.hpp"
#include "eskf_localizer/measurements/wheel_velocity.hpp"

namespace eskf_localizer {
inline constexpr double kWheelRadiusM = 0.30672;
/**
 * @brief Validate production Kistler/Wheel packets and preserve sensor time.
 *
 * Kistler velocities are consumed from raw `velocity_raw` fields in m/s;
 * WheelSpeed angular rates are converted using the production radius and
 * steering correction. Arbitration is applied by `VelocityInputManager`, so each velocity
 * source enters the filter at most once for a given comparison window.
 */
class VelocityAdapter
{
public:
  /** @brief Converted raw Kistler velocity and an auditable validity reason. */
  struct OpticalResult
  {
    OpticalVelocityMeasurement measurement;
    std::string reason;
  };

  /** @brief Cache a Kistler `stst` sample and its sensor Header time. */
  void setStatus(int64_t stamp_ns, int status);
  void setStatus(const eav25_bsu_msgs::msg::KistlerStatus& msg);
  bool opticalUsableAt(int64_t stamp_ns) const;

  /**
   * @brief Check Kistler fields, status freshness, duplicate time and zero-resultant fault.
   * @param msg Raw Kistler message; `velocity_raw` and `resultant_velocity_raw` are m/s.
   * @param wheel_speed_m_s Recent wheel-derived longitudinal speed, or NaN if unavailable.
   * @return Measurement plus reason; only `VALID` marks it usable.
   */
  OpticalResult checkedOptical(const eav25_bsu_msgs::msg::Kistler& msg, double wheel_speed_m_s);

  /** @brief Convert raw vx/vy without filtering or changing its Header timestamp. */
  OpticalVelocityMeasurement optical(const eav25_bsu_msgs::msg::Kistler& msg,
                                     bool status_good) const;

  /** @brief Convert rear-wheel angular rates to base longitudinal speed in m/s. */
  WheelVelocityMeasurement wheel(const eav26_bsu_msgs::msg::WheelSpeed& msg,
                                 double steering_rad) const;

  // ROS protocol fields are mapped here, never in the estimator.
  void setSteering(const eav26_bsu_msgs::msg::PsaStatus& msg);
  WheelVelocityMeasurement wheel(const eav26_bsu_msgs::msg::WheelSpeed& msg) const
  {
    return wheel(msg, steering_input_);
  }

private:
  double steering_input_ = 0.;
  /// Newest KistlerStatus sample; `stst == 0` is healthy, -1 means unseen.
  int64_t status_stamp_ns_ = 0;
  /// Latest Kistler data timestamp examined, including invalid packets.
  int64_t last_optical_stamp_ns_ = 0;
  int64_t last_valid_optical_stamp_ns_ = 0;
  /// Cached raw `stst` from status_stamp_ns_.
  int status_ = -1;
};
} // namespace eskf_localizer
