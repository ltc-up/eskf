#include <cmath>
#include <algorithm>
#include <array>

#include "eskf_localizer/adapters/velocity_adapter.hpp"
#include "eskf_localizer/adapters/message_utils.hpp"

namespace eskf_localizer {

namespace {
// Kistler status arrives at 10 Hz while its velocity arrives at 150 Hz; the
// two contracts must not share one freshness threshold.
constexpr int64_t kKistlerStatusFreshnessNs = 250000000LL;
constexpr int64_t kKistlerMeasurementFreshnessNs = 100000000LL;
constexpr double kZeroResultantWheelMismatchMps = 5.0;

constexpr double kSteeringScaleRadPerUnit = 1.10430802e-04;
} // namespace

/** @brief Accept Kistler status only in monotonic sensor-time order. */
void VelocityAdapter::setStatus(int64_t stamp_ns, int status)
{
  if (stamp_ns <= status_stamp_ns_) {
    return;
  }
  status_stamp_ns_ = stamp_ns;
  status_ = status;
}

void VelocityAdapter::setStatus(const eav25_bsu_msgs::msg::KistlerStatus& msg)
{
  setStatus(stampNs(msg.header.stamp), msg.stst);
}

bool VelocityAdapter::opticalUsableAt(int64_t stamp_ns) const
{
  return stamp_ns > 0 && status_ == 0 && status_stamp_ns_ > 0 && last_valid_optical_stamp_ns_ > 0 &&
         std::abs(stamp_ns - status_stamp_ns_) <= kKistlerStatusFreshnessNs &&
         std::abs(stamp_ns - last_valid_optical_stamp_ns_) <= kKistlerMeasurementFreshnessNs;
}

/**
 * @brief Validate Kistler status age, unique sample time and production zero-resultant fault.
 * @param msg Raw EAV25 Kistler packet with velocity in m/s.
 * @param wheel_speed_m_s Recent Wheel vx for fault comparison, or NaN if unavailable.
 * @return Converted measurement and an explicit usability reason.
 */
VelocityAdapter::OpticalResult
VelocityAdapter::checkedOptical(const eav25_bsu_msgs::msg::Kistler& msg, double wheel_speed_m_s)
{
  // Validate status freshness and the production zero-resultant fault before
  // marking an optical measurement usable by the observation model.
  OpticalResult result;
  result.measurement = optical(msg, false);
  const auto& z = result.measurement;
  // A wrong-frame packet is not part of the monotonic optical sample stream.
  if (msg.header.frame_id != "kistler") {
    result.reason = "FRAME_INVALID";
    return result;
  }
  if (z.stamp_ns <= 0 || !z.xy.allFinite() || !std::isfinite(msg.resultant_velocity_raw.x)) {
    result.reason = "FIELDS_INVALID";
  } else if (z.stamp_ns <= last_optical_stamp_ns_) {
    result.reason = "DUPLICATE_OR_OUT_OF_ORDER";
  } else if (status_stamp_ns_ <= 0 ||
             std::abs(z.stamp_ns - status_stamp_ns_) > kKistlerStatusFreshnessNs) {
    result.reason = "STATUS_STALE";
  } else if (status_ != 0) {
    result.reason = "STATUS_INVALID";
  } else if (std::abs(msg.resultant_velocity_raw.x) < 1e-3 && std::isfinite(wheel_speed_m_s) &&
             std::abs(wheel_speed_m_s) > kZeroResultantWheelMismatchMps) {
    // Production converter rejects this known Kistler zero-output fault.
    result.reason = "ZERO_RESULTANT_WHEEL_MISMATCH";
  } else {
    result.reason = "VALID";
    result.measurement.status_good = true;
    last_valid_optical_stamp_ns_ = z.stamp_ns;
  }
  if (z.stamp_ns > last_optical_stamp_ns_) {
    last_optical_stamp_ns_ = z.stamp_ns;
  }
  return result;
}

/** @brief Copy raw Kistler vx/vy in m/s without altering its Header timestamp. */
OpticalVelocityMeasurement VelocityAdapter::optical(const eav25_bsu_msgs::msg::Kistler& m,
                                                    bool good) const
{
  OpticalVelocityMeasurement z;
  z.stamp_ns = stampNs(m.header.stamp);
  z.xy = Eigen::Vector2d(m.velocity_raw.x, m.velocity_raw.y);
  z.status_good = good && z.stamp_ns > 0 && z.xy.allFinite();
  return z;
}

/** @brief Convert EAV26 wheel angular rates to steering-corrected vx in m/s. */
WheelVelocityMeasurement VelocityAdapter::wheel(const eav26_bsu_msgs::msg::WheelSpeed& m,
                                                double steering) const
{
  // Rear wheel angular rates are converted to vehicle longitudinal speed at
  // the configured wheel radius, with the existing steering correction.
  WheelVelocityMeasurement z;
  z.stamp_ns = stampNs(m.header.stamp);
  const double mean_rear_wheel_rate_rad_s = 0.5 * (m.rl_rad_s + m.rr_rad_s);
  const double steering_angle_rad = kSteeringScaleRadPerUnit * steering;
  z.speed_m_s = mean_rear_wheel_rate_rad_s * kWheelRadiusM * std::cos(steering_angle_rad);
  z.valid = z.stamp_ns > 0 && std::isfinite(z.speed_m_s);
  std::array<double, 4> rates{{m.fl_rad_s, m.fr_rad_s, m.rl_rad_s, m.rr_rad_s}};
  const bool raw_ok = std::all_of(rates.begin(), rates.end(), [](double x) {
    return std::isfinite(x) && std::abs(x) <= 409.5;
  });
  if (raw_ok) {
    std::sort(rates.begin(), rates.end());
    z.raw_median_mps = kWheelRadiusM * (rates[1] + rates[2]) * .5;
    z.raw_max_mps = kWheelRadiusM * std::max(std::abs(rates.front()), std::abs(rates.back()));
  }
  return z;
}

void VelocityAdapter::setSteering(const eav26_bsu_msgs::msg::PsaStatus& msg)
{
  steering_input_ = msg.actual_pos_rad;
}
} // namespace eskf_localizer
