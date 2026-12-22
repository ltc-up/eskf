#pragma once

#include <cmath>
#include <cstdint>
#include <stdexcept>

#include <Eigen/Geometry>
#include <builtin_interfaces/msg/time.hpp>

namespace eskf_localizer {

/** @brief Convert ROS builtin time to nanoseconds without using callback arrival time. */
inline int64_t stampNs(const builtin_interfaces::msg::Time& s)
{
  if (s.sec < 0 || s.nanosec >= 1000000000u) {
    return -1;
  }
  return static_cast<int64_t>(s.sec) * 1000000000LL + s.nanosec;
}

/** @brief Validate quaternion norm/finiteness and return a normalized rotation. */
inline Eigen::Quaterniond checkedQuaternion(double x, double y, double z, double w)
{
  Eigen::Quaterniond q(w, x, y, z);
  if (!q.coeffs().allFinite() || std::abs(q.norm() - 1.) > 0.01) {
    throw std::invalid_argument("INVALID_QUATERNION");
  }
  return q.normalized();
}
} // namespace eskf_localizer
