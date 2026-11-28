#pragma once

#include <Eigen/Geometry>
#include <builtin_interfaces/msg/time.hpp>

namespace eskf_localizer {
/** @brief Convert a ROS time to sensor Header nanoseconds without using node now(). */
int64_t stampNs(const builtin_interfaces::msg::Time& stamp);

/** @brief Validate and normalize an xyzw quaternion; throws on invalid input. */
Eigen::Quaterniond checkedQuaternion(double x, double y, double z, double w);
} // namespace eskf_localizer
