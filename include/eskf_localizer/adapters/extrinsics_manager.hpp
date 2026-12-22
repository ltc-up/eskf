#pragma once

#include <map>
#include <memory>

#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace eskf_localizer {
/** @brief Cached `base_link <- sensor` static transform and its selected source. */
struct Extrinsic
{
  Eigen::Isometry3d T_base_sensor = Eigen::Isometry3d::Identity();
  std::string source;
};

/**
 * @brief Resolve and cache static sensor extrinsics from TF or explicit YAML.
 *
 * Transform direction is always `T_base_sensor`; translation is metres and
 * rotation is a unit quaternion. The first valid lookup/fallback is held for
 * the node lifetime so runtime TF changes cannot silently alter the ESKF frame.
 */
class ExtrinsicsManager
{
public:
  /** @brief Set up TF2 listener and validate configured YAML fallbacks. */
  explicit ExtrinsicsManager(rclcpp::Node& node);

  /** @brief Get cached transform by configured sensor frame key. */
  const Extrinsic& get(const std::string& frame);

  /** @brief Check finite translation and normalized, nonsingular rotation. */
  static bool valid(const Eigen::Isometry3d& T);

private:
  /// Node whose declared extrinsics parameters are the explicit fallback source.
  rclcpp::Node& node_;
  /// Static-transform query buffer and listener; selected results are cached below.
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  std::map<std::string, Extrinsic> cached_;
};
} // namespace eskf_localizer
