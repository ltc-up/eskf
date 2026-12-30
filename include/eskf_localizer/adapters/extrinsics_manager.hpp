#pragma once
#include <stdexcept>
#include <chrono>
#include <thread>
#include <tf2/exceptions.h>
#include <tf2/time.h>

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

namespace extrinsics_detail {
inline constexpr double kMaximumExtrinsicTranslationM = 20.0;
inline constexpr double kQuaternionNormTolerance = 1e-3;
inline constexpr double kTfLookupTimeoutSeconds = 0.2;
inline constexpr double kTranslationConflictToleranceM = 0.02;
inline constexpr double kRotationConflictToleranceRad = 0.01745;
} // namespace extrinsics_detail

/** @brief Create the TF buffer/listener using the node clock and logger. */
inline ExtrinsicsManager::ExtrinsicsManager(rclcpp::Node& node)
    : node_(node), buffer_(node.get_clock()), listener_(buffer_, &node, true)
{
}

/** @brief Check finiteness, rigid rotation and plausible translation magnitude. */
inline bool ExtrinsicsManager::valid(const Eigen::Isometry3d& T)
{
  return T.matrix().allFinite() &&
         (T.rotation().transpose() * T.rotation() - Eigen::Matrix3d::Identity()).norm() < 1e-6 &&
         std::abs(T.rotation().determinant() - 1.) < 1e-6 &&
         T.translation().norm() < extrinsics_detail::kMaximumExtrinsicTranslationM;
}

/**
 * @brief Resolve a fixed transform, preferring TF and caching the selected source.
 * @param frame Sensor frame name.
 * @return Transform in the direction `base_link <- frame` and its source label.
 * @throws std::runtime_error if the explicit YAML fallback is missing or invalid.
 */
inline const Extrinsic& ExtrinsicsManager::get(const std::string& frame)
{
  auto it = cached_.find(frame);
  if (it != cached_.end()) {
    return it->second;
  }
  Extrinsic e;
  const auto yaml = node_.get_parameter("extrinsics." + frame).as_double_array();
  if (yaml.size() != 7) {
    throw std::runtime_error("Missing explicit 7D fallback for " + frame);
  }
  Eigen::Quaterniond q(yaml[6], yaml[3], yaml[4], yaml[5]);
  if (!q.coeffs().allFinite() ||
      std::abs(q.norm() - 1.) > extrinsics_detail::kQuaternionNormTolerance) {
    throw std::runtime_error("Invalid YAML quaternion for " + frame);
  }
  Eigen::Isometry3d fallback = Eigen::Isometry3d::Identity();
  fallback.linear() = q.normalized().toRotationMatrix();
  fallback.translation() = Eigen::Vector3d(yaml[0], yaml[1], yaml[2]);
  if (!valid(fallback)) {
    throw std::runtime_error("Invalid YAML extrinsic for " + frame);
  }
  e.T_base_sensor = fallback;
  e.source = "YAML";
  // A ROS-time timeout never expires before /clock starts. Poll with a wall
  // deadline so sim-time launches can finish node construction before replay.
  const auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::duration<double>(extrinsics_detail::kTfLookupTimeoutSeconds);
  while (std::chrono::steady_clock::now() < deadline) {
    try {
      const auto tf = buffer_.lookupTransform("base_link", frame, tf2::TimePointZero);
      Eigen::Quaterniond qt(tf.transform.rotation.w,
                            tf.transform.rotation.x,
                            tf.transform.rotation.y,
                            tf.transform.rotation.z);
      Eigen::Isometry3d found = Eigen::Isometry3d::Identity();
      found.linear() = qt.normalized().toRotationMatrix();
      found.translation() = Eigen::Vector3d(
          tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z);
      if (!valid(found)) {
        throw std::runtime_error("Invalid TF extrinsic for " + frame);
      }
      const double shift = (found.translation() - fallback.translation()).norm();
      const double turn =
          Eigen::AngleAxisd(found.rotation().transpose() * fallback.rotation()).angle();
      if (shift > extrinsics_detail::kTranslationConflictToleranceM ||
          turn > extrinsics_detail::kRotationConflictToleranceRad) {
        RCLCPP_ERROR(node_.get_logger(),
                     "TF/YAML conflict for %s: %.3f m %.3f rad; using TF",
                     frame.c_str(),
                     shift,
                     turn);
      }
      e.T_base_sensor = found;
      e.source = "TF";
      break;
    } catch (const tf2::TransformException&) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
  if (e.source == "YAML") {
    RCLCPP_WARN(node_.get_logger(),
                "Static TF %s unavailable; using explicit YAML fallback",
                frame.c_str());
  }
  RCLCPP_INFO(node_.get_logger(),
              "Extrinsic %s from %s: [%.3f %.3f %.3f] m",
              frame.c_str(),
              e.source.c_str(),
              e.T_base_sensor.translation().x(),
              e.T_base_sensor.translation().y(),
              e.T_base_sensor.translation().z());
  return cached_.emplace(frame, e).first->second;
}

} // namespace eskf_localizer
