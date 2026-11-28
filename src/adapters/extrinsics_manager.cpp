#include <stdexcept>

#include <chrono>
#include <thread>

#include <tf2/exceptions.h>
#include <tf2/time.h>

#include "eskf_localizer/adapters/extrinsics_manager.hpp"

namespace eskf_localizer {

namespace {
constexpr double kMaximumExtrinsicTranslationM = 20.0;
constexpr double kQuaternionNormTolerance = 1e-3;
constexpr double kTfLookupTimeoutSeconds = 0.2;
constexpr double kTranslationConflictToleranceM = 0.02;
constexpr double kRotationConflictToleranceRad = 0.01745;
} // namespace

/** @brief Create the TF buffer/listener using the node clock and logger. */
ExtrinsicsManager::ExtrinsicsManager(rclcpp::Node& node)
    : node_(node), buffer_(node.get_clock()), listener_(buffer_, &node, true)
{
}

/** @brief Check finiteness, rigid rotation and plausible translation magnitude. */
bool ExtrinsicsManager::valid(const Eigen::Isometry3d& T)
{
  return T.matrix().allFinite() &&
         (T.rotation().transpose() * T.rotation() - Eigen::Matrix3d::Identity()).norm() < 1e-6 &&
         std::abs(T.rotation().determinant() - 1.) < 1e-6 &&
         T.translation().norm() < kMaximumExtrinsicTranslationM;
}

/**
 * @brief Resolve a fixed transform, preferring TF and caching the selected source.
 * @param frame Sensor frame name.
 * @return Transform in the direction `base_link <- frame` and its source label.
 * @throws std::runtime_error if the explicit YAML fallback is missing or invalid.
 */
const Extrinsic& ExtrinsicsManager::get(const std::string& frame)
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
  if (!q.coeffs().allFinite() || std::abs(q.norm() - 1.) > kQuaternionNormTolerance) {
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
                        std::chrono::duration<double>(kTfLookupTimeoutSeconds);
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
      if (shift > kTranslationConflictToleranceM || turn > kRotationConflictToleranceRad) {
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
