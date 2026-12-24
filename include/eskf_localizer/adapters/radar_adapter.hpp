#pragma once
#include "eskf_localizer/estimation/radar_motion.hpp"
#include <array>
#include <map>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/buffer_core.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

namespace eskf_localizer {
/** Low-speed Doppler estimator; no ESKF velocity or GNSS residual in its regression. */
class RadarAdapter
{
public:
  static constexpr int64_t kSyncNs = 5000000;
  static constexpr int64_t kFreshNs = 100000000;
  inline static const std::array<const char*, 4> frames{
      "radar_front", "radar_back", "radar_left", "radar_right"};
  using Cloud = sensor_msgs::msg::PointCloud2;
  using Point = RadarPoint;

  struct Bundle
  {
    int64_t stamp_ns = 0;
    std::vector<Point> points;
    std::array<size_t, 4> total{}, bad_quality{}, alias{};
  };

  struct Fit
  {
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    double inlier_fraction = 0.0;
    double condition = 0.0;
    Eigen::Matrix3d dz_dbg = Eigen::Matrix3d::Zero();
  };

  void staticTransforms(const tf2_msgs::msg::TFMessage& message);
  void resetFrames();
  std::optional<Bundle>
  ingest(size_t index, const Cloud::ConstSharedPtr& cloud, std::string& reason, int mask = 15, bool fa24_r0 = false, int64_t sync_ns = kSyncNs);
  /** Extrapolated speed guard, not stationary/zero-velocity classification. */
  static bool eligible(double wheel_mps,
                       const Eigen::Vector3d& predicted_base_v,
                       double displacement_m,
                       double delta_s,
                       bool kistler_y_available);
  static std::optional<Fit> estimate(const std::vector<Point>& points,
                                     const Eigen::Vector3d& omega_base,
                                     double wheel_seed_mps,
                                     std::string& reason,
                                     bool offline = false);

private:
  tf2::BufferCore static_tf_;
  std::array<Cloud::ConstSharedPtr, 4> pending_{};
  std::array<int64_t, 4> last_stamp_{};
  bool static_conflict_ = false;
  std::map<std::string, geometry_msgs::msg::TransformStamped> static_transforms_;
};
} // namespace eskf_localizer
