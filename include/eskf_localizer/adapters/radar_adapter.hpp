#pragma once
#include "eskf_localizer/measurements/velocity.hpp"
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

  // Construct a sensor-only measurement after the causal queue releases a bundle.
  // The caller supplies the actual evidence availability time, not a restamped Header.
  static RadarLateralMeasurement
  measurement(const Bundle& bundle, double lateral_stddev_mps, int64_t evidence_available_ns);

  void staticTransforms(const tf2_msgs::msg::TFMessage& message);
  void resetFrames();
  std::optional<Bundle> ingest(size_t index,
                               const Cloud::ConstSharedPtr& cloud,
                               std::string& reason,
                               int64_t sync_ns = kSyncNs);

private:
  tf2::BufferCore static_tf_;
  std::array<Cloud::ConstSharedPtr, 4> pending_{};
  std::array<int64_t, 4> last_stamp_{};
  bool static_conflict_ = false;
  std::map<std::string, geometry_msgs::msg::TransformStamped> static_transforms_;
};
} // namespace eskf_localizer
