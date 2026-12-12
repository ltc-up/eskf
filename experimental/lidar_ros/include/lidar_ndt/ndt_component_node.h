#ifndef SRC_ndt_component_node_H_
#define SRC_ndt_component_node_H_

// 局部地图管理器（从 offline_map 迁移至 lidar_ndt 内部）
#include "lidar_ndt/local_map_manager.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include "lidar_ndt/frame_execution.h"
#include <thread>
#include <string>
#include <Eigen/Core>
#include <Eigen/Geometry>

#include <rclcpp/rclcpp.hpp>
#include "eskf_localizer/msg/lidar_match.hpp"

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float32.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <pcl/common/eigen.h>

#include "vectornav_msgs/msg/common_group.hpp"

#include "lidar_ndt/ndt_process.h"
#include "lidar_ndt/runtime_profiling.h"
#include "lidar_ndt/research_snapshot_capture.h"

namespace a2rl_lidar_ndt
{

/** Pose sample indexed by its sensor timestamp for LiDAR-time seed lookup. */
struct TimedPos
{
  double sys_time;        // Wall-clock receipt time [s].
  double sensor_time;     // Message timestamp [s].
  Eigen::Vector3f pos_data;
  Eigen::Vector3f rpy_data;
  Eigen::Quaternionf quat_data;

  TimedPos(double sys_time, const nav_msgs::msg::Odometry::SharedPtr & data)
  : sys_time(sys_time),
    sensor_time(data->header.stamp.sec + data->header.stamp.nanosec * 1e-9)
  {
    pos_data << data->pose.pose.position.x, data->pose.pose.position.y, data->pose.pose.position.z;
    quat_data = Eigen::Quaternionf(
      data->pose.pose.orientation.w, data->pose.pose.orientation.x,
      data->pose.pose.orientation.y, data->pose.pose.orientation.z);
    Eigen::Affine3f affine(quat_data);
    pcl::getEulerAngles(affine, rpy_data(0), rpy_data(1), rpy_data(2));
  }

  TimedPos(
    double sys_time, double sensor_time, const Eigen::Vector3f & pos,
    const Eigen::Vector3f & rpy, const Eigen::Quaternionf & quat)
  : sys_time(sys_time), sensor_time(sensor_time), pos_data(pos), rpy_data(rpy), quat_data(quat)
  {}

  TimedPos()
  : sys_time(0.0), sensor_time(0.0), pos_data(Eigen::Vector3f::Zero()),
    rpy_data(Eigen::Vector3f::Zero()), quat_data(Eigen::Quaternionf::Identity())
  {}
};

/**
 * @brief ROS orchestration for fused LiDAR, map snapshots, matching, and publishing.
 *
 * The component owns one OfflineMapManager worker and one matching thread. It
 * never exposes CUDA resources; all GPU ownership remains in NdtRegistration CUDA mode.
 */
class NDTComponent : public rclcpp::Node
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  NDTComponent(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions().use_intra_process_comms(true));

  void LidarInit();

  void EKFInit();

  void CommonInit();

  void PositionReferenceInit();

  void VerifyPositionReferenceTf();

  ~NDTComponent();

private:
  /**
   * @brief Queues the latest upstream fused LiDAR frame for the matching thread.
   * @param pc_uptr Fused PointCloud2 in the configured LiDAR source frame.
   */
  void FusionLidarCallback(std::unique_ptr<sensor_msgs::msg::PointCloud2> pc_uptr);

  /**
   * @brief Caches an EKF pose sample for timestamp-aligned registration seeds.
   * @param ekf_msg EKF odometry in the configured map/base frames.
   */
  void EKFCallback(const nav_msgs::msg::Odometry::SharedPtr ekf_msg);

  /** @brief Caches Common/INS pose samples when it is the configured seed source. */
  void CommonCallback(const vectornav_msgs::msg::CommonGroup::SharedPtr common_msg);


  /**
   * @brief 获取当前时间戳（秒）
   *
   * @return double 当前时间戳（秒）
   */
  static double nowWallSec();

private:
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr ndt_preprocess_time_pub_;
  /** @brief Monitor the fused LiDAR and active pose source. */
  void aliveTimerCb();

  /**
   * @brief Finds the pose sample nearest to a LiDAR timestamp.
   * @param t_hdr LiDAR message timestamp [s].
   * @param pos_data Timestamp-indexed EKF or Common samples.
   * @param pos_data_mutex Guards pos_data.
   * @param nearest_pos Output nearest sample.
   * @return True when a sample exists.
   */
  bool GetNearestPosData(
    double t_hdr, std::map<double, TimedPos> & pos_data_, std::mutex & pos_data_mutex_,
    TimedPos & nearest_pos);

  // ---------- 双线程相关 ----------
  /// @brief Consumes fused frames, obtains a map snapshot, matches, and publishes measurements.
  struct FrameContext
  {
    std::uint64_t frame_id = 0;
    std::unique_ptr<sensor_msgs::msg::PointCloud2> lidar_msg;
    rclcpp::Time stamp;
    TimedPos seed;
    Eigen::Isometry3f seed_transform = Eigen::Isometry3f::Identity();
    LocalMapSnapshot::ConstPtr snapshot;
    RegistrationActiveRegion active_region;
  };

  rclcpp::Publisher<eskf_localizer::msg::LidarMatch>::SharedPtr lidar_match_pub_;

  struct FrameComputeResult
  {
    bool preprocessing_ok = false;
    bool registration_called = false;
    bool measurement_valid = false;
    std::size_t raw_points = 0, source_points = 0;
    LmmPointCloudConstPtr source_cloud;
    double preprocess_ms = 0.0, matching_ms = 0.0;
    Eigen::Isometry3f ndt_pose = Eigen::Isometry3f::Identity();
    RegistrationResult registration;
    float fitness = 0.0F, probability = 0.0F;
    int iterations = 0;
    const char * preprocess_error = nullptr;
  };

  void matchThreadFunc();
  bool prepareFrameContext(FrameContext & context);
  FrameComputeResult executeFrame(const FrameContext & context);
  void finalizeFrame(const FrameContext & context, FrameComputeResult & result);

  // Dispatcher-only history; never reset by frame-worker destruction.
  std::int64_t previous_stamp_ns_ = 0;
  std::chrono::steady_clock::time_point previous_processed_{};
  std::uint64_t previous_drop_total_ = 0;
  std::chrono::steady_clock::time_point last_ndt_success_log_{};

private:
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr fusion_lidar_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ekf_sub_;
  rclcpp::Subscription<vectornav_msgs::msg::CommonGroup>::SharedPtr common_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  /// @brief NDT measurement published to the EKF in the map frame.
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr ndt_process_pose_with_covariance_pub_;

  /// @brief Reentrant callback group for subscriptions.
  rclcpp::CallbackGroup::SharedPtr callback_group_;

  /// @brief Subscription options bound to callback_group_.
  rclcpp::SubscriptionOptions sub_options_;

  /// @brief VectorNav IMU-to-base transform.
  Eigen::Isometry3f transform_VECIMUtoBASELINK_;

  /// @brief VectorNav attitude-to-base transform.
  Eigen::Isometry3f transform_VECATTITUDEtoBASELINK_;

  /// TF is authoritative for the position-prior lever arm; YAML is startup fallback.
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  Eigen::Vector3f position_prior_offset_base_ = Eigen::Vector3f::Zero();
  Eigen::Vector3f position_prior_yaml_offset_ = Eigen::Vector3f::Zero();
  std::string base_frame_id_ = "base_link";
  std::string position_prior_frame_id_ = "vectornav_enu";
  bool position_prior_tf_verified_{false};
  rclcpp::TimerBase::SharedPtr position_prior_tf_check_timer_;
  std::mutex position_prior_mutex_;

  /// @brief Guards timestamp-indexed EKF pose samples.
  std::mutex ekf_data_mutex_;
  double last_ekf_sensor_time_ = 0.0;

  /// @brief Guards timestamp-indexed Common pose samples.
  std::mutex common_data_mutex_;
  double last_common_sensor_time_ = 0.0;

  /// @brief Fused LiDAR callback count consumed by the liveness timer.
  std::atomic_uint32_t fusion_lidar_update_cnt_;

  /// @brief EKF pose history keyed by sensor timestamp.
  std::map<double, TimedPos> ekf_data_;
  std::atomic_uint32_t ekf_data_update_cnt_;

  /// @brief Common/INS pose history keyed by sensor timestamp.
  std::map<double, TimedPos> common_data_;
  std::atomic_uint32_t common_data_update_cnt_;


  /// @brief Registration facade that owns the CUDA or NDT-OMP backend.
  std::shared_ptr<NDTProcess> ndt_matcher_;
  /// @brief Background local-map worker; snapshots are immutable to matching.
  std::unique_ptr<LocalMapManager> offline_map_manager_;

  /// @brief Enables expensive RViz conversion and debug publication.
  bool rviz_debug_ = false;

  std::string ndt_line_search_mode_ = "gll";
  int gll_window_size_ = 3;
  double zh_eta_ = 0.85;

  /// @brief Output map frame for poses and RViz clouds.
  std::string pc_map_frame_ = "map";

  /// @brief Maximum absolute sensor-time distance from a scan to its registration seed [s].
  double seed_max_age_s_ = 0.12;

  /// @brief RViz publisher for the immutable active local-map snapshot.
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr local_point_cloud_map_pub_;

  /// @brief RViz publisher for the scan transformed by the registration result.
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr merged_point_cloud_scan_pub_;

  /// @brief RViz-only NDT matching duration, in milliseconds.
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr ndt_matching_time_pub_;

  /// @brief RViz-only backend score publisher.
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr ndt_score_pub_;

  /// @brief RViz-only transformation-probability publisher.
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr ndt_probability_pub_;

  /// @brief RViz-only iteration-count publisher.
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr ndt_iteration_pub_;

  /// @brief RViz-only EKF speed publisher in km/h.
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr ndt_velocity_pub_;

  /// @brief Selects Common/INS instead of EKF as the timestamp-aligned seed source.
  bool use_common_ = false;

private:
  /// @brief Matching worker; callbacks only enqueue the latest fused scan.
  std::thread match_thread_;

  /// @brief 线程停止标志，用于安全退出
  std::atomic<bool> stop_threads_{false};

  LatestLidarMailbox lidar_mailbox_;
  RuntimeProfilingWriter runtime_profiling_;
  ResearchSnapshotCapture research_snapshot_capture_;
  bool enable_profiling_ = false;
  bool pcl_fit_fallback_warning_emitted_ = false;

  /// @brief LocalMapManager configuration read from the unchanged YAML contract.
  double grid_cell_size_ = 20.0;
  double map_update_threshold_ = 10.0;
  double local_box_size_x_ = 400.0;
  double local_box_size_y_ = 400.0;
  double local_box_min_z_ = -10.0;
  double local_box_max_z_ = 30.0;
  double local_cylinder_radius_ = 120.0;
  double local_cylinder_low_z_ = -10.0;
  double local_cylinder_high_z_ = 30.0;
  bool use_cylinder_filter_ = true;
  double downsample_size_ = 0.8;
};

}  // namespace a2rl_lidar_ndt

#endif  // SRC_ndt_component_node_H_
