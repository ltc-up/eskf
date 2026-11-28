#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include <Eigen/Core>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <eav25_bsu_msgs/msg/kistler.hpp>
#include <eav25_bsu_msgs/msg/kistler_status.hpp>
#include <eav25_bsu_msgs/msg/wheels__speed_01.hpp>
#include <eav26_bsu_msgs/msg/psa_status.hpp>
#include <eav26_bsu_msgs/msg/wheel_speed.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <vectornav_msgs/msg/gps_group.hpp>
#include <vectornav_msgs/msg/imu_group.hpp>

#include "eskf_localizer/adapters/extrinsics_manager.hpp"
#include "eskf_localizer/adapters/gnss_adapter.hpp"
#include "eskf_localizer/adapters/imu_adapter.hpp"
#include "eskf_localizer/adapters/lidar_pose_adapter.hpp"
#include "eskf_localizer/adapters/output_adapter.hpp"
#include "eskf_localizer/adapters/velocity_adapter.hpp"
#include "eskf_localizer/core/delayed_replay.hpp"
#include "eskf_localizer/manager/health_monitor.hpp"
#include "eskf_localizer/manager/initialization_manager.hpp"
#include "eskf_localizer/manager/sensor_mode_manager.hpp"
#include "eskf_localizer/srv/get_historical_pose.hpp"
#include "eskf_localizer/srv/relocalize.hpp"
#include "eskf_localizer/srv/set_sensor_modes.hpp"

namespace eskf_localizer {

/**
 * @brief ROS 2 boundary for the single 15D ESKF instance.
 *
 * The node converts sensor messages into timestamped core events, manages
 * initialization and runtime source modes, then publishes the compatible
 * Odometry and sensor-motion interfaces. All stateful callbacks share
 * `mutex_`; the numerical core itself has no ROS message dependencies.
 */
class EskfNode : public rclcpp::Node
{
public:
  /**
   * @brief Construct subscriptions, managers, services and output adapters.
   * @param options ROS node options supplied by the executable or component manager.
   */
  explicit EskfNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~EskfNode() override;

private:
  // Construction phases keep parameter declaration, core wiring and ROS endpoints separate.
  void declareParameters();
  void configureCore();
  void registerParameterCallback();
  void createSubscriptions();
  void createServices();
  void createPublishers();

  // Sensor callbacks: validate message contracts and dispatch Header-time samples.
  void onImu(const ImuSample& sample, bool is_bosch);
  void enqueueImu(const ImuSample& sample, bool is_bosch);
  void enqueueInput(std::function<void()> process, bool is_imu, const char* source);
  void processQueuedInputs();
  void onLidar(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr message);
  void onGnss(const vectornav_msgs::msg::GpsGroup::SharedPtr message);
  void onKistler(const eav25_bsu_msgs::msg::Kistler::SharedPtr message);
  void onWheel(const eav26_bsu_msgs::msg::WheelSpeed::SharedPtr message);
  void onLegacyWheelTwist(const geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr message);
  void onLegacyWheelSource(const eav25_bsu_msgs::msg::Wheels_Speed_01::SharedPtr message);
  void onInitialPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr message);
  void onGlobalInitFinalPose(const geometry_msgs::msg::PoseStamped::SharedPtr message);
  void updateStationaryEvidence();
  void onRelocalize(const std::shared_ptr<eskf_localizer::srv::Relocalize::Request> request,
                    std::shared_ptr<eskf_localizer::srv::Relocalize::Response> response);

  // Initialization and event processing: preserve timestamp order and retry deferred updates.
  void tryInitialize();
  bool addEvent(const SensorEvent& event, const std::string& source);
  void traceLidarReplay(const SensorEvent& event, const ReplayResult& result,
                        const Estimate& prior, const Estimate& posterior,
                        int64_t frontier_before_ns, double replay_elapsed_ms);
  void traceKistlerReplay(const SensorEvent& event, const ReplayResult& result,
                          const Estimate& prior, const Estimate& posterior,
                          const Estimate& frontier_before, const Estimate& frontier_after,
                          int64_t frontier_before_ns, double replay_elapsed_ms);
  void retryPendingObservations();
  void recordEventResult(const SensorEvent& event,
                         const std::string& source,
                         const ReplayResult& result);
  void logGnssPosterior(const SensorEvent& event,
                        const ReplayResult& result,
                        const Estimate& before,
                        const Estimate& after,
                        const char* stage);
  void resolveVelocity(int64_t sensor_time_ns);
  bool resetToPose(const geometry_msgs::msg::PoseWithCovarianceStamped& message,
                   bool stationary_confirmed,
                   std::string& reason);
  void logLidarEvent(bool fused, const std::string& reason);

  // Reporting: health state separates filter state from source availability.
  TrackingState trackingState(int64_t now_ns) const;
  bool updateSimulationClockState(
      int64_t now_ns, std::chrono::steady_clock::time_point steady_now);
  void publishStatus();

  // Callback synchronization and event identity.
  std::mutex mutex_;
  struct QueuedInput
  {
    std::function<void()> process;
    bool is_imu = false;
    std::chrono::steady_clock::time_point received;
    uint64_t epoch = 0;
  };
  std::mutex imu_queue_mutex_;
  std::deque<QueuedInput> imu_queue_;
  std::atomic_uint64_t input_epoch_{0};
  std::optional<std::chrono::steady_clock::time_point> last_imu_receive_entry_;
  uint64_t imu_receive_count_window_ = 0;
  uint64_t imu_queue_dropped_window_ = 0;
  uint64_t input_queue_dropped_window_ = 0;
  size_t max_imu_queue_depth_window_ = 0;
  double max_imu_receive_gap_ms_window_ = 0.0;
  double max_imu_queue_wait_ms_window_ = 0.0;
  double max_input_queue_wait_ms_window_ = 0.0;
  /// Monotonic node-local identity; replay also rejects duplicate source/Header pairs.
  uint64_t next_id_ = 1;
  /// Runtime enable switch exposed by trigger_node.
  /// Formal publication is explicitly activated after a healthy initialized state.
  bool active_ = false;
  std::chrono::steady_clock::time_point active_since_steady_{};
  /// Latest Kistler status (`stst == 0`) and its sample Header time.
  bool kistler_good_ = false;
  /// True after a source-selected IMU sample has entered this node.
  bool have_imu_ = false;
  /// Last published health state; transition logs are emitted once per change.
  std::optional<TrackingState> last_reported_state_;
  /// ROS time progress is sampled on the wall timer so a deliberate bag pause
  /// can be distinguished from a real sensor outage without changing headers.
  int64_t last_clock_ros_ns_ = 0;
  std::chrono::steady_clock::time_point last_clock_advance_steady_{};
  bool simulation_clock_paused_ = false;
  int64_t active_since_ros_ns_ = 0;
  /// Last logged diagnostic categories; the 100 ms status timer logs only edges.
  std::map<std::string, std::string> last_receive_log_state_;
  std::map<std::string, std::string> last_source_log_state_;
  std::string last_sensor_health_log_state_;
  std::string last_vx_source_log_state_;
  std::string last_fusion_mode_log_state_;
  /// One-second summary counters; callback synchronization uses mutex_.
  std::chrono::steady_clock::time_point last_lidar_summary_ = std::chrono::steady_clock::now();
  std::chrono::steady_clock::time_point last_imu_summary_ = std::chrono::steady_clock::now();
  std::chrono::steady_clock::time_point last_health_summary_ = std::chrono::steady_clock::now();
  std::optional<std::chrono::steady_clock::time_point> last_imu_callback_entry_;
  uint64_t imu_callback_count_window_ = 0;
  uint64_t bosch_callback_count_window_ = 0;
  uint64_t vectornav_callback_count_window_ = 0;
  double max_imu_callback_gap_ms_window_ = 0.0;
  double max_imu_callback_elapsed_ms_window_ = 0.0;
  double max_imu_lock_wait_ms_window_ = 0.0;
  double max_imu_header_gap_ms_window_ = 0.0;
  double max_bosch_header_gap_ms_window_ = 0.0;
  double max_vectornav_header_gap_ms_window_ = 0.0;
  double max_replay_elapsed_ms_window_ = 0.0;
  std::string max_replay_source_window_;
  uint64_t max_replay_event_id_window_ = 0;
  size_t max_replay_event_count_window_ = 0;
  double max_pending_retry_elapsed_ms_window_ = 0.0;
  uint64_t pending_retry_events_window_ = 0;
  std::map<std::string, uint64_t> imu_selection_reasons_window_;
  int64_t last_bosch_header_ns_ = 0;
  int64_t last_vectornav_header_ns_ = 0;
  uint64_t imu_header_time_regressions_window_ = 0;
  uint64_t lidar_fused_window_ = 0;
  uint64_t lidar_rejected_window_ = 0;
  uint64_t lidar_deferred_window_ = 0;
  std::map<std::string, uint64_t> lidar_reject_reasons_window_;
  /// Most recent LiDAR measurement covariance/NIS actually committed by Replay.
  int64_t last_lidar_fused_stamp_ns_ = 0;
  Eigen::Vector3d last_lidar_fused_covariance_ = Eigen::Vector3d::Zero();
  double last_lidar_fused_nis_ = std::numeric_limits<double>::quiet_NaN();

  // Sensor cache times are original Header nanoseconds; velocity uses base_link axes in m/s.
  /// Latest KistlerStatus and raw Kistler/Wheel acquisition times, nanoseconds.
  int64_t kistler_status_ns_ = 0;
  int64_t last_wheel_ns_ = 0;
  int64_t last_kistler_ns_ = 0;
  /// Steady-clock processing time of the latest valid Kistler planar-speed sample.
  std::chrono::steady_clock::time_point last_kistler_steady_{};
  /// Receive time of the newest real EAV25 wheel packet used to validate the legacy conversion.
  std::chrono::steady_clock::time_point last_legacy_raw_wheel_steady_{};
  /// Last pose Header consumed by a successful explicit static epoch reset.
  int64_t last_relocalized_pose_ns_ = 0;
  /// Scan capture time of the latest successful global_init result.
  int64_t last_global_init_scan_ns_ = 0;
  int64_t last_used_global_init_scan_ns_ = 0;
  /// Start and latest sample of contiguous valid low-motion evidence.
  int64_t stationary_since_ns_ = 0;
  int64_t stationary_evidence_ns_ = 0;
  /// Latest source-selected IMU sample used for propagation and raw-motion output.
  ImuSample last_imu_;
  /// Steady-clock processing time of the latest selected real IMU sample.
  std::chrono::steady_clock::time_point last_selected_imu_steady_{};
  /// Selected vx/vy for compatibility output, expressed at the base_link reference point.
  Eigen::Vector2d last_velocity_ = Eigen::Vector2d::Zero();
  /// Header time and receive time of the selected longitudinal source used for static evidence.
  int64_t last_velocity_stamp_ns_ = 0;
  std::chrono::steady_clock::time_point last_velocity_steady_{};
  /// Identifies the source backing last_velocity_.x() so a source fault invalidates only its cache.
  bool last_velocity_from_wheel_ = false;
  /// False when selected vx/vy is not fresh enough to publish as compatibility motion.
  bool have_velocity_ = false;
  /// False until a valid Kistler vy sample exists in the active arbitration window.
  bool have_lateral_ = false;
  /// Most recent Wheel Header time selected/queued for a longitudinal update.
  int64_t last_wheel_selected_ns_ = 0;
  int64_t last_fused_kistler_vy_stamp_ns_ = 0;
  /// Latest raw Kistler vx for the low-speed mutual-exclusion rule, m/s.
  double last_kistler_vx_ = 0.0;
  /// Latest EAV26 wheel speed for Kistler fault comparison, m/s.
  double last_wheel_speed_m_s_ = std::numeric_limits<double>::quiet_NaN();
  /// Variance paired with selected compatibility velocity, (m/s)^2.
  double last_velocity_variance_ = 0.26;
  /// Latest EAV26 steering value used by wheel conversion, radians.
  double steering_rad_ = 0.0;
  /// Selects the legacy EAV25-derived Twist input instead of the native EAV26 subscription.
  std::atomic_bool use_legacy_wheel_twist_{false};
  /// Research-only GNSS epoch hypothesis; zero/false are the production defaults.
  int64_t gnss_time_shift_ns_ = 0;
  bool gnss_shadow_only_ = false;
  /// Research ablation gate for Kistler vy fusion; defaults to the production path.
  bool research_kistler_vy_enabled_ = true;
  /// Newest raw EAV25 wheel CAN time, nanoseconds; identity only, never converted here.
  uint64_t latest_legacy_raw_wheel_ns_ = 0;
  /// The source packet's wheel field used by wheel_velocity is finite and in protocol range.
  bool legacy_raw_wheel_valid_ = false;
  /// Raw EAV25 source time already represented by a fused legacy Twist.
  uint64_t last_legacy_fused_raw_wheel_ns_ = 0;
  /// Publication Header time of the last accepted legacy Twist, nanoseconds.
  int64_t last_legacy_wheel_output_ns_ = 0;

  // Cached planner context used only by the production-compatible GNSS AUTO rule.
  /// Planner trajectory selector and along-track distance; distance uses metres.
  double planner_traj_ = 0.0;
  double planner_s_ = 0.0;

  // Arbitration uses a 100 ms sensor-time window and permits one longitudinal source.
  /// Kistler vx samples held briefly for a contemporaneous Wheel fallback decision.
  std::deque<OpticalVelocityMeasurement> pending_optical_x_;
  /// Newest valid Wheel sample awaiting Kistler comparison or fallback timeout.
  std::optional<WheelVelocityMeasurement> pending_wheel_;

  /** @brief Original event retained until IMU history reaches its sensor Header time. */
  struct PendingObservation
  {
    SensorEvent event;
    std::string source;
    /// Last filter-time frontier at which an IMU-gap retry was attempted.
    int64_t last_retry_frontier_ns = 0;
  };

  /// Deferred non-IMU events; addEvent bounds this queue to prevent unbounded growth.
  std::deque<PendingObservation> pending_observations_;

  // State/covariance are IMU-origin/map referenced. DelayedReplay alone advances them
  // using source Header time; the manager owns initialization and health policy.
  Eigen::Vector3d imu_in_base_ = Eigen::Vector3d::Zero();
  /// Frozen process-noise and map-gravity configuration for the 15D core.
  ImuNoise noise_;
  std::unique_ptr<DelayedReplay> replay_;
  /// Pose/first-IMU latch; later pose heartbeats cannot reset a live filter.
  InitializationManager init_;
  /// Runtime switches for LiDAR, GNSS, Kistler and Wheel channels.
  SensorModeManager modes_;
  /// Per-source accepted/rejected counts and last accepted sensor times.
  HealthMonitor health_;

  // ROS adapters own message conversion and the cached static sensor transforms.
  std::unique_ptr<ExtrinsicsManager> extrinsics_;
  std::unique_ptr<ImuAdapter> bosch_adapter_;
  std::unique_ptr<ImuAdapter> vectornav_adapter_;
  std::unique_ptr<ImuInputManager> imu_input_;
  GnssAdapter gnss_adapter_;
  LidarPoseAdapter lidar_adapter_;
  VelocityAdapter velocity_adapter_;
  std::unique_ptr<OutputAdapter> output_;

  // Sensor subscriptions. Bosch retains depth 200; VectorNav retains its native-rate queue.
  rclcpp::CallbackGroup::SharedPtr imu_receive_group_;
  rclcpp::CallbackGroup::SharedPtr compute_group_;
  rclcpp::TimerBase::SharedPtr compute_timer_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr bosch_sub_;
  rclcpp::Subscription<vectornav_msgs::msg::ImuGroup>::SharedPtr vn_imu_sub_;
  rclcpp::Subscription<vectornav_msgs::msg::GpsGroup>::SharedPtr gnss_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr lidar_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr global_init_final_pose_sub_;
  rclcpp::Subscription<eav25_bsu_msgs::msg::Kistler>::SharedPtr kistler_sub_;
  rclcpp::Subscription<eav25_bsu_msgs::msg::KistlerStatus>::SharedPtr kistler_status_sub_;
  rclcpp::Subscription<eav26_bsu_msgs::msg::WheelSpeed>::SharedPtr wheel_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr legacy_wheel_sub_;
  rclcpp::Subscription<eav25_bsu_msgs::msg::Wheels_Speed_01>::SharedPtr legacy_wheel_source_sub_;
  rclcpp::Subscription<eav26_bsu_msgs::msg::PsaStatus>::SharedPtr steering_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr planner_sub_;

  // Runtime control and historical-state services.
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr trigger_;
  rclcpp::Service<eskf_localizer::srv::SetSensorModes>::SharedPtr mode_service_;
  rclcpp::Service<eskf_localizer::srv::GetHistoricalPose>::SharedPtr history_service_;
  rclcpp::Service<eskf_localizer::srv::Relocalize>::SharedPtr relocalize_service_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_cb_;

  // Public diagnostic outputs and periodic state report.
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

} // namespace eskf_localizer
