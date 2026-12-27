#pragma once
#include "eskf_localizer/estimation/rear_tracker.hpp"
#include "eskf_localizer/estimation/local_motion.hpp"

#include <atomic>
#include <array>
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
#include <unordered_map>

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
#include "eskf_localizer/adapters/radar_adapter.hpp"
#include "eskf_localizer/estimation/state_estimator.hpp"
#include "eskf_localizer/estimation/causal_observation_queue.hpp"
#include "eskf_localizer/estimation/output_predictor.hpp"
#include "eskf_localizer/estimation/ndt_stuck_gate.hpp"
#include "eskf_localizer/estimation/ndt_profile_metadata_reader.hpp"
#include "eskf_localizer/ros/diagnostics.hpp"
#include "eskf_localizer/srv/get_historical_pose.hpp"
#include "eskf_localizer/srv/relocalize.hpp"
#include "eskf_localizer/srv/set_sensor_modes.hpp"

namespace eskf_localizer {

constexpr size_t inputLimit(bool control)
{
  return control ? 2048 : 2046;
}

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

private:
  friend class InputQueueTest;
  // Construction phases keep parameter declaration, core wiring and ROS endpoints separate.
  void declareParameters();
  void configureCore();
  void registerParameterCallback();
  void createSubscriptions();
  void createServices();
  void createPublishers();

  // Sensor callbacks: validate message contracts and dispatch Header-time samples.
  void onImu(const ImuSample& sample, bool is_bosch);
  void enqueueImu(const ImuSample& sample, bool is_bosch, uint64_t epoch);
  void enqueueInput(uint64_t epoch,
                    std::function<void()> process,
                    bool is_imu,
                    const char* source,
                    bool control = false);
  void processQueuedInputs();
  void onLidar(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr message);
  void processLidarLocked(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr& message,
                          const std::optional<NdtScanMetadata>& metadata,
                          const std::string& metadata_status);
  void flushPendingLidar();
  struct PendingLidarInput
  {
    geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr message;
    std::chrono::steady_clock::time_point received;
    int64_t stamp_ns = 0;
  };
  struct LidarEntryDiagnostic
  {
    NdtScanMetadata metadata;
    bool metadata_available = false;
    std::string metadata_status = "gate_disabled";
    bool gate_evaluated = false;
    bool high_speed_valid = false;
    bool stuck_suspect = false;
    std::string gate_status = "DISABLED";
    size_t history_size = 0;
    double residual_m = std::numeric_limits<double>::quiet_NaN();
    double median_offset_x_m = std::numeric_limits<double>::quiet_NaN();
    double median_offset_y_m = std::numeric_limits<double>::quiet_NaN();
    double speed_mps = std::numeric_limits<double>::quiet_NaN();
    double corr_xy_m = std::numeric_limits<double>::quiet_NaN();
    double iterations = std::numeric_limits<double>::quiet_NaN();
    double offset_x_m = std::numeric_limits<double>::quiet_NaN();
    double offset_y_m = std::numeric_limits<double>::quiet_NaN();
  };
  std::deque<PendingLidarInput> pending_lidar_;
  std::unordered_map<int64_t, LidarEntryDiagnostic> lidar_entry_diag_;
  NdtStuckGate ndt_gate_;
  std::unique_ptr<NdtProfileMetadataReader> ndt_metadata_reader_;
  bool ndt_gate_enabled_ = false;
  double ndt_metadata_wait_ms_ = 0.0;
  size_t ndt_max_pending_scans_ = 16;
  void resetLidarGateState();
  bool lidar_preserve_invalid_ = false;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr lidar_observation_pub_;
  void onGnss(const vectornav_msgs::msg::GpsGroup::SharedPtr message);
  void onKistler(const eav25_bsu_msgs::msg::Kistler::SharedPtr message);
  void onWheel(const eav26_bsu_msgs::msg::WheelSpeed::SharedPtr message);
  void onLegacyWheelTwist(const geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr message);
  void onLegacyWheelSource(const eav25_bsu_msgs::msg::Wheels_Speed_01::SharedPtr message);
  void onInitialPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr message);
  void onGlobalInitFinalPose(const geometry_msgs::msg::PoseStamped::SharedPtr message);
  void onRelocalize(const std::shared_ptr<eskf_localizer::srv::Relocalize::Request> request,
                    std::shared_ptr<eskf_localizer::srv::Relocalize::Response> response);

  // Initialization and event processing: preserve timestamp order and retry deferred updates.
  void tryInitialize();
  void logInitializationReport();
  /** @brief Fulfil a persistent activation request as soon as health allows. */
  bool tryActivate();
  bool addEvent(const SensorEvent& event, const std::string& source);
  void consumeSubmission(const StateEstimator::Submission& report);
  void recordEventResult(const StateEstimator::CompletedEvent& completed);
  void publishVelocityReports(const StateEstimator::VelocityReports& reports);
  bool resetToPose(const geometry_msgs::msg::PoseWithCovarianceStamped& message,
                   bool stationary_confirmed,
                   std::string& reason);
  void logLidarEvent(bool fused, const std::string& reason);

  // Reporting: health state separates filter state from source availability.
  TrackingState trackingState(int64_t now_ns) const;
  int64_t activeElapsedNs(int64_t now_ns, std::chrono::steady_clock::time_point steady_now) const;
  bool updateSimulationClockState(int64_t now_ns, std::chrono::steady_clock::time_point steady_now);
  void runStatusTick();
  // Independent FA20 shadow output. No filter/Seed feedback.
  void publishC20Shadow(const ImuSample& imu, bool source_switched, const Estimate* formal);
  bool handover_history_ = false;
  LocalMotion local_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr local_status_;
  RearTracker d_;
  bool d_begin_ = true;
  int64_t d_input_ns_ = 0;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr d_status_;
  rclcpp::TimerBase::SharedPtr d_watchdog_;
  void checkDDelivery(int64_t now_ns);
  void reportD(int64_t stamp, RearTracker::Status status, double residual = -1., bool stale = false);
  void trackD(const ImuSample& imu, const Estimate& formal, const Estimate& aligned, bool switched);
  std::unique_ptr<OutputPredictor> c20_shadow_;
  int64_t shadow_next_ns_ = 0, shadow_last_imu_ns_ = 0, shadow_pose_epoch_ns_ = 0;

  // Callback synchronization and event identity.
  // Protects the estimator plus publication/epoch state. If both locks are needed,
  // take this one before the input queue lock. Never execute queued work under the latter.
  std::mutex mutex_;

  struct QueuedInput
  {
    std::function<void()> process;
    bool is_imu = false;
    std::chrono::steady_clock::time_point received;
    uint64_t epoch = 0;
  };

  // Only the mutually exclusive compute group reads or writes these timestamps.
  std::chrono::steady_clock::time_point event_received_{};
  int64_t last_compute_ros_ns_ = 0;
  std::mutex imu_queue_mutex_;
  std::deque<QueuedInput> imu_queue_;
  std::atomic_uint64_t input_epoch_{0};
  std::optional<std::chrono::steady_clock::time_point> last_imu_receive_entry_;
  uint64_t imu_receive_count_window_ = 0;
  uint64_t imu_queue_dropped_window_ = 0;
  uint64_t input_queue_dropped_window_ = 0;
  uint64_t input_queue_dropped_total_ = 0;
  uint64_t clock_rewinds_ = 0;
  size_t max_imu_queue_depth_window_ = 0;
  double max_imu_receive_gap_ms_window_ = 0.0;
  double max_imu_queue_wait_ms_window_ = 0.0;
  double max_input_queue_wait_ms_window_ = 0.0;
  /// Runtime enable switch exposed by trigger_node.
  /// Formal publication is explicitly activated after a healthy initialized state.
  bool active_ = false;
  /// Persists until cancelled; activation happens automatically once health allows.
  bool activation_requested_ = false;
  std::string activation_wait_reason_;
  uint64_t last_init_report_serial_ = 0;
  /// Independent 100 Hz cadence for the internal seed stream.
  int64_t last_seed_output_ns_ = 0;
  std::chrono::steady_clock::time_point active_since_steady_{};
  /// Latest Kistler status (`stst == 0`).
  int64_t active_since_ros_ns_ = 0;
  /// One-second summary counters; callback synchronization uses mutex_.
  std::chrono::steady_clock::time_point last_diagnostics_summary_{};
  double max_replay_elapsed_ms_window_ = 0.0;
  uint64_t lidar_fused_window_ = 0;
  uint64_t lidar_rejected_window_ = 0;
  uint64_t lidar_deferred_window_ = 0;
  std::map<std::string, uint64_t> lidar_reject_reasons_window_;

  /// Latest EAV26 steering value used by wheel conversion, radians.
  double steering_rad_ = 0.0;
  std::array<double, 2> kistler_axis_variance_m2s2_{{0.26, 0.26}};
  /// Selects the legacy EAV25-derived Twist input instead of the native EAV26 subscription.
  std::atomic_bool use_legacy_wheel_twist_{false};

  // Cached planner context used only by the production-compatible GNSS AUTO rule.
  /// Planner trajectory selector and along-track distance; distance uses metres.
  double gnss_time_std_s_ = 0.;
  int64_t gnss_delay_ns_ = 0;
  int64_t planner_received_ns_ = 0;
  double plannerTrajectory(int64_t now_ns) const;
  double planner_traj_ = 0.0;
  double planner_s_ = 0.0;

  // State/covariance are IMU-origin/map referenced. DelayedReplay alone advances them
  // using source Header time; the manager owns initialization and health policy.
  Eigen::Vector3d imu_in_base_ = Eigen::Vector3d::Zero();
  /// Frozen process-noise and map-gravity configuration for the 15D core.
  std::unique_ptr<StateEstimator> estimator_;
  bool formal_100hz_ = false;
  int64_t last_formal_output_ns_ = 0;
  // ROS adapters own message conversion and the cached static sensor transforms.
  std::unique_ptr<ExtrinsicsManager> extrinsics_;
  std::unique_ptr<ImuAdapter> bosch_adapter_;
  std::unique_ptr<ImuAdapter> vectornav_adapter_;
  GnssAdapter gnss_adapter_;
  LidarPoseAdapter lidar_adapter_;
  VelocityAdapter velocity_adapter_;
  bool radar_enabled_ = false;
  double radar_lateral_stddev_ = .1;
  std::deque<int64_t> radar_optical_;
  RadarPolicy radar_policy_;
  RadarGate radar_gate_;
  RadarFitOptions radar_options_;
  bool radar_corrected_ = false;
  bool radar_fa24_r0_ = false;
  bool radar_handoff_enabled_ = false;
  int64_t radar_sync_ns_ = RadarAdapter::kSyncNs;
  std::string radar_research_role_ = "legacy";
  std::unique_ptr<RadarAdapter> radar_adapter_;
  std::array<rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr,4> radar_subs_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr radar_tf_sub_;
  void onRadar(size_t index,const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud);
  using PendingRadar = CausalObservationQueue<RadarAdapter::Bundle>;
  PendingRadar pending_radar_;
  void drainRadar();
  void processRadarBundle(const RadarAdapter::Bundle& bundle);
  void rejectPendingRadar(PendingRadar::Decision decision, int64_t stamp_ns);
  struct RadarWheelEvidence {int64_t stamp_ns;double median_mps;double max_mps;};
  std::deque<RadarWheelEvidence> radar_wheel_history_;
  void observeRadarWheel(int64_t t,std::array<double,4> rates);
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

  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr parameter_post_cb_;
  bool simulation_time_ = false;

  // Public diagnostic outputs and periodic state report.
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  std::unique_ptr<Diagnostics> diagnostics_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

} // namespace eskf_localizer
