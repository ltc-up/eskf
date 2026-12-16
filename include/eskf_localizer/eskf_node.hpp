#pragma once

#include <atomic>
#include <array>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>

#include <Eigen/Core>
#include "eskf_localizer/msg/lidar_match.hpp"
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
#include "eskf_localizer/state_estimator.hpp"
#include "eskf_localizer/output_predictor.hpp"
#include "eskf_localizer/diagnostics.hpp"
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
  void onLidar(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr message,
               const msg::LidarMatch* match = nullptr);
  bool lidar_preserve_invalid_ = false;
  rclcpp::Subscription<msg::LidarMatch>::SharedPtr lidar_match_sub_;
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
  bool addEvent(const SensorEvent& event, const std::string& source,
                const SensorEvent& shadow_event);
  void consumeSubmission(const StateEstimator::Submission& report);
  void recordEventResult(const StateEstimator::CompletedEvent& completed);
  void publishScheduledCandidate(const ImuSample& committed_imu, bool source_switched);
  void publishComparisonCandidates(const ImuSample& committed_imu, bool reset_epoch);
  void publishVelocityReports(const StateEstimator::VelocityReports& reports);
  void compareShadowState(const std::string& source, uint64_t event_id = 0,
                          bool accepted = true, const std::string& reason = "");
  void compareShadowSubmissions(const std::string& source,
      const std::vector<StateEstimator::Submission>& primary,
      const std::vector<StateEstimator::Submission>& shadow);
  bool resetToPose(const geometry_msgs::msg::PoseWithCovarianceStamped& message,
                   bool stationary_confirmed,
                   std::string& reason);
  void logLidarEvent(bool fused, const std::string& reason);

  // Reporting: health state separates filter state from source availability.
  TrackingState trackingState(int64_t now_ns) const;
  int64_t activeElapsedNs(int64_t now_ns,
      std::chrono::steady_clock::time_point steady_now) const;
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
  double planner_traj_ = 0.0;
  double planner_s_ = 0.0;

  // State/covariance are IMU-origin/map referenced. DelayedReplay alone advances them
  // using source Header time; the manager owns initialization and health policy.
  Eigen::Vector3d imu_in_base_ = Eigen::Vector3d::Zero();
  /// Frozen process-noise and map-gravity configuration for the 15D core.
  std::unique_ptr<StateEstimator> estimator_;
  /// Opt-in identical estimator, fed the same post-adapter inputs in callback order.
  std::unique_ptr<StateEstimator> shadow_estimator_;
  std::ofstream shadow_trace_file_;
  std::ofstream shadow_event_file_;
  std::ofstream shadow_seed_trace_file_;
  std::ofstream map_pose_pair_passthrough_file_;
  std::string shadow_trace_path_;
  uint64_t shadow_comparison_count_ = 0;
  uint64_t shadow_mismatch_count_ = 0;
  uint64_t shadow_state_mismatch_count_ = 0;
  uint64_t shadow_event_mismatch_count_ = 0;
  int shadow_gain_mode_ = 0;
  bool shadow_expected_divergence_{false};
  std::string shadow_first_mismatch_;
  int64_t shadow_last_trace_stamp_ns_{std::numeric_limits<int64_t>::min()};
  int64_t shadow_trace_period_ns_{1000000000LL};
  bool shadow_trace_every_mismatch_{true};
  struct ResearchMapPose
  {
    int64_t header_ns = 0;
    Eigen::Vector3d p = Eigen::Vector3d::Zero();
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  };
  struct ResearchMapPosePair
  {
    ResearchMapPose map_a;
    ResearchMapPose map_b;
  };
  std::unordered_map<uint64_t, ResearchMapPosePair> research_map_pose_pairs_;
  int64_t research_map_pose_start_ns_ = 0;
  int64_t research_map_pose_end_ns_ = 0;
  uint64_t research_map_pose_applied_primary_ = 0;
  uint64_t research_map_pose_applied_shadow_ = 0;
  uint64_t research_map_pose_missing_ = 0;
  uint64_t research_map_pose_passthrough_ = 0;
  int64_t research_map_pose_expected_passthrough_ = -1;
  int64_t shadow_event_trace_start_ns_ = 0;
  int64_t shadow_event_trace_end_ns_ = 0;
  int64_t last_shadow_seed_trace_ns_ = 0;
  std::unique_ptr<OutputPredictor> output_predictor_;
  std::array<std::unique_ptr<OutputPredictor>, 4> comparison_predictors_;
  std::unique_ptr<OutputPredictor> joint_comparison_predictor_;
  char output_mode_ = 'A';
  bool formal_100hz_ = false;
  int64_t last_formal_output_ns_ = 0;
  int64_t next_output_ns_ = 0;
  std::array<int64_t, 11> comparison_next_ns_{};
  int64_t last_candidate_imu_ns_ = 0;
  /// Latest accepted initial/relocalization pose; candidate predictors cannot cross it.
  int64_t last_candidate_pose_epoch_ns_ = 0;
  std::ofstream event_trace_file_;
  std::ofstream kistler_gain_file_;
  std::ofstream lidar_header_yaw_file_;
  int64_t event_trace_start_ns_ = 0;
  int64_t event_trace_end_ns_ = 0;
  /// I10-P3 research-only full-state snapshot trace; empty disables it.
  std::ofstream state_trace_file_;
  std::ofstream seed_trace_file_;
  std::uint64_t seed_trace_sequence_ = 0;
  int64_t last_state_trace_ns_ = 0;
  int64_t last_state_trace_header_ns_ = 0;
  // I10-P3 fixed-input diagnostic only; disabled in every production configuration.
  std::string static_lidar_ablation_ = "off";
  int64_t static_lidar_start_ns_ = 0;
  int64_t static_lidar_end_ns_ = 0;
  bool posterior_perturb_enabled_ = false;
  bool posterior_perturb_done_ = false;
  double posterior_perturb_at_s_ = 0.0;
  int64_t first_lidar_header_ns_ = 0;
  Eigen::Vector3d posterior_perturb_dp_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d posterior_perturb_dtheta_ = Eigen::Vector3d::Zero();

  // ROS adapters own message conversion and the cached static sensor transforms.
  std::unique_ptr<ExtrinsicsManager> extrinsics_;
  std::unique_ptr<ImuAdapter> bosch_adapter_;
  std::unique_ptr<ImuAdapter> vectornav_adapter_;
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
  std::unique_ptr<Diagnostics> diagnostics_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

} // namespace eskf_localizer
