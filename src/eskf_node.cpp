#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <cstdio>
#include <iomanip>
#include <sstream>
#include <utility>

#include <rcl_interfaces/msg/set_parameters_result.hpp>

#include "eskf_localizer/eskf_node.hpp"
#include "eskf_localizer/adapters/sensor_adapter.hpp"
#include "eskf_localizer/sim8_credibility_supervisor.hpp"

namespace eskf_localizer {
using std::placeholders::_1;

namespace {

/// Maximum lead an observation may wait for matching IMU coverage before retry.
/// Existing fixed ENU origin used by the VectorNav position adapter, degrees/metres.
constexpr double kGnssOriginLatitudeDeg = 24.4710399;
constexpr double kGnssOriginLongitudeDeg = 54.605548;
constexpr double kGnssOriginAltitudeM = 0.0;
/// global_init publishes the pose only after BBS/NDT succeeds, with Header=publish time.
/// Five seconds allows callback/compute scheduling while rejecting an old transient-local latch.
constexpr int64_t kGlobalInitPoseFreshnessNs = 5000000000LL;
/// Bounded receive-to-filter FIFO for all sensor and initialization events.
constexpr size_t kMaxQueuedInputs = 2048;
constexpr size_t kMaxInputsPerTick = 16;
constexpr auto kComputeTickBudget = std::chrono::milliseconds(3);

} // namespace

/**
 * @brief Declare runtime contracts and construct the node's adapters and ROS endpoints.
 * @param options ROS node options supplied by executable or component manager.
 */
EskfNode::EskfNode(const rclcpp::NodeOptions& options)
    : Node("eskf_localizer", options),
      gnss_adapter_(kGnssOriginLatitudeDeg, kGnssOriginLongitudeDeg, kGnssOriginAltitudeM)
{
  declareParameters();
  configureCore();
  registerParameterCallback();
  createSubscriptions();
  compute_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  createServices();
  createPublishers();
  compute_timer_ = create_wall_timer(std::chrono::milliseconds(1),
                                     std::bind(&EskfNode::processQueuedInputs, this),
                                     compute_group_);
}

EskfNode::~EskfNode()
{
  if (shadow_trace_file_) shadow_trace_file_.flush();
  if (shadow_event_file_) shadow_event_file_.flush();
  if (shadow_seed_trace_file_) shadow_seed_trace_file_.flush();
  if (map_pose_pair_passthrough_file_) map_pose_pair_passthrough_file_.flush();
  if (shadow_trace_path_.empty()) return;
  const bool pose_pair_complete = research_map_pose_pairs_.empty() ||
      (research_map_pose_missing_ == 0 &&
       research_map_pose_applied_primary_ == research_map_pose_pairs_.size() &&
       research_map_pose_applied_shadow_ == research_map_pose_pairs_.size() &&
       research_map_pose_expected_passthrough_ >= 0 &&
       research_map_pose_passthrough_ == static_cast<uint64_t>(research_map_pose_expected_passthrough_));
  std::ofstream qualification(shadow_trace_path_ + ".qualification.json",
                              std::ios::out | std::ios::trunc);
  if (!qualification) return;
  qualification << "{\n  \"status\": \""
      << (shadow_expected_divergence_ ?
          (shadow_event_mismatch_count_ == 0 && shadow_comparison_count_ > 0 && pose_pair_complete ?
              "DIAGNOSTIC_DIVERGENCE" : "FAIL") :
          (shadow_gain_mode_ != 0 ? (pose_pair_complete ? "ABLATION" : "FAIL") :
           (shadow_mismatch_count_ == 0 && shadow_comparison_count_ > 0 && pose_pair_complete ?
                "PASS" : "FAIL")))
      << "\",\n  \"shadow_gain_mode\": " << shadow_gain_mode_
      << ",\n  \"comparisons\": " << shadow_comparison_count_
      << ",\n  \"mismatches\": " << shadow_mismatch_count_
      << ",\n  \"state_mismatches\": " << shadow_state_mismatch_count_
      << ",\n  \"event_identity_mismatches\": " << shadow_event_mismatch_count_
      << ",\n  \"expected_divergence\": " << (shadow_expected_divergence_ ? "true" : "false")
      << ",\n  \"first_mismatch\": \"" << shadow_first_mismatch_ << "\",\n"
      << "  \"research_map_pose_pair_count\": " << research_map_pose_pairs_.size() << ",\n"
      << "  \"research_map_pose_primary_applied\": " << research_map_pose_applied_primary_ << ",\n"
      << "  \"research_map_pose_shadow_applied\": " << research_map_pose_applied_shadow_ << ",\n"
      << "  \"research_map_pose_missing\": " << research_map_pose_missing_ << ",\n"
      << "  \"research_map_pose_passthrough\": " << research_map_pose_passthrough_ << ",\n"
      << "  \"research_map_pose_expected_passthrough\": " << research_map_pose_expected_passthrough_ << "\n}\n";
}

/** @brief Declare configurable topics, modes, timing and transform fallbacks. */
void EskfNode::declareParameters()
{
  // Declare the public topic and mode contract first, followed by timing and
  // fixed sensor-transform defaults. YAML/launch overrides are applied by ROS.
  declare_parameter("topics.bosch_imu", std::string("/sensor/bosch/imu"));
  declare_parameter("topics.vectornav_imu", std::string("/vectornav/raw/imu"));
  declare_parameter("topics.kistler", std::string("/sensor/kistler/measurement"));
  declare_parameter("topics.kistler_status", std::string("/sensor/kistler/status"));
  declare_parameter("kistler.axis_variance_m2s2", std::vector<double>{0.26, 0.26});
  declare_parameter("kistler.reliability_first_low_speed", false);
  declare_parameter("research.kistler_gain_path", std::string(""));
  declare_parameter("research.lidar_header_yaw_path", std::string(""));
  declare_parameter("research.native_shadow_path", std::string(""));
  declare_parameter("research.native_shadow_kistler_gain_mode", 0);
  declare_parameter("research.native_shadow_velocity_mode", 0);
  declare_parameter("research.native_shadow_trace_period_ms", 1000);
  declare_parameter("research.native_shadow_trace_every_mismatch", true);
  declare_parameter("research.native_shadow_expected_divergence", false);
  declare_parameter("research.map_pose_pair_csv", std::string(""));
  declare_parameter("research.map_pose_pair_start_ns", int64_t{0});
  declare_parameter("research.map_pose_pair_end_ns", int64_t{0});
  declare_parameter("research.map_pose_pair_expected_count", 0);
  declare_parameter("research.map_pose_pair_expected_passthrough_count", -1);
  declare_parameter("research.map_pose_pair_passthrough_path", std::string(""));
  declare_parameter("research.shadow_event_trace_start_ns", int64_t{0});
  declare_parameter("research.shadow_event_trace_end_ns", int64_t{0});
  declare_parameter("research.native_shadow_seed_trace_path", std::string(""));
  declare_parameter("research.primary_velocity_mode", 0);
  declare_parameter("topics.wheel", std::string("/vehicle/eav26_bsu/wheels_speed"));
  declare_parameter("topics.legacy_wheel_twist", std::string("/localization/wheel_velocity"));
  declare_parameter("topics.legacy_wheel_source",
                    std::string("/flyeagle/a2rl/eav25_bsu/wheels_speed_01"));
  declare_parameter("topics.steering", std::string("/vehicle/eav26_bsu/psa_status"));
  declare_parameter("topics.gnss", std::string("/vectornav/raw/gps"));
  declare_parameter("lidar.mode", std::string("legacy_fixed"));
  declare_parameter("lidar.atomic_input", false);
  declare_parameter("lidar.atomic_topic", std::string("/localization/lidar_match"));
  declare_parameter("lidar.diagnostics", false);
  declare_parameter("lidar.position_variance_m2", std::vector<double>{.25,.25,.25});
  declare_parameter("lidar.attitude_stddev_deg", std::vector<double>{1.,1.,1.});
  declare_parameter("lidar.position_floor_m2", 1e-4);
  declare_parameter("lidar.position_ceiling_m2", 25.);
  declare_parameter("lidar.attitude_floor_rad2", 1e-8);
  declare_parameter("lidar.attitude_ceiling_rad2", .1);
  declare_parameter("lidar.degraded_scale", 3.);
  declare_parameter("lidar.maximum_scale", 5.);
  declare_parameter("lidar.robust_update_mode", std::string("hard_gate"));
  declare_parameter("lidar.soft_nis_threshold", 22.457744);
  declare_parameter("lidar.maximum_xy_variance_m2", 0.25);
  declare_parameter("lidar.recovery_scale", 1.);
  declare_parameter("lidar.position_in_body", false);
  declare_parameter("lidar.enable_subspace", false);
  declare_parameter("lidar.enable_direction_weights", false);
  declare_parameter("lidar.fixed_reference_gate", true);
  declare_parameter("lidar.fitness_backend", std::string(""));
  declare_parameter("lidar.fitness_good_max_m2", 4.);
  declare_parameter("lidar.fitness_suspect_min_m2", 10.);
  declare_parameter("lidar.interruption_ms", 500.);
  declare_parameter("lidar.recovery_confirmations", 0);
  declare_parameter("lidar.rejected_good_request", 3);
  declare_parameter("lidar.innovation_monitor", false);
  declare_parameter("lidar.monitor_delta_thresholds",
                    std::vector<double>{8.0, 3.5, 10.5, 10.5, 9.0, 3.0});
  declare_parameter("lidar.monitor_level_thresholds",
                    std::vector<double>{8.0, 6.0, 14.0, 13.0, 9.5, 8.0});
  declare_parameter("lidar.monitor_release_ratio", 0.5);
  declare_parameter("lidar.monitor_release_frames", 3);
  declare_parameter("lidar.monitor_max_isolation_frames", 50);
  declare_parameter("lidar.monitor_settle_frames", 1);
  declare_parameter("lidar.monitor_action_scale", 25.);
  declare_parameter("lidar.monitor_action", std::string("downweight"));
  declare_parameter("lidar.monitor_normal_scale",
                    std::vector<double>{0.1315, 0.1223, 0.2011, 0.2241, 0.0712, 0.0870});
  // SIM-8 credibility supervisor (default disabled; §10.1 parameter contract).
  declare_parameter("sim8.enable", false);
  declare_parameter("sim8.diagnostics_only", false);
  declare_parameter("sim8.covariance_repair", false);
  declare_parameter("sim8.sentinel_policy", std::string("reject"));
  declare_parameter("sim8.sentinel_substitute", false);
  declare_parameter("sim8.soft_nis", 6.0);
  declare_parameter("sim8.residual_gate", true);
  declare_parameter("sim8.residual_gate_m", 0.50);
  declare_parameter("sim8.residual_gate_ratio", 0.50);
  declare_parameter("sim8.residual_gate_tol_m", 0.50);
  declare_parameter("sim8.residual_gate_jump_m", 0.50);
  declare_parameter("sim8.residual_gate_hold_max_s", 2.0);
  declare_parameter("sim8.motion.enable", false);
  declare_parameter("sim8.motion.k_sigma", 4.0);
  declare_parameter("sim8.motion.wheel_sigma_scale", 1.5);
  declare_parameter("sim8.motion.sigma_floor_m", 0.0);
  declare_parameter("sim8.motion.max_dt_s", 0.35);
  declare_parameter("sim8.motion.window_s", 0.5);
  declare_parameter("sim8.motion.window_tol_m", 0.40);
  declare_parameter("sim8.motion.persistence_n", 2);
  declare_parameter("sim8.motion.persistence_m", 3);
  declare_parameter("sim8.velocity.window_s", 0.5);
  declare_parameter("sim8.velocity.disagree_mps", 0.60);
  declare_parameter("sim8.velocity.severe_disagree_mps", 2.5);
  declare_parameter("sim8.velocity.zero_eps_mps", 0.05);
  declare_parameter("sim8.velocity.zero_other_mps", 0.5);
  declare_parameter("sim8.velocity.zero_dwell_s", 0.5);
  declare_parameter("sim8.velocity.fallback", false);
  declare_parameter("sim8.recovery.enable", false);
  declare_parameter("sim8.recovery.min_dp_m", 0.40);
  declare_parameter("sim8.recovery.max_dp_m", 2.0);
  declare_parameter("sim8.recovery.attribution_cos", 0.80);
  declare_parameter("sim8.recovery.orth_tol_m", 0.50);
  declare_parameter("sim8.recovery.magnitude_tol_m", 0.50);
  declare_parameter("sim8.recovery.lateral_tol_m", 0.30);
  declare_parameter("sim8.recovery.longitudinal_ratio", 0.80);
  declare_parameter("sim8.recovery.cap_rate_mps", 3.0);
  declare_parameter("sim8.recovery.cap_max_m", 0.30);
  declare_parameter("sim8.recovery.beta_max_m2", 4.0);
  declare_parameter("sim8.recovery.corr_max_m", 2.0);
  declare_parameter("sim8.recovery.max_recovery_s", 1.0);
  declare_parameter("sim8.recovery.suppress_s", 0.5);
  declare_parameter("sim8.recovery.suppress_max_s", 2.0);
  declare_parameter("sim8.recovery.confirm_frames", 2);
  declare_parameter("sim8.recovery.yaw_enable", false);
  declare_parameter("research.sim7_quality_reject.enabled", false);
  declare_parameter("research.sim7_quality_reject.start_s", 0.);
  declare_parameter("research.sim7_quality_reject.end_s", 0.);
  declare_parameter("topics.lidar_pose", std::string("/localization/ndt_pose"));
  declare_parameter("topics.initial_pose", std::string("/initialpose3d"));
  declare_parameter("topics.planner_s", std::string("/flyeagle/a2rl/planner/reference_s_distance"));
  declare_parameter("topics.odom",
                    std::string("localization/pose_twist_fusion_filter/kinematic_state"));
  declare_parameter("topics.seed_odom", std::string("/localization/eskf/seed_odom"));
  declare_parameter("topics.output_candidate", std::string("/localization/eskf/output_candidate"));
  declare_parameter("topics.output_candidate_b0", std::string("/localization/eskf/i7/b_delay_0ms"));
  declare_parameter("topics.output_candidate_b10", std::string("/localization/eskf/i7/b_delay_10ms"));
  declare_parameter("topics.output_candidate_c20_0", std::string("/localization/eskf/i7/c_tau20_delay_0ms"));
  declare_parameter("topics.output_candidate_c20_10", std::string("/localization/eskf/i7/c_tau20_delay_10ms"));
  declare_parameter("topics.output_candidate_c50_0", std::string("/localization/eskf/i7/c_tau50_delay_0ms"));
  declare_parameter("topics.output_candidate_c50_10", std::string("/localization/eskf/i7/c_tau50_delay_10ms"));
  declare_parameter("topics.output_candidate_c100_0", std::string("/localization/eskf/i7/c_tau100_delay_0ms"));
  declare_parameter("topics.output_candidate_c100_10", std::string("/localization/eskf/i7/c_tau100_delay_10ms"));
  declare_parameter("topics.output_candidate_c200_0", std::string("/localization/eskf/i7/c_tau200_delay_0ms"));
  declare_parameter("topics.output_candidate_c200_10", std::string("/localization/eskf/i7/c_tau200_delay_10ms"));
  declare_parameter("topics.output_candidate_d_joint_0", std::string("/localization/eskf/i7/d_joint_tau50_delay_0ms"));
  declare_parameter("output.mode", std::string("A"));
  declare_parameter("output.formal_100hz", false);
  declare_parameter("research.event_trace_path", std::string(""));
  declare_parameter("research.export_lidar_matrices", false);
  declare_parameter("research.state_trace_path", std::string(""));
  declare_parameter("research.seed_trace_path", std::string(""));
  declare_parameter("research.event_trace_start_ns", int64_t{0});
  declare_parameter("research.event_trace_end_ns", int64_t{0});
  declare_parameter("research.static_lidar_ablation", std::string("off"));
  declare_parameter("research.static_lidar_start_ns", int64_t{0});
  declare_parameter("research.static_lidar_end_ns", int64_t{0});
  declare_parameter("research.posterior_perturb.enabled", false);
  declare_parameter("research.posterior_perturb.at_s", 0.0);
  declare_parameter("research.posterior_perturb.dx_map_m", 0.0);
  declare_parameter("research.posterior_perturb.dy_map_m", 0.0);
  declare_parameter("research.posterior_perturb.dz_map_m", 0.0);
  declare_parameter("research.posterior_perturb.droll_deg", 0.0);
  declare_parameter("research.posterior_perturb.dpitch_deg", 0.0);
  declare_parameter("research.posterior_perturb.dyaw_deg", 0.0);
  declare_parameter("topics.pose_prediction", std::string("localization/deskew/pose"));
  declare_parameter("topics.twist_compat",
                    std::string("localization/twist_estimator/twist_from_ins"));
  declare_parameter("topics.acc_compat", std::string("localization/acc_lowpass"));
  declare_parameter("use_lidar_pose", true);
  declare_parameter("use_gnss", 0);
  declare_parameter("use_kistler", true);
  declare_parameter("use_wheel_fallback", true);
  declare_parameter("use_legacy_wheel_twist", false);
  declare_parameter("use_vectornav_fallback", true);
  declare_parameter("imu.bosch_timeout_ms", 50.0);
  declare_parameter("imu.pair_window_ms", 10.0);
  declare_parameter("imu.calibration_min_pairs", 20);
  declare_parameter("imu.bosch_fir", std::vector<double>{1.0});
  declare_parameter("imu.vectornav_fir", std::vector<double>{1.0});
  // Explicit fallbacks from a2rl_race.urdf.xacro, ordered x y z qx qy qz qw.
  declare_parameter("extrinsics.imu_bosch",
                    std::vector<double>{1.465, 0.172, 0.0403, 0., 0., 1., 0.});
  declare_parameter("extrinsics.kistler", std::vector<double>{3.066, 0., 0.189, 0., 0., 0., 1.});
  declare_parameter("extrinsics.vectornav_ant1",
                    std::vector<double>{3.247, 0., 0.583, 0., 0., 0., 1.});
  declare_parameter("extrinsics.vectornav", std::vector<double>{1.677, 0., 0.056, 1., 0., 0., 0.});
  declare_parameter(
      "extrinsics.lidar_front",
      std::vector<double>{
          2.308, 0., 0.666, -0.7019102036, -0.0008611177, -0.7122609284, 0.0023862871});
  declare_parameter(
      "extrinsics.lidar_left",
      std::vector<double>{
          1.640, 0.190, 0.737, -0.3516801814, -0.6105421494, -0.3522360302, 0.6160268767});
  declare_parameter(
      "extrinsics.lidar_right",
      std::vector<double>{
          1.640, -0.190, 0.737, 0.3546162544, -0.6098349929, 0.3542029976, 0.6139127219});
}

/** @brief Resolve extrinsics and construct adapters, replay core and initial modes. */
void EskfNode::configureCore()
{
  // Cache validated sensor transforms once and build adapters around the ESKF
  // IMU origin. The replay core receives lever arms in that same reference.
  extrinsics_ = std::make_unique<ExtrinsicsManager>(*this);
  const auto& imu = extrinsics_->get("imu_bosch").T_base_sensor;
  const auto& optical = extrinsics_->get("kistler").T_base_sensor;
  const auto& antenna = extrinsics_->get("vectornav_ant1").T_base_sensor;
  const auto& vn = extrinsics_->get("vectornav").T_base_sensor;
  extrinsics_->get("lidar_front");
  extrinsics_->get("lidar_left");
  extrinsics_->get("lidar_right");
  imu_in_base_ = imu.translation();
  bosch_adapter_ = std::make_unique<ImuAdapter>(imu.rotation());
  vectornav_adapter_ = std::make_unique<ImuAdapter>(vn.rotation());
  ImuInputManager::Config imu_config;
  imu_config.bosch_timeout_ns =
      static_cast<int64_t>(get_parameter("imu.bosch_timeout_ms").as_double() * 1e6);
  imu_config.pair_window_ns =
      static_cast<int64_t>(get_parameter("imu.pair_window_ms").as_double() * 1e6);
  imu_config.calibration_min_pairs = get_parameter("imu.calibration_min_pairs").as_int();
  imu_config.vectornav_fallback = get_parameter("use_vectornav_fallback").as_bool();
  imu_config.bosch_fir = get_parameter("imu.bosch_fir").as_double_array();
  imu_config.vectornav_fir = get_parameter("imu.vectornav_fir").as_double_array();

  output_ = std::make_unique<OutputAdapter>(*this, imu_in_base_);
  estimator_ = std::make_unique<StateEstimator>(
      imu_config, ImuNoise{}, imu_in_base_, antenna.translation() - imu.translation(),
      optical.translation() - imu.translation(), optical.rotation());
  estimator_->setReliabilityFirstLowSpeed(
      get_parameter("kistler.reliability_first_low_speed").as_bool());
  const auto kistler_variance = get_parameter("kistler.axis_variance_m2s2").as_double_array();
  if (kistler_variance.size() != 2 || !std::isfinite(kistler_variance[0]) ||
      !std::isfinite(kistler_variance[1]) || kistler_variance[0] <= 0. ||
      kistler_variance[1] <= 0.) {
    throw std::invalid_argument("kistler.axis_variance_m2s2 requires two positive finite values");
  }
  kistler_axis_variance_m2s2_ = {kistler_variance[0], kistler_variance[1]};
  LidarObservationManager::Config lc;
  const auto lidar_mode = get_parameter("lidar.mode").as_string();
  if (lidar_mode == "calibrated_fixed") lc.mode = LidarObservationManager::Mode::CalibratedFixed;
  else if (lidar_mode == "quality_adaptive") lc.mode = LidarObservationManager::Mode::QualityAdaptive;
  else if (lidar_mode != "legacy_fixed") throw std::invalid_argument("unknown lidar.mode");
  const auto pv = get_parameter("lidar.position_variance_m2").as_double_array();
  const auto av = get_parameter("lidar.attitude_stddev_deg").as_double_array();
  if (pv.size()!=3 || av.size()!=3) throw std::invalid_argument("lidar variance arrays must have 3 entries");
  for (int i=0;i<3;++i) {
    if (!std::isfinite(av[i]) || av[i]<=0.) throw std::invalid_argument("invalid lidar attitude stddev");
    lc.position_variance[i]=pv[i]; lc.attitude_variance[i]=std::pow(av[i]*M_PI/180.,2);
  }
  lc.position_floor=get_parameter("lidar.position_floor_m2").as_double();
  lc.position_ceiling=get_parameter("lidar.position_ceiling_m2").as_double();
  lc.attitude_floor=get_parameter("lidar.attitude_floor_rad2").as_double();
  lc.attitude_ceiling=get_parameter("lidar.attitude_ceiling_rad2").as_double();
  lc.degraded_scale=get_parameter("lidar.degraded_scale").as_double();
  lc.maximum_scale=get_parameter("lidar.maximum_scale").as_double();
  const auto robust_mode=get_parameter("lidar.robust_update_mode").as_string();
  if (robust_mode == "bounded_xy_inflation") lc.bounded_xy_inflation=true;
  else if (robust_mode != "hard_gate") throw std::invalid_argument("unknown lidar.robust_update_mode");
  lc.soft_nis_threshold=get_parameter("lidar.soft_nis_threshold").as_double();
  lc.maximum_xy_variance=get_parameter("lidar.maximum_xy_variance_m2").as_double();
  lc.recovery_scale=get_parameter("lidar.recovery_scale").as_double();
  lc.position_in_body=get_parameter("lidar.position_in_body").as_bool();
  lc.enable_subspace=get_parameter("lidar.enable_subspace").as_bool();
  lc.enable_direction_weights=get_parameter("lidar.enable_direction_weights").as_bool();
  lc.capture_update_matrices=get_parameter("research.export_lidar_matrices").as_bool();
  lc.fixed_reference_gate=get_parameter("lidar.fixed_reference_gate").as_bool();
  lc.fitness_backend=get_parameter("lidar.fitness_backend").as_string();
  lc.fitness_good_max=get_parameter("lidar.fitness_good_max_m2").as_double();
  lc.fitness_suspect_min=get_parameter("lidar.fitness_suspect_min_m2").as_double();
  const double interruption_ms=get_parameter("lidar.interruption_ms").as_double();
  const auto confirmations=get_parameter("lidar.recovery_confirmations").as_int();
  const auto requests=get_parameter("lidar.rejected_good_request").as_int();
  if (!std::isfinite(interruption_ms) || interruption_ms<=0. || interruption_ms>60000. ||
      confirmations<0 || confirmations>100 || requests<1 || requests>1000)
    throw std::invalid_argument("invalid lidar recovery parameters");
  lc.interruption_ns=static_cast<int64_t>(interruption_ms*1e6);
  lc.recovery_confirmations=static_cast<unsigned>(confirmations);
  lc.rejected_good_request=static_cast<unsigned>(requests);
  lc.sim7_quality_reject.enable=get_parameter("research.sim7_quality_reject.enabled").as_bool();
  lc.sim7_quality_reject.start_s=get_parameter("research.sim7_quality_reject.start_s").as_double();
  lc.sim7_quality_reject.end_s=get_parameter("research.sim7_quality_reject.end_s").as_double();
  lc.monitor.enable=get_parameter("lidar.innovation_monitor").as_bool();
  lc.monitor.release_ratio=get_parameter("lidar.monitor_release_ratio").as_double();
  lc.monitor.action_scale=get_parameter("lidar.monitor_action_scale").as_double();
  const auto release_frames=get_parameter("lidar.monitor_release_frames").as_int();
  const auto isolation_frames=get_parameter("lidar.monitor_max_isolation_frames").as_int();
  const auto settle_frames=get_parameter("lidar.monitor_settle_frames").as_int();
  if (release_frames<1 || release_frames>10000 || isolation_frames<1 || isolation_frames>100000 ||
      settle_frames<0 || settle_frames>1000)
    throw std::invalid_argument("invalid lidar monitor frame bounds");
  lc.monitor.release_frames=static_cast<unsigned>(release_frames);
  lc.monitor.max_isolation_frames=static_cast<unsigned>(isolation_frames);
  lc.monitor.settle_frames=static_cast<unsigned>(settle_frames);
  const auto delta_thresholds=get_parameter("lidar.monitor_delta_thresholds").as_double_array();
  const auto level_thresholds=get_parameter("lidar.monitor_level_thresholds").as_double_array();
  if (delta_thresholds.size()!=6 || level_thresholds.size()!=6)
    throw std::invalid_argument("lidar.monitor thresholds need 6 entries");
  for (int i=0;i<6;++i) {
    if (!std::isfinite(delta_thresholds[i]) || delta_thresholds[i]<=0. ||
        !std::isfinite(level_thresholds[i]) || level_thresholds[i]<=0.)
      throw std::invalid_argument("invalid lidar.monitor thresholds");
    lc.monitor.delta_threshold[i]=delta_thresholds[i];
    lc.monitor.level_threshold[i]=level_thresholds[i];
  }
  const auto monitor_action=get_parameter("lidar.monitor_action").as_string();
  if (monitor_action == "isolate") lc.monitor.isolate=true;
  else if (monitor_action != "downweight")
    throw std::invalid_argument("unknown lidar.monitor_action");
  const auto normal_scale=get_parameter("lidar.monitor_normal_scale").as_double_array();
  if (normal_scale.size()!=6) throw std::invalid_argument("lidar.monitor_normal_scale needs 6 entries");
  for (int i=0;i<6;++i) {
    if (!std::isfinite(normal_scale[i]) || normal_scale[i]<=0.)
      throw std::invalid_argument("invalid lidar.monitor_normal_scale");
    lc.monitor.normal_scale[i]=normal_scale[i];
  }
  estimator_->configureLidar(lc);
  Sim8CredibilitySupervisor::Config sc;
  sc.enable = get_parameter("sim8.enable").as_bool();
  sc.diagnostics_only = get_parameter("sim8.diagnostics_only").as_bool();
  sc.covariance_repair = get_parameter("sim8.covariance_repair").as_bool();
  sc.sentinel_policy = get_parameter("sim8.sentinel_policy").as_string();
  sc.sentinel_substitute = get_parameter("sim8.sentinel_substitute").as_bool();
  sc.soft_nis = get_parameter("sim8.soft_nis").as_double();
  sc.residual_gate = get_parameter("sim8.residual_gate").as_bool();
  sc.residual_gate_m = get_parameter("sim8.residual_gate_m").as_double();
  sc.residual_gate_ratio = get_parameter("sim8.residual_gate_ratio").as_double();
  sc.residual_gate_tol_m = get_parameter("sim8.residual_gate_tol_m").as_double();
  sc.residual_gate_jump_m = get_parameter("sim8.residual_gate_jump_m").as_double();
  sc.residual_gate_hold_max_s = get_parameter("sim8.residual_gate_hold_max_s").as_double();
  sc.motion.enable = get_parameter("sim8.motion.enable").as_bool();
  sc.motion.k_sigma = get_parameter("sim8.motion.k_sigma").as_double();
  sc.motion.wheel_sigma_scale = get_parameter("sim8.motion.wheel_sigma_scale").as_double();
  sc.motion.sigma_floor_m = get_parameter("sim8.motion.sigma_floor_m").as_double();
  sc.motion.max_dt_s = get_parameter("sim8.motion.max_dt_s").as_double();
  sc.motion.window_s = get_parameter("sim8.motion.window_s").as_double();
  sc.motion.window_tol_m = get_parameter("sim8.motion.window_tol_m").as_double();
  sc.motion.persistence_n =
      static_cast<unsigned>(get_parameter("sim8.motion.persistence_n").as_int());
  sc.motion.persistence_m =
      static_cast<unsigned>(get_parameter("sim8.motion.persistence_m").as_int());
  sc.velocity.window_s = get_parameter("sim8.velocity.window_s").as_double();
  sc.velocity.disagree_mps = get_parameter("sim8.velocity.disagree_mps").as_double();
  sc.velocity.severe_disagree_mps = get_parameter("sim8.velocity.severe_disagree_mps").as_double();
  sc.velocity.zero_eps_mps = get_parameter("sim8.velocity.zero_eps_mps").as_double();
  sc.velocity.zero_other_mps = get_parameter("sim8.velocity.zero_other_mps").as_double();
  sc.velocity.zero_dwell_s = get_parameter("sim8.velocity.zero_dwell_s").as_double();
  sc.velocity.fallback = get_parameter("sim8.velocity.fallback").as_bool();
  sc.recovery.enable = get_parameter("sim8.recovery.enable").as_bool();
  sc.recovery.min_dp_m = get_parameter("sim8.recovery.min_dp_m").as_double();
  sc.recovery.max_dp_m = get_parameter("sim8.recovery.max_dp_m").as_double();
  sc.recovery.attribution_cos = get_parameter("sim8.recovery.attribution_cos").as_double();
  sc.recovery.orth_tol_m = get_parameter("sim8.recovery.orth_tol_m").as_double();
  sc.recovery.magnitude_tol_m = get_parameter("sim8.recovery.magnitude_tol_m").as_double();
  sc.recovery.lateral_tol_m = get_parameter("sim8.recovery.lateral_tol_m").as_double();
  sc.recovery.longitudinal_ratio = get_parameter("sim8.recovery.longitudinal_ratio").as_double();
  sc.recovery.cap_rate_mps = get_parameter("sim8.recovery.cap_rate_mps").as_double();
  sc.recovery.cap_max_m = get_parameter("sim8.recovery.cap_max_m").as_double();
  sc.recovery.beta_max_m2 = get_parameter("sim8.recovery.beta_max_m2").as_double();
  sc.recovery.corr_max_m = get_parameter("sim8.recovery.corr_max_m").as_double();
  sc.recovery.max_recovery_s = get_parameter("sim8.recovery.max_recovery_s").as_double();
  sc.recovery.suppress_s = get_parameter("sim8.recovery.suppress_s").as_double();
  sc.recovery.suppress_max_s = get_parameter("sim8.recovery.suppress_max_s").as_double();
  sc.recovery.confirm_frames =
      static_cast<unsigned>(get_parameter("sim8.recovery.confirm_frames").as_int());
  sc.recovery.yaw_enable = get_parameter("sim8.recovery.yaw_enable").as_bool();
  sc.validate();
  if (sc.enable && lc.mode == LidarObservationManager::Mode::LegacyFixed) {
    throw std::invalid_argument("SIM8_REQUIRES_MANAGED_LIDAR_MODE");
  }
  // SIM-7 mechanism injection and SIM-8 share the managed rejection path and
  // must never be enabled together.
  if (sc.enable && lc.sim7_quality_reject.enable) {
    throw std::invalid_argument("SIM8_CONFLICTS_SIM7_QUALITY_REJECT");
  }
  // Sentinel substitution is enabled only when the policy and the explicit
  // substitution switch agree; any other combination keeps the baseline reject.
  lidar_adapter_.setSentinelPolicy(
      (sc.sentinel_policy == "substitute_calibrated_r" && sc.sentinel_substitute)
          ? LidarPoseAdapter::SentinelPolicy::SubstituteCalibratedR
          : LidarPoseAdapter::SentinelPolicy::Reject);
  estimator_->sim8Config() = sc;
  lidar_preserve_invalid_=lc.mode!=LidarObservationManager::Mode::LegacyFixed;
  if (get_parameter("lidar.diagnostics").as_bool()) {
    lidar_observation_pub_=create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
        "/localization/eskf/lidar_observation",10);
    estimator_->setEventTraceEnabled(true);
  }
  const auto trace_path = get_parameter("research.event_trace_path").as_string();
  event_trace_start_ns_ = get_parameter("research.event_trace_start_ns").as_int();
  event_trace_end_ns_ = get_parameter("research.event_trace_end_ns").as_int();
  static_lidar_ablation_ = get_parameter("research.static_lidar_ablation").as_string();
  static_lidar_start_ns_ = get_parameter("research.static_lidar_start_ns").as_int();
  static_lidar_end_ns_ = get_parameter("research.static_lidar_end_ns").as_int();
  posterior_perturb_enabled_ = get_parameter("research.posterior_perturb.enabled").as_bool();
  posterior_perturb_at_s_ = get_parameter("research.posterior_perturb.at_s").as_double();
  posterior_perturb_dp_ = Eigen::Vector3d(
      get_parameter("research.posterior_perturb.dx_map_m").as_double(),
      get_parameter("research.posterior_perturb.dy_map_m").as_double(),
      get_parameter("research.posterior_perturb.dz_map_m").as_double());
  constexpr double kDegToRad = M_PI / 180.0;
  posterior_perturb_dtheta_ = Eigen::Vector3d(
      get_parameter("research.posterior_perturb.droll_deg").as_double() * kDegToRad,
      get_parameter("research.posterior_perturb.dpitch_deg").as_double() * kDegToRad,
      get_parameter("research.posterior_perturb.dyaw_deg").as_double() * kDegToRad);
  if (posterior_perturb_enabled_ &&
      (!std::isfinite(posterior_perturb_at_s_) || posterior_perturb_at_s_ <= 0.0 ||
       !posterior_perturb_dp_.allFinite() || !posterior_perturb_dtheta_.allFinite())) {
    throw std::invalid_argument("INVALID_RESEARCH_POSTERIOR_PERTURBATION");
  }
  if (static_lidar_ablation_ != "off" && static_lidar_ablation_ != "attitude_only" &&
      static_lidar_ablation_ != "no_update" && static_lidar_ablation_ != "xyz_yaw")
    throw std::invalid_argument("research.static_lidar_ablation must be off, attitude_only, xyz_yaw or no_update");
  if (static_lidar_ablation_ != "off" &&
      (static_lidar_start_ns_ <= 0 || static_lidar_end_ns_ <= static_lidar_start_ns_))
    throw std::invalid_argument("research static LiDAR ablation requires a finite Header window");
  if (static_lidar_ablation_ == "attitude_only" && !lc.enable_subspace)
    throw std::invalid_argument("attitude_only requires lidar.enable_subspace=true");
  if (!trace_path.empty()) {
    event_trace_file_.open(trace_path, std::ios::out | std::ios::trunc);
    if (!event_trace_file_) throw std::runtime_error("cannot open research.event_trace_path");
    event_trace_file_
        << "source,event_stamp_ns,frontier_before_ns,frontier_after_ns,frontier_age_ms,accepted,reason,replayed,"
        << "before_x,before_y,before_z,after_x,after_y,after_z,dx,dy,dz,forward,lateral,dyaw,"
        << "before_vx,before_vy,before_vz,after_vx,after_vy,after_vz,nis,"
        << "innovation0,innovation1,innovation2,innovation3,innovation4,innovation5,"
        << "R0,R1,R2,R3,R4,R5,m0,m1,m2,m3,m4,m5,m6,m7,revised,"
        << "event_id,observation_id,measurement_fused,measurement_reason,revised_decisions,"
        << "monitor_statistic,monitor_faulted,"
        << "sim8_phase,sim8_epoch,rho_l,rho_p,motion_x,motion_y,motion_yaw,"
        << "motion_win_long_k,motion_win_long_w,motion_win_long_cons,"
        << "match_kistler,match_wheel,trust_source,vel_mu_x,"
        << "d_p_window_x,d_p_window_y,d_p_init_x,d_p_init_y,d_p_rem_x,d_p_rem_y,"
        << "d_p_cand_x,d_p_cand_y,d_p_cand_valid,r_x,r_y,r_yaw,"
        << "base_nis,raw_model_nis,beta,beta_sign_ok,c_actual,c_max,corr_total,"
        << "veto_source,suppress_wheel,suppress_until_ns,would_be_veto,"
        << "sentinel_substituted,fitness_bypassed,shadow,action,sim8_reason\n";
    estimator_->setEventTraceEnabled(true);
  }
  const auto gain_path = get_parameter("research.kistler_gain_path").as_string();
  if (!gain_path.empty()) {
    kistler_gain_file_.open(gain_path, std::ios::out | std::ios::trunc);
    if (!kistler_gain_file_) throw std::runtime_error("cannot open research.kistler_gain_path");
    kistler_gain_file_ << "stamp_ns,axis,accepted,innovation,R,K_px,K_py,K_vx,K_vy,K_yaw,K_bgz,nis\n";
  }
  const auto yaw_path = get_parameter("research.lidar_header_yaw_path").as_string();
  if (!yaw_path.empty()) {
    lidar_header_yaw_file_.open(yaw_path, std::ios::out | std::ios::trunc);
    if (!lidar_header_yaw_file_) throw std::runtime_error("cannot open research.lidar_header_yaw_path");
    lidar_header_yaw_file_ << "stamp_ns,observation_id,accepted,prior_yaw_rad,match_yaw_rad,posterior_yaw_rad,prior_bgz,posterior_bgz,innovation_yaw_rad,K_yaw_yaw,R_yaw_rad2,prior_x,prior_y,posterior_x,posterior_y\n";
  }
  const auto state_trace_path = get_parameter("research.state_trace_path").as_string();
  const auto seed_trace_path = get_parameter("research.seed_trace_path").as_string();
  if (!seed_trace_path.empty()) {
    seed_trace_file_.open(seed_trace_path, std::ios::out | std::ios::trunc);
    if (!seed_trace_file_) throw std::runtime_error("cannot open research.seed_trace_path");
    seed_trace_file_ << "sequence,publish_wall_ns,clock_ns,state_header_ns,selected_imu_header_ns,px,py,pz,qx,qy,qz,qw";
    for (int i = 0; i < 15; ++i)
      for (int j = 0; j < 15; ++j) seed_trace_file_ << ",P" << i << '_' << j;
    seed_trace_file_ << '\n';
  }
  if (!state_trace_path.empty()) {
    state_trace_file_.open(state_trace_path, std::ios::out | std::ios::trunc);
    if (!state_trace_file_) throw std::runtime_error("cannot open research.state_trace_path");
    state_trace_file_ << "state_header_ns,ros_now_ns,steady_time_ns,event_cutoff_id,px,py,pz,vx,vy,vz,qx,qy,qz,qw,bgx,bgy,bgz,bax,bay,baz";
    for (int i = 0; i < 15; ++i)
      for (int j = 0; j < 15; ++j) state_trace_file_ << ",P" << i << '_' << j;
    state_trace_file_ << '\n';
  }
  const auto mode = get_parameter("output.mode").as_string();
  if (mode != "A" && mode != "B" && mode != "C" && mode != "ABC" &&
      mode != "AB4" && mode != "ABCD")
    throw std::invalid_argument("output.mode must be A, B, C, ABC, AB4, or ABCD");
  output_mode_ = mode == "ABC" ? 'X' : (mode == "AB4" ? 'Y' : (mode == "ABCD" ? 'Z' : mode[0]));
  formal_100hz_ = get_parameter("output.formal_100hz").as_bool();
  if (output_mode_ == 'C')
    output_predictor_ = std::make_unique<OutputPredictor>(ImuNoise{});
  if (output_mode_ == 'X' || output_mode_ == 'Y' || output_mode_ == 'Z') {
    constexpr std::array<double, 4> taus{0.02, 0.05, 0.10, 0.20};
    const size_t count = output_mode_ == 'X' ? taus.size() : 2;
    for (size_t i = 0; i < count; ++i)
      comparison_predictors_[i] = std::make_unique<OutputPredictor>(ImuNoise{}, taus[i]);
    if (output_mode_ == 'Z') {
      joint_comparison_predictor_ = std::make_unique<OutputPredictor>(
          ImuNoise{}, 0.05, OutputPredictor::FeedbackMode::CoupledCritical);
    }
  }
  SensorModes m;
  m.use_lidar_pose = get_parameter("use_lidar_pose").as_bool();
  m.use_gnss = get_parameter("use_gnss").as_int();
  m.use_kistler = get_parameter("use_kistler").as_bool();
  m.use_wheel_fallback = get_parameter("use_wheel_fallback").as_bool();
  use_legacy_wheel_twist_.store(get_parameter("use_legacy_wheel_twist").as_bool());
  std::string why;
  const int primary_velocity_mode = get_parameter("research.primary_velocity_mode").as_int();
  if (primary_velocity_mode < 0 || primary_velocity_mode > 2)
    throw std::runtime_error("research.primary_velocity_mode must be 0..2");
  estimator_->setResearchVelocityMode(static_cast<uint8_t>(primary_velocity_mode));
  if (!estimator_->setModes(m, why)) {
    throw std::runtime_error(why);
  }
  shadow_trace_path_ = get_parameter("research.native_shadow_path").as_string();
  shadow_gain_mode_ = get_parameter("research.native_shadow_kistler_gain_mode").as_int();
  shadow_expected_divergence_ = get_parameter("research.native_shadow_expected_divergence").as_bool();
  const int shadow_trace_period_ms = get_parameter("research.native_shadow_trace_period_ms").as_int();
  shadow_trace_every_mismatch_ = get_parameter("research.native_shadow_trace_every_mismatch").as_bool();
  if (shadow_trace_period_ms <= 0)
    throw std::runtime_error("research.native_shadow_trace_period_ms must be positive");
  shadow_trace_period_ns_ = static_cast<int64_t>(shadow_trace_period_ms) * 1'000'000LL;
  const int shadow_velocity_mode = get_parameter("research.native_shadow_velocity_mode").as_int();
  if (shadow_gain_mode_ < 0 || shadow_gain_mode_ > 3)
    throw std::runtime_error("research.native_shadow_kistler_gain_mode must be 0..3");
  if (shadow_velocity_mode < 0 || shadow_velocity_mode > 2)
    throw std::runtime_error("research.native_shadow_velocity_mode must be 0..2");
  if (!shadow_trace_path_.empty()) {
    shadow_estimator_ = std::make_unique<StateEstimator>(
        imu_config, ImuNoise{}, imu_in_base_, antenna.translation() - imu.translation(),
        optical.translation() - imu.translation(), optical.rotation());
    shadow_estimator_->configureLidar(lc);
    const uint16_t attitude_rows = static_cast<uint16_t>((1u << 6) | (1u << 7) | (1u << 8));
    const uint16_t bias_rows = static_cast<uint16_t>((1u << 9) | (1u << 10) | (1u << 11));
    shadow_estimator_->setResearchKistlerGainZeroRows(
        (shadow_gain_mode_ & 1 ? attitude_rows : 0) |
        (shadow_gain_mode_ & 2 ? bias_rows : 0));
    shadow_estimator_->setResearchVelocityMode(static_cast<uint8_t>(shadow_velocity_mode));
    shadow_estimator_->sim8Config() = sc;
    shadow_estimator_->setReliabilityFirstLowSpeed(
        get_parameter("kistler.reliability_first_low_speed").as_bool());
    if (!shadow_estimator_->setModes(m, why))
      throw std::runtime_error("native shadow mode initialization failed: " + why);
    shadow_estimator_->setEventTraceEnabled(true);
    estimator_->setEventTraceEnabled(true);
    shadow_trace_file_.open(shadow_trace_path_, std::ios::out | std::ios::trunc);
    if (!shadow_trace_file_)
      throw std::runtime_error("cannot open research.native_shadow_path");
    shadow_trace_file_ << std::setprecision(17)
        << "source,event_id,accepted,reason,state_stamp_n0,state_stamp_s0,held_imu_n0,held_imu_s0,"
        << "p_error_m,v_error_mps,attitude_error_rad,bias_error_max,p_fro_rel,p_max_abs,"
        << "n0_initialized,s0_initialized";
    for (int arm = 0; arm < 2; ++arm)
      for (int i = 0; i < 16; ++i)
        shadow_trace_file_ << ",x" << arm << '_' << i;
    for (int arm = 0; arm < 2; ++arm)
      for (int i = 0; i < 15; ++i)
        for (int j = 0; j < 15; ++j)
          shadow_trace_file_ << ",P" << arm << '_' << i << '_' << j;
    shadow_trace_file_ << '\n';
    const auto event_path = shadow_trace_path_ + ".events.csv";
    shadow_event_file_.open(event_path, std::ios::out | std::ios::trunc);
    if (!shadow_event_file_)
      throw std::runtime_error("cannot open native shadow event trace: " + event_path);
    shadow_event_file_ << "source,event_id,header_ns,n0_accepted,s0_accepted,n0_reason,s0_reason,"
        << "n0_nis,s0_nis,n0_innovation,s0_innovation,n0_H,s0_H,n0_R,s0_R,n0_S,s0_S,"
        << "n0_raw_K,n0_applied_K,s0_raw_K,s0_applied_K,"
        << "n0_held_imu_stamp_ns,s0_held_imu_stamp_ns,n0_Pprior,s0_Pprior,"
        << "n0_Pscan_posterior,s0_Pscan_posterior,n0_scan_prior_state,s0_scan_prior_state,"
        << "n0_scan_posterior_state,s0_scan_posterior_state,"
        << "n0_frontier_before_ns,s0_frontier_before_ns,n0_frontier_after_ns,s0_frontier_after_ns,"
        << "n0_frontier_before,s0_frontier_before,n0_frontier_after,s0_frontier_after\n";
    const auto shadow_seed_path = get_parameter("research.native_shadow_seed_trace_path").as_string();
    if (!shadow_seed_path.empty()) {
      shadow_seed_trace_file_.open(shadow_seed_path, std::ios::out | std::ios::trunc);
      if (!shadow_seed_trace_file_)
        throw std::runtime_error("cannot open research.native_shadow_seed_trace_path");
      shadow_seed_trace_file_ << std::setprecision(17)
          << "state_header_ns,px,py,pz,vx,vy,vz,qx,qy,qz,qw,bgx,bgy,bgz,bax,bay,baz";
      for (int i = 0; i < 15; ++i)
        for (int j = 0; j < 15; ++j) shadow_seed_trace_file_ << ",P" << i << '_' << j;
      shadow_seed_trace_file_ << '\n';
    }
  }

  // FA11-only pose substitution: map results are joined by both source-local
  // observation ID and unchanged Scan Header. Metadata, input covariance,
  // event ordering, and all non-LiDAR events remain the original bag values.
  const auto pose_pair_path = get_parameter("research.map_pose_pair_csv").as_string();
  research_map_pose_start_ns_ = get_parameter("research.map_pose_pair_start_ns").as_int();
  research_map_pose_end_ns_ = get_parameter("research.map_pose_pair_end_ns").as_int();
  const int expected_pose_pairs = get_parameter("research.map_pose_pair_expected_count").as_int();
  research_map_pose_expected_passthrough_ = get_parameter(
      "research.map_pose_pair_expected_passthrough_count").as_int();
  shadow_event_trace_start_ns_ = get_parameter("research.shadow_event_trace_start_ns").as_int();
  shadow_event_trace_end_ns_ = get_parameter("research.shadow_event_trace_end_ns").as_int();
  if ((shadow_event_trace_start_ns_ == 0) != (shadow_event_trace_end_ns_ == 0) ||
      (shadow_event_trace_start_ns_ != 0 &&
       shadow_event_trace_end_ns_ <= shadow_event_trace_start_ns_))
    throw std::runtime_error("invalid native shadow event trace time range");
  if (!pose_pair_path.empty()) {
    if (!shadow_estimator_)
      throw std::runtime_error("research.map_pose_pair_csv requires native shadow tracing");
    if (research_map_pose_start_ns_ <= 0 ||
        research_map_pose_end_ns_ <= research_map_pose_start_ns_ || expected_pose_pairs <= 0 ||
        research_map_pose_expected_passthrough_ < 0)
      throw std::runtime_error("invalid FA11 map-pose-pair window or expected count");
    const auto passthrough_path = get_parameter("research.map_pose_pair_passthrough_path").as_string();
    if (passthrough_path.empty())
      throw std::runtime_error("FA11 map pose intervention requires a passthrough audit path");
    map_pose_pair_passthrough_file_.open(passthrough_path, std::ios::out | std::ios::trunc);
    if (!map_pose_pair_passthrough_file_)
      throw std::runtime_error("cannot open research.map_pose_pair_passthrough_path");
    map_pose_pair_passthrough_file_ << "observation_id,header_ns,action\n";
    std::ifstream input(pose_pair_path);
    if (!input) throw std::runtime_error("cannot open research.map_pose_pair_csv");
    std::string line;
    if (!std::getline(input, line) ||
        line != "observation_id,header_ns,mapa_x,mapa_y,mapa_z,mapa_qx,mapa_qy,mapa_qz,mapa_qw,mapb_x,mapb_y,mapb_z,mapb_qx,mapb_qy,mapb_qz,mapb_qw")
      throw std::runtime_error("FA11 map-pose-pair CSV has an unexpected header");
    size_t line_number = 1;
    while (std::getline(input, line)) {
      ++line_number;
      if (line.empty()) continue;
      std::vector<std::string> fields;
      std::stringstream row(line);
      std::string field;
      while (std::getline(row, field, ',')) fields.push_back(field);
      if (fields.size() != 16)
        throw std::runtime_error("invalid FA11 map-pose-pair CSV field count at line " +
                                 std::to_string(line_number));
      const uint64_t observation_id = std::stoull(fields[0]);
      const int64_t header_ns = std::stoll(fields[1]);
      ResearchMapPosePair pair;
      pair.map_a.header_ns = header_ns;
      pair.map_b.header_ns = header_ns;
      auto read_pose = [&](size_t offset, ResearchMapPose& pose) {
        pose.p = Eigen::Vector3d(std::stod(fields[offset]), std::stod(fields[offset + 1]),
                                 std::stod(fields[offset + 2]));
        pose.q = Eigen::Quaterniond(std::stod(fields[offset + 6]),
                                    std::stod(fields[offset + 3]),
                                    std::stod(fields[offset + 4]),
                                    std::stod(fields[offset + 5]));
        if (!pose.p.allFinite() || !pose.q.coeffs().allFinite() ||
            pose.q.norm() < 1e-12 || std::abs(pose.q.norm() - 1.0) > 1e-3)
          throw std::runtime_error("nonfinite or nonunit FA11 map pose at line " +
                                   std::to_string(line_number));
        pose.q.normalize();
      };
      read_pose(2, pair.map_a);
      read_pose(9, pair.map_b);
      if (header_ns < research_map_pose_start_ns_ || header_ns > research_map_pose_end_ns_)
        throw std::runtime_error("FA11 map-pose-pair Header falls outside frozen window");
      if (!research_map_pose_pairs_.emplace(observation_id, std::move(pair)).second)
        throw std::runtime_error("duplicate FA11 observation ID in map-pose-pair CSV");
    }
    if (research_map_pose_pairs_.size() != static_cast<size_t>(expected_pose_pairs))
      throw std::runtime_error("FA11 map-pose-pair count mismatch: expected " +
          std::to_string(expected_pose_pairs) + ", loaded " +
          std::to_string(research_map_pose_pairs_.size()));
  }
}

/** @brief Install atomic runtime mode validation for ROS parameter updates. */
void EskfNode::registerParameterCallback()
{
  // Parameter callbacks validate source-mode changes before publishing them
  // to the thread-safe mode manager.
  parameter_cb_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& p) {
    for (const auto& x : p) {
      if (x.get_name().rfind("lidar.",0)==0) {
        rcl_interfaces::msg::SetParametersResult rejected;
        rejected.successful=false; rejected.reason="lidar policy is immutable; restart into a new replay epoch";
        return rejected;
      }
    }
    auto m = estimator_->modes();
    for (const auto& x : p) {
      if (x.get_name() == "use_lidar_pose") {
        m.use_lidar_pose = x.as_bool();
      } else if (x.get_name() == "use_gnss") {
        m.use_gnss = x.as_int();
      } else if (x.get_name() == "use_kistler") {
        m.use_kistler = x.as_bool();
      } else if (x.get_name() == "use_wheel_fallback") {
        m.use_wheel_fallback = x.as_bool();
      } else if (x.get_name() == "use_legacy_wheel_twist") {
        use_legacy_wheel_twist_.store(x.as_bool());
      }
    }
    std::string reason;
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = estimator_->setModes(m, reason);
    if (result.successful && shadow_estimator_) {
      std::string shadow_reason;
      if (!shadow_estimator_->setModes(m, shadow_reason)) {
        ++shadow_mismatch_count_;
        if (shadow_first_mismatch_.empty()) shadow_first_mismatch_ = "MODE_SET:" + shadow_reason;
      }
    }
    result.reason = reason;
    return result;
  });
}

/** @brief Create sensor subscriptions with their required QoS and Header-time callbacks. */
void EskfNode::createSubscriptions()
{
  for (const char* source : {"IMU_BOSCH", "IMU_VECTORNAV", "LIDAR", "GNSS", "KISTLER",
                             "KISTLER_STATUS", "WHEEL", "LEGACY_WHEEL_TWIST",
                             "LEGACY_WHEEL_RAW"}) {
    estimator_->expectSource(source);
    if (shadow_estimator_) shadow_estimator_->expectSource(source);
  }
  // At 200 Hz, the default sensor depth of five covers only 25 ms. A busy
  // registration callback can otherwise drop IMU samples from an intact bag.
  auto imu_qos = rclcpp::SensorDataQoS().keep_last(200);
  // Keep reception ordered within a dedicated group so it can run beside
  // expensive non-IMU callbacks on the multi-threaded executor.
  imu_receive_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions imu_options;
  imu_options.callback_group = imu_receive_group_;

  // Sensor callbacks preserve each message Header stamp; IMU queue depth is
  // deliberately larger because LiDAR processing can temporarily occupy an executor.
  bosch_sub_ =
      create_subscription<sensor_msgs::msg::Imu>(get_parameter("topics.bosch_imu").as_string(),
                                                 imu_qos,
                                                 [this](sensor_msgs::msg::Imu::SharedPtr x) {
                                                   const auto received = std::chrono::steady_clock::now();
                                                   estimator_->recordReceived("IMU_BOSCH", received);
                                                   if (shadow_estimator_)
                                                     shadow_estimator_->recordReceived("IMU_BOSCH", received);
                                                   if (x->header.frame_id == "imu_bosch") {
                                                     enqueueImu(bosch_adapter_->bosch(*x), true);
                                                   } else {
                                                     const auto stamp = stampNs(x->header.stamp);
                                                     enqueueInput([this, stamp] {
                                                       std::lock_guard<std::mutex> lock(mutex_);
                                                       estimator_->record("IMU_BOSCH", false, stamp,
                                                                      "FRAME_INVALID");
                                                       if (shadow_estimator_)
                                                         shadow_estimator_->record("IMU_BOSCH", false,
                                                                                    stamp, "FRAME_INVALID");
                                                     }, false, nullptr);
                                                   }
                                                 },
                                                 imu_options);
  vn_imu_sub_ = create_subscription<vectornav_msgs::msg::ImuGroup>(
      get_parameter("topics.vectornav_imu").as_string(),
      rclcpp::SensorDataQoS().keep_last(100),
      [this](vectornav_msgs::msg::ImuGroup::SharedPtr x) {
        const auto received = std::chrono::steady_clock::now();
        estimator_->recordReceived("IMU_VECTORNAV", received);
        if (shadow_estimator_) shadow_estimator_->recordReceived("IMU_VECTORNAV", received);
        if (x->header.frame_id == "vectornav") {
          enqueueImu(vectornav_adapter_->vectorNav(*x), false);
        } else {
          const auto stamp = stampNs(x->header.stamp);
          enqueueInput([this, stamp] {
            std::lock_guard<std::mutex> lock(mutex_);
            estimator_->record("IMU_VECTORNAV", false, stamp, "FRAME_INVALID");
            if (shadow_estimator_)
              shadow_estimator_->record("IMU_VECTORNAV", false, stamp, "FRAME_INVALID");
          }, false, nullptr);
        }
      },
      imu_options);
  if (get_parameter("lidar.atomic_input").as_bool()) {
    lidar_match_sub_ = create_subscription<msg::LidarMatch>(
        get_parameter("lidar.atomic_topic").as_string(),10,
        [this](msg::LidarMatch::SharedPtr x) {
          enqueueInput([this,x] {
            auto pose=std::make_shared<geometry_msgs::msg::PoseWithCovarianceStamped>(x->pose);
            onLidar(pose,x.get());
          },false,"LIDAR");
        });
  } else lidar_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      get_parameter("topics.lidar_pose").as_string(), 10,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr x) {
        enqueueInput([this, x] { onLidar(x); }, false, "LIDAR");
      });
  gnss_sub_ = create_subscription<vectornav_msgs::msg::GpsGroup>(
      get_parameter("topics.gnss").as_string(), 10,
      [this](vectornav_msgs::msg::GpsGroup::SharedPtr x) {
        enqueueInput([this, x] { onGnss(x); }, false, "GNSS");
      });
  kistler_sub_ =
      create_subscription<eav25_bsu_msgs::msg::Kistler>(get_parameter("topics.kistler").as_string(),
                                                        rclcpp::SensorDataQoS(),
                                                        [this](eav25_bsu_msgs::msg::Kistler::SharedPtr x) {
                                                          enqueueInput([this, x] { onKistler(x); }, false, "KISTLER");
                                                        });
  kistler_status_sub_ = create_subscription<eav25_bsu_msgs::msg::KistlerStatus>(
      get_parameter("topics.kistler_status").as_string(),
      rclcpp::SensorDataQoS(),
      [this](eav25_bsu_msgs::msg::KistlerStatus::SharedPtr x) {
        enqueueInput([this, x] {
          std::lock_guard<std::mutex> l(mutex_);
          velocity_adapter_.setStatus(stampNs(x->header.stamp), x->stst);
        }, false, "KISTLER_STATUS");
      });
  wheel_sub_ = create_subscription<eav26_bsu_msgs::msg::WheelSpeed>(
      get_parameter("topics.wheel").as_string(), 10,
      [this](eav26_bsu_msgs::msg::WheelSpeed::SharedPtr x) {
        enqueueInput([this, x] { onWheel(x); }, false, "WHEEL");
      });
  legacy_wheel_sub_ = create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
      get_parameter("topics.legacy_wheel_twist").as_string(),
      10,
      [this](geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr x) {
        enqueueInput([this, x] { onLegacyWheelTwist(x); }, false, "LEGACY_WHEEL_TWIST");
      });
  legacy_wheel_source_sub_ = create_subscription<eav25_bsu_msgs::msg::Wheels_Speed_01>(
      get_parameter("topics.legacy_wheel_source").as_string(),
      rclcpp::SensorDataQoS(),
      [this](eav25_bsu_msgs::msg::Wheels_Speed_01::SharedPtr x) {
        enqueueInput([this, x] { onLegacyWheelSource(x); }, false, "LEGACY_WHEEL_RAW");
      });
  steering_sub_ = create_subscription<eav26_bsu_msgs::msg::PsaStatus>(
      get_parameter("topics.steering").as_string(),
      10,
      [this](eav26_bsu_msgs::msg::PsaStatus::SharedPtr x) {
        enqueueInput([this, x] {
          std::lock_guard<std::mutex> l(mutex_);
          steering_rad_ = x->actual_pos_rad;
        }, false, "STEERING");
      });
  planner_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
      get_parameter("topics.planner_s").as_string(),
      10,
      [this](std_msgs::msg::Float32MultiArray::SharedPtr x) {
        if (x->data.size() < 4) {
          return;
        }
        enqueueInput([this, x] {
          std::lock_guard<std::mutex> l(mutex_);
          planner_traj_ = x->data[1];
          planner_s_ = x->data[3];
        }, false, "PLANNER");
      });
  // global_init keeps its latest successful pose as a transient-local sample;
  // request matching durability so an ESKF started later can initialize from it.
  const auto init_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  init_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      get_parameter("topics.initial_pose").as_string(),
      init_qos,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr x) {
        enqueueInput([this, x] { onInitialPose(x); }, false, nullptr);
      });
  const auto debug_pose_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  global_init_final_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/global_init/debug/final_pose", debug_pose_qos,
      [this](geometry_msgs::msg::PoseStamped::SharedPtr x) {
        enqueueInput([this, x] { onGlobalInitFinalPose(x); }, false, nullptr);
      });
}

/** @brief Create activation, sensor-mode and historical-state services. */
void EskfNode::createServices()
{
  // Services share the node mutex for state snapshots, while mode validation
  // is owned by SensorModeManager.
  trigger_ = create_service<std_srvs::srv::SetBool>(
      "trigger_node",
      [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
             std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
        std::lock_guard<std::mutex> l(mutex_);
        if (!req->data) {
          if (active_ || activation_requested_)
            RCLCPP_INFO(get_logger(), "ESKF publication disabled; filtering continues");
          activation_requested_ = false;
          activation_wait_reason_.clear();
          active_ = false;
          output_->setPublishingEnabled(false);
          res->success = true;
          res->message = "publication disabled; filtering continues";
          return;
        }
        // SetBool is an idempotent command. A repeated activation must not
        // disable an already publishing estimator when a later health sample
        // has become stale.
        if (active_) {
          activation_requested_ = true;
          output_->setPublishingEnabled(true);
          res->success = true;
          res->message = "publication already enabled";
          return;
        }
        // The request persists: a not-yet-healthy filter activates itself later
        // without the operator repeating the trigger.
        activation_requested_ = true;
        if (tryActivate()) {
          res->success = true;
          res->message = "publication enabled";
          return;
        }
        const bool initialized = estimator_->initialized();
        res->success = initialized;
        res->message = (initialized ? "activation requested; waiting: "
                                    : "activation requested; filter not initialized; waiting: ") +
                       activation_wait_reason_;
      });
  mode_service_ = create_service<eskf_localizer::srv::SetSensorModes>(
      "set_sensor_modes",
      [this](const std::shared_ptr<eskf_localizer::srv::SetSensorModes::Request> req,
             std::shared_ptr<eskf_localizer::srv::SetSensorModes::Response> res) {
        auto m = estimator_->modes();
        const auto old_modes = m;
        m.use_lidar_pose = req->use_lidar_pose;
        m.use_gnss = req->use_gnss;
        res->success = estimator_->setModes(m, res->message);
        if (res->success && shadow_estimator_) {
          std::string shadow_reason;
          if (!shadow_estimator_->setModes(m, shadow_reason)) {
            ++shadow_mismatch_count_;
            if (shadow_first_mismatch_.empty()) shadow_first_mismatch_ =
                "SERVICE_MODE_SET:" + shadow_reason;
          }
        }
        {
          std::lock_guard<std::mutex> l(mutex_);
          res->current_state = trackingStateName(trackingState(now().nanoseconds()));
        }
        if (res->success) {
          set_parameters({rclcpp::Parameter("use_lidar_pose", m.use_lidar_pose),
                          rclcpp::Parameter("use_gnss", m.use_gnss)});
          if (old_modes.use_lidar_pose != m.use_lidar_pose || old_modes.use_gnss != m.use_gnss) {
            RCLCPP_INFO(get_logger(), "ESKF fusion mode LiDAR=%s GNSS=%d",
                        m.use_lidar_pose ? "ON" : "OFF", m.use_gnss);
          }
        }
      });
  history_service_ = create_service<eskf_localizer::srv::GetHistoricalPose>(
      "get_historical_pose",
      [this](const std::shared_ptr<eskf_localizer::srv::GetHistoricalPose::Request> req,
             std::shared_ptr<eskf_localizer::srv::GetHistoricalPose::Response> res) {
        std::lock_guard<std::mutex> l(mutex_);
        Estimate e;
        const int64_t stamp = stampNs(req->stamp);
        if (!estimator_->initialized() || !estimator_->at(stamp, e)) {
          res->reason = "OUTSIDE_HISTORY_OR_IMU_GAP";
          return;
        }
        const Eigen::Vector3d p = e.x.p - e.x.R * imu_in_base_;
        const Eigen::Quaterniond q(e.x.R);
        res->pose.header.stamp = req->stamp;
        res->pose.header.frame_id = "map";
        res->pose.pose.pose.position.x = p.x();
        res->pose.pose.pose.position.y = p.y();
        res->pose.pose.pose.position.z = p.z();
        res->pose.pose.pose.orientation.x = q.x();
        res->pose.pose.pose.orientation.y = q.y();
        res->pose.pose.pose.orientation.z = q.z();
        res->pose.pose.pose.orientation.w = q.w();
        Eigen::Matrix<double, 6, 15> J = Eigen::Matrix<double, 6, 15>::Zero();
        J.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity();
        J.block<3, 3>(0, 6) = e.x.R * skew(imu_in_base_);
        J.block<3, 3>(3, 6) = e.x.R;
        const auto P = (J * e.P * J.transpose()).eval();
        for (int i = 0; i < 6; ++i) {
          for (int j = 0; j < 6; ++j) {
            res->pose.pose.covariance[i * 6 + j] = P(i, j);
          }
        }
        res->success = true;
        res->reason = "ACCEPT";
      });
  relocalize_service_ = create_service<eskf_localizer::srv::Relocalize>(
      "relocalize",
      std::bind(&EskfNode::onRelocalize, this, _1, std::placeholders::_2),
      rclcpp::ServicesQoS(),
      compute_group_);
}

/** @brief Create diagnostics publishers and the periodic status timer. */
void EskfNode::createPublishers()
{
  state_pub_ = create_publisher<std_msgs::msg::String>("/eskf_state", 10);
  diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("diagnostics", 10);
  diagnostics_ = std::make_unique<Diagnostics>(get_logger(), state_pub_, diag_pub_);
  status_timer_ =
      create_wall_timer(std::chrono::milliseconds(100), std::bind(&EskfNode::publishStatus, this));
}

/**
 * @brief Initialize replay exactly once after both the accepted pose and selected IMU exist.
 * @note The state is formed at the IMU reference point using the cached base lever arm.
 */
void EskfNode::tryInitialize()
{
  if (!estimator_->haveImu()) return;
  estimator_->initializeIfReady();
  if (shadow_estimator_) {
    shadow_estimator_->initializeIfReady();
    compareShadowState("INITIALIZE");
  }
  logInitializationReport();
  if (activation_requested_) tryActivate();
}

/** @brief Emit one event-level record per initialization decision. */
void EskfNode::logInitializationReport()
{
  const auto& report = estimator_->initializationReport();
  if (report.serial == 0 || report.serial == last_init_report_serial_) return;
  last_init_report_serial_ = report.serial;
  if (!report.accepted) {
    RCLCPP_ERROR(get_logger(),
        "ESKF_INITIALIZATION_REJECTED reason=%s pose_header_ns=%ld pose_age_ms=%.1f",
        report.rejection.c_str(), static_cast<long>(report.pose_stamp_ns),
        report.pose_age_ns * 1e-6);
    return;
  }
  RCLCPP_INFO(get_logger(),
      "ESKF_INITIALIZED pose_header_ns=%ld state_stamp_ns=%ld pose_age_ms=%.1f "
      "repropagated=%d aligned=%d seed=%s seed_vx=%.2f",
      static_cast<long>(report.pose_stamp_ns), static_cast<long>(report.state_stamp_ns),
      report.pose_age_ns * 1e-6, report.repropagated ? 1 : 0, report.aligned ? 1 : 0,
      report.seed_source.c_str(), report.seed_vx);
}

/** @brief Fulfil a persistent activation request once health is satisfied. Caller holds mutex_. */
bool EskfNode::tryActivate()
{
  if (active_) return true;
  if (!activation_requested_) return false;
  if (!estimator_->initialized()) {
    activation_wait_reason_ = "filter is not initialized";
    return false;
  }
  const auto now_ns = now().nanoseconds();
  const auto steady_now = std::chrono::steady_clock::now();
  const bool sim_paused = updateSimulationClockState(now_ns, steady_now);
  const auto activation = estimator_->activationDecision(
      now_ns, steady_now, active_, 0, sim_paused, planner_traj_, planner_s_);
  if (!activation.allowed) {
    std::ostringstream reason;
    reason << "state=" << trackingStateName(activation.state)
           << " imu=" << (activation.imu_fresh ? "fresh" : "stale_or_missing")
           << " velocity=" << (activation.velocity_fresh ? "fresh" : "stale_or_missing")
           << " filter=" << (activation.filter_valid ? "valid" : "invalid_or_time_misaligned")
           << " sim_clock=" << (sim_paused ? "paused" : "advancing");
    activation_wait_reason_ = reason.str();
    return false;
  }
  active_ = true;
  active_since_steady_ = steady_now;
  active_since_ros_ns_ = now_ns;
  output_->setPublishingEnabled(true);
  activation_wait_reason_.clear();
  output_->publishEstimate(estimator_->current(), estimator_->currentImu());
  if (formal_100hz_) last_formal_output_ns_ = estimator_->current().x.stamp_ns;
  RCLCPP_INFO(get_logger(), "ESKF publication activated state=%s",
              trackingStateName(activation.state));
  return true;
}

/**
 * @brief Reset from a fresh global_init pose while valid sensors confirm the vehicle is stopped.
 * @note Caller holds mutex_. Biases and covariance return to the established initial values;
 *       event IDs remain monotonic while replay identities and pending observations are cleared.
 */
bool EskfNode::resetToPose(const geometry_msgs::msg::PoseWithCovarianceStamped& message,
                           bool stationary_confirmed, std::string& reason)
{
  if (message.header.frame_id != "map") {
    reason = "FRAME_ID_NOT_MAP";
    return false;
  }
  Eigen::Quaterniond orientation;
  try {
    const auto& q = message.pose.pose.orientation;
    orientation = checkedQuaternion(q.x, q.y, q.z, q.w);
  } catch (const std::invalid_argument&) {
    reason = "INVALID_ORIENTATION";
    return false;
  }
  const auto& p = message.pose.pose.position;
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
    reason = "INVALID_POSITION";
    return false;
  }
  StateEstimator::RelocalizationRequest request;
  request.p_base = Eigen::Vector3d(p.x, p.y, p.z);
  request.R = orientation.toRotationMatrix();
  request.pose_stamp_ns = stampNs(message.header.stamp);
  request.now_ns = now().nanoseconds();
  request.steady_now = std::chrono::steady_clock::now();
  request.stationary_confirmed = stationary_confirmed;
  if (!estimator_->relocalize(request, reason)) return false;
  if (shadow_estimator_) {
    std::string shadow_reason;
    if (!shadow_estimator_->relocalize(request, shadow_reason)) {
      ++shadow_mismatch_count_;
      if (shadow_first_mismatch_.empty()) shadow_first_mismatch_ =
          "RELOCALIZE:" + shadow_reason;
    }
    compareShadowState("RELOCALIZE", static_cast<uint64_t>(request.pose_stamp_ns));
  }
  if (output_predictor_) output_predictor_->reset(estimator_->current(), estimator_->currentImu());
  next_output_ns_ = 0;
  // Drop queued callbacks from the old epoch only after a successful reset.
  {
    std::lock_guard<std::mutex> queue_lock(imu_queue_mutex_);
    input_epoch_.fetch_add(1, std::memory_order_release);
    imu_queue_.clear();
  }
  if (active_) {
    active_since_steady_ = request.steady_now;
    active_since_ros_ns_ = request.now_ns;
  }
  output_->publishEstimate(estimator_->current(), estimator_->selectedImu());
  if (formal_100hz_) last_formal_output_ns_ = estimator_->current().x.stamp_ns;
  RCLCPP_WARN(get_logger(),
      "ESKF_RELOCALIZED pose_header_ns=%ld epoch_imu_ns=%ld pending_cleared=1",
      static_cast<long>(request.pose_stamp_ns),
      static_cast<long>(estimator_->current().x.stamp_ns));
  return true;
}

/** @brief Apply operator-requested relocation without treating transient-local repeats as commands. */
void EskfNode::onRelocalize(
    const std::shared_ptr<eskf_localizer::srv::Relocalize::Request> request,
    std::shared_ptr<eskf_localizer::srv::Relocalize::Response> response)
{
  std::lock_guard<std::mutex> lock(mutex_);
  response->success = resetToPose(request->pose, request->stationary_confirmed, response->reason);
  if (!response->success) {
    RCLCPP_ERROR(get_logger(), "ESKF_RELOCALIZE_REJECTED reason=%s", response->reason.c_str());
  }
}

/** @brief Combine observation freshness with selected-IMU availability. */
int64_t EskfNode::activeElapsedNs(
    int64_t now_ns, std::chrono::steady_clock::time_point steady_now) const
{
  if (get_parameter("use_sim_time").as_bool() && active_since_ros_ns_ > 0)
    return std::max<int64_t>(0, now_ns - active_since_ros_ns_);
  if (active_since_steady_.time_since_epoch().count() > 0)
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        steady_now - active_since_steady_).count();
  return 0;
}

TrackingState EskfNode::trackingState(int64_t now_ns) const
{
  return estimator_->trackingState(now_ns, active_,
      activeElapsedNs(now_ns, std::chrono::steady_clock::now()),
      planner_traj_, planner_s_);
}

/** @brief Distinguish a paused simulated clock from a real sensor outage. */
bool EskfNode::updateSimulationClockState(
    int64_t now_ns, std::chrono::steady_clock::time_point steady_now)
{
  return estimator_->observeClock(now_ns, get_parameter("use_sim_time").as_bool(), steady_now);
}

/**
 * @brief Submit an event or retain it while Header-time IMU history catches up.
 * @param e Core event carrying sensor acquisition time and unique node event ID.
 * @param source Diagnostic channel name; Kistler axis splits remain distinct events.
 */


bool EskfNode::addEvent(const SensorEvent& event, const std::string& source)
{
  return addEvent(event, source, event);
}

bool EskfNode::addEvent(const SensorEvent& event, const std::string& source,
                        const SensorEvent& shadow_override)
{
  auto report = estimator_->submit(event, source);
  if (shadow_estimator_) {
    auto shadow_event = shadow_override;
    const auto shadow_id = shadow_estimator_->nextEventId();
    const bool id_matches = shadow_id == event.id;
    shadow_event.id = event.id;
    const auto shadow_report = shadow_estimator_->submit(shadow_event, source);
    compareShadowSubmissions(source, {report}, {shadow_report});
    if (!id_matches) {
      ++shadow_mismatch_count_;
      if (shadow_first_mismatch_.empty()) shadow_first_mismatch_ = source + ":generated event id mismatch";
    }
  }
  consumeSubmission(report);
  return report.accepted;
}

void EskfNode::consumeSubmission(const StateEstimator::Submission& report)
{
  max_replay_elapsed_ms_window_ = std::max(max_replay_elapsed_ms_window_,
                                           report.max_replay_ms);
  if (report.lidar_deferred) {
    ++lidar_deferred_window_;
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                         "LiDAR delayed for IMU coverage: %s",
                         report.deferred_reason.c_str());
  }
  for (const auto& completed : report.completed) recordEventResult(completed);
}

/** @brief Update aggregate/source diagnostics and publish after accepted filter events. */
void EskfNode::recordEventResult(const StateEstimator::CompletedEvent& completed)
{
  const auto& event = completed.event;
  const auto& source = completed.source;
  const auto& result = completed.result;
  if (lidar_header_yaw_file_ && source == "LIDAR" && completed.header_update) {
    const auto& trace = *completed.header_update;
    const auto* match = std::get_if<LidarPoseMeasurement>(&event.data);
    const auto yaw_of = [](const Eigen::Matrix3d& R) {
      return std::atan2(R(1, 0), R(0, 0));
    };
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const auto& u = result.update;
    lidar_header_yaw_file_ << std::setprecision(17) << event.stamp_ns << ','
        << (match ? match->observation_id : 0) << ',' << (completed.fused ? 1 : 0) << ','
        << yaw_of(trace.before.x.R) << ',' << (match ? yaw_of(match->R_base) : nan) << ','
        << yaw_of(trace.after.x.R) << ',' << trace.before.x.bg.z() << ','
        << trace.after.x.bg.z() << ','
        << (u.innovation.size() > 5 ? u.innovation[5] : nan) << ','
        << (u.kalman_gain.rows() > 8 && u.kalman_gain.cols() > 5 ? u.kalman_gain(8, 5) : nan)
        << ',' << (u.measurement_covariance.rows() > 5 ? u.measurement_covariance(5, 5) : nan)
        << ',' << trace.before.x.p.x() << ',' << trace.before.x.p.y() << ','
        << trace.after.x.p.x() << ',' << trace.after.x.p.y() << '\n';
  }
  if (kistler_gain_file_) {
    if (const auto* optical = std::get_if<OpticalVelocityMeasurement>(&event.data)) {
      const auto& u = result.update;
      const bool valid_gain = u.kalman_gain.rows() == 15;
      for (int col = 0; col < static_cast<int>(optical->use_x) + static_cast<int>(optical->use_y); ++col) {
        const int axis = optical->use_x ? col : 1;
        const double nan = std::numeric_limits<double>::quiet_NaN();
        auto gain = [&](int row) { return valid_gain && col < u.kalman_gain.cols()
            ? u.kalman_gain(row, col) : nan; };
        kistler_gain_file_ << std::setprecision(17) << event.stamp_ns << ',' << axis << ','
            << (completed.fused ? 1 : 0) << ','
            << (col < u.innovation.size() ? u.innovation[col] : nan) << ','
            << (col < u.measurement_covariance.rows() ? u.measurement_covariance(col, col) : nan)
            << ',' << gain(0) << ',' << gain(1) << ',' << gain(3) << ',' << gain(4)
            << ',' << gain(8) << ',' << gain(11) << ',' << u.nis << '\n';
      }
    }
  }
  if (event_trace_file_ && completed.has_trace_before &&
      (event_trace_start_ns_ == 0 || event.stamp_ns >= event_trace_start_ns_) &&
      (event_trace_end_ns_ == 0 || event.stamp_ns <= event_trace_end_ns_)) {
    const auto& before_p = completed.p_before;
    const auto& after_p = completed.current.x.p;
    const auto& before_v = completed.v_before;
    const auto& after_v = completed.current.x.v;
    const Eigen::Quaterniond before_q = completed.q_before.normalized();
    const Eigen::Quaterniond after_q(completed.current.x.R);
    const double yaw_before = before_q.toRotationMatrix().eulerAngles(2, 1, 0)[0];
    const double yaw_after = after_q.toRotationMatrix().eulerAngles(2, 1, 0)[0];
    const double yaw_mid = yaw_before + 0.5 * std::remainder(
        yaw_after - yaw_before, 2.0 * M_PI);
    const double dx = after_p.x() - before_p.x();
    const double dy = after_p.y() - before_p.y();
    const double dz = after_p.z() - before_p.z();
    std::array<double, 6> innovation, covariance;
    std::array<double, 8> measurement;
    innovation.fill(std::numeric_limits<double>::quiet_NaN());
    covariance.fill(std::numeric_limits<double>::quiet_NaN());
    measurement.fill(std::numeric_limits<double>::quiet_NaN());
    const auto& update = completed.result.update;
    const auto n = std::min<size_t>(innovation.size(), update.innovation.size());
    for (size_t i = 0; i < n; ++i) innovation[i] = update.innovation[i];
    const auto rn = std::min<size_t>(covariance.size(), update.measurement_covariance.rows());
    for (size_t i = 0; i < rn; ++i) covariance[i] = update.measurement_covariance(i, i);
    if (const auto* imu = std::get_if<ImuSample>(&event.data)) {
      for (int i = 0; i < 3; ++i) {
        measurement[i] = imu->omega(i);
        measurement[i + 3] = imu->force(i);
      }
    } else if (const auto* lidar = std::get_if<LidarPoseMeasurement>(&event.data)) {
      measurement[0] = lidar->p_base.x(); measurement[1] = lidar->p_base.y();
      measurement[2] = lidar->p_base.z();
      measurement[3] = Eigen::Quaterniond(lidar->R_base).toRotationMatrix().eulerAngles(2, 1, 0)[0];
    } else if (const auto* gnss = std::get_if<GnssMeasurement>(&event.data)) {
      measurement[0] = gnss->position_map.x(); measurement[1] = gnss->position_map.y();
      measurement[2] = gnss->covariance(0, 0); measurement[3] = gnss->covariance(1, 1);
    } else if (const auto* optical = std::get_if<OpticalVelocityMeasurement>(&event.data)) {
      measurement[0] = optical->xy.x(); measurement[1] = optical->xy.y();
      measurement[2] = optical->variance; measurement[3] = optical->variance;
      measurement[4] = optical->use_x ? 1.0 : 0.0; measurement[5] = optical->use_y ? 1.0 : 0.0;
    } else if (const auto* wheel = std::get_if<WheelVelocityMeasurement>(&event.data)) {
      measurement[0] = wheel->speed_m_s; measurement[1] = wheel->variance;
    }
    const double age_ms = (completed.frontier_before_ns - event.stamp_ns) * 1e-6;
    event_trace_file_ << std::setprecision(17) << source << ',' << event.stamp_ns << ','
        << completed.frontier_before_ns << ',' << completed.current.x.stamp_ns << ',' << age_ms
        << ',' << (result.accepted ? 1 : 0) << ',' << result.reason << ',' << result.replayed
        << ',' << before_p.x() << ',' << before_p.y() << ',' << before_p.z()
        << ',' << after_p.x() << ',' << after_p.y() << ',' << after_p.z()
        << ',' << dx << ',' << dy << ',' << dz
        << ',' << dx * std::cos(yaw_mid) + dy * std::sin(yaw_mid)
        << ',' << -dx * std::sin(yaw_mid) + dy * std::cos(yaw_mid)
        << ',' << std::remainder(yaw_after - yaw_before, 2.0 * M_PI)
        << ',' << before_v.x() << ',' << before_v.y() << ',' << before_v.z()
        << ',' << after_v.x() << ',' << after_v.y() << ',' << after_v.z()
        << ',' << update.nis;
    for (const auto value : innovation) event_trace_file_ << ',' << value;
    for (const auto value : covariance) event_trace_file_ << ',' << value;
    for (const auto value : measurement) event_trace_file_ << ',' << value;
    event_trace_file_ << ',' << result.revised_decisions.size() << ',' << event.id << ',';
    if (const auto* match=std::get_if<LidarPoseMeasurement>(&event.data))
      event_trace_file_ << match->observation_id;
    else event_trace_file_ << "-1";
    event_trace_file_ << ',' << (completed.fused ? 1 : 0) << ','
        << (source=="LIDAR" ? update.reason : result.reason) << ',';
    for (size_t i=0;i<result.revised_decisions.size();++i) {
      const auto& revision=result.revised_decisions[i];
      if (i) event_trace_file_ << ';';
      event_trace_file_ << revision.id << '@' << revision.stamp_ns << '@'
          << (revision.measurement_accepted ? 1 : 0) << '@' << revision.reason << '@'
          << revision.nis;
    }
    event_trace_file_ << ',' << update.monitor_statistic << ','
        << (update.monitor_faulted ? 1 : 0);
    const auto& s8 = completed.sim8_state;
    bool shadow = false;
    if (const auto* o = std::get_if<OpticalVelocityMeasurement>(&event.data))
      shadow = o->supervisor_only;
    else if (const auto* w = std::get_if<WheelVelocityMeasurement>(&event.data))
      shadow = w->supervisor_only;
    event_trace_file_ << ',' << static_cast<int>(s8.phase) << ',' << s8.epoch
        << ',' << static_cast<int>(s8.rho_l) << ',' << static_cast<int>(s8.rho_p)
        << ',' << s8.window_dpl[0] << ',' << s8.window_dpl[1] << ',' << s8.window_yaw
        << ',' << s8.window_k << ',' << s8.window_w << ',' << s8.window_cons
        << ',' << (s8.match_kistler ? 1 : 0) << ',' << (s8.match_wheel ? 1 : 0)
        << ',' << static_cast<int>(s8.trust_source) << ',' << s8.vel_mu_x
        << ',' << s8.d_P_window[0] << ',' << s8.d_P_window[1]
        << ',' << s8.d_P_init[0] << ',' << s8.d_P_init[1]
        << ',' << s8.d_P_rem[0] << ',' << s8.d_P_rem[1]
        << ',' << s8.d_P_candidate[0] << ',' << s8.d_P_candidate[1]
        << ',' << (s8.d_P_candidate_valid ? 1 : 0)
        << ',' << s8.frame_r_x << ',' << s8.frame_r_y << ',' << s8.frame_r_yaw
        << ',' << s8.frame_base_nis << ',' << update.raw_model_nis
        << ',' << s8.last_beta << ',' << (s8.last_beta_sign_ok ? 1 : 0)
        << ',' << s8.last_c_actual << ',' << s8.last_c_max << ',' << s8.corr_total
        << ',' << static_cast<int>(s8.veto_source) << ',' << (s8.suppress_wheel ? 1 : 0)
        << ',' << s8.suppress_until_ns << ',' << (s8.would_be_veto ? 1 : 0)
        << ',' << (s8.frame_reject_sentinel_unverified ? 1 : 0)
        << ',' << (s8.frame_bypass_monitor ? 1 : 0) << ',' << (shadow ? 1 : 0)
        << ',' << static_cast<int>(s8.last_action) << ',' << s8.reject_reason.data()
        << '\n';
  }
  if (source == "LIDAR") {
    logLidarEvent(completed.fused, result.reason);
    if (lidar_observation_pub_) {
      const auto& z=std::get<LidarPoseMeasurement>(event.data);
      const auto& u=result.update;
      diagnostic_msgs::msg::DiagnosticArray array;
      array.header.stamp=rclcpp::Time(z.stamp_ns); array.header.frame_id=z.frame_id;
      diagnostic_msgs::msg::DiagnosticStatus status;
      status.name="eskf_localizer/lidar_observation"; status.hardware_id=z.backend;
      status.level=completed.fused ? 0 : 1; status.message=result.reason;
      const auto put=[&](const std::string& key,const std::string& value) {
        diagnostic_msgs::msg::KeyValue kv; kv.key=key; kv.value=value; status.values.push_back(kv);
      };
      const auto matrix=[&](const std::string& key,const auto& value) {
        std::ostringstream text; text<<std::setprecision(17)<<value; put(key,text.str());
      };
      put("observation_id",std::to_string(z.observation_id));
      put("event_id",std::to_string(event.id)); put("header_ns",std::to_string(z.stamp_ns));
      put("backend",z.backend); put("quality",u.quality); put("quality_reason",u.quality_reason);
      put("matcher_valid",z.matcher_valid ? (*z.matcher_valid ? "true":"false") : "missing");
      put("converged",z.converged ? (*z.converged ? "true":"false") : "missing");
      put("fitness",z.fitness ? std::to_string(*z.fitness) : "missing");
      put("match_score",z.match_score ? std::to_string(*z.match_score) : "missing");
      put("correspondences",z.correspondences ? std::to_string(*z.correspondences) : "missing");
      put("coverage",z.coverage ? std::to_string(*z.coverage) : "missing");
      put("inlier_ratio",z.inlier_ratio ? std::to_string(*z.inlier_ratio) : "missing");
      put("fusion_state",u.fusion_state); put("recovery_requested",u.recovery_requested ? "true":"false");
      put("dimension",std::to_string(u.observation_dimension));
      put("nis",std::to_string(u.nis)); put("raw_nis",std::to_string(u.raw_model_nis));
      put("reference_statistic",std::to_string(u.raw_nis));
      put("reference_gate_statistic",std::to_string(u.raw_nis));
      put("counterfactual_full6d_reference_nis",std::to_string(u.full_reference_nis));
      put("counterfactual_full6d_physical_gate",u.full_physical_gate_pass ? "pass":"reject");
      put("downweighted_nis",std::to_string(u.nis));
      put("inflation_multiplier",std::to_string(u.inflation_multiplier));
      put("robust_applied",u.robust_applied ? "true":"false");
      put("monitor_statistic",std::to_string(u.monitor_statistic));
      put("monitor_faulted",u.monitor_faulted ? "true":"false");
      put("acceptance_reason",u.accepted && u.robust_applied ? "ACCEPT_ROBUST_INFLATION" : u.reason);
      put("reference_semantics",u.observation_dimension==6 ? "fixed_6d_reference" : "projected_subspace_reference");
      put("residual_axes",z.horizontal_yaw_only ? "map_position_m,map_horizontal_yaw_rad" :
          "map_position_m,prior_body_right_attitude_rad");
      matrix("input_covariance",u.input_measurement_covariance);
      matrix("base_R",u.base_measurement_covariance); matrix("update_R",u.measurement_covariance);
      matrix("reference_R",u.gate_measurement_covariance); matrix("projection",u.reliable_projection);
      matrix("raw_innovation",u.raw_innovation); matrix("kalman_gain",u.kalman_gain);
      if (u.prior_state_covariance.size()!=0) {
        matrix("prior_state_covariance",u.prior_state_covariance);
        matrix("observation_jacobian",u.observation_jacobian);
        matrix("innovation_covariance",u.innovation_covariance);
      }
      matrix("header_joseph_dp_map",u.position_correction);
      matrix("header_joseph_dp_body",u.body_position_correction);
      put("frontier_before_ns",std::to_string(completed.frontier_before_ns));
      put("frontier_after_ns",std::to_string(completed.current.x.stamp_ns));
      if(completed.has_trace_before) matrix("frontier_delta_including_propagation_and_replay",
          completed.current.x.p-completed.p_before);
      array.status.push_back(std::move(status)); lidar_observation_pub_->publish(array);
    }
  }
  if (completed.imu_gap) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
        "IMU replay gap: incoming=%ld current=%ld delta_ms=%.3f",
        static_cast<long>(event.stamp_ns),
        static_cast<long>(completed.current.x.stamp_ns),
        (event.stamp_ns - completed.current.x.stamp_ns) * 1e-6);
  }
  if (completed.publish_estimate && !formal_100hz_) {
    output_->publishEstimate(completed.current, completed.current_imu);
  }
}

/** @brief Accumulate one final LiDAR event outcome for the one-second production summary. */
void EskfNode::logLidarEvent(bool fused, const std::string& reason)
{
  if (fused) {
    ++lidar_fused_window_;
  } else {
    ++lidar_rejected_window_;
    ++lidar_reject_reasons_window_[reason.empty() ? "UNKNOWN" : reason];
  }
}

/**
 * @brief Resolve the 100 ms Kistler/Wheel arbitration window using sensor timestamps.
 * @param now_ns Current selected IMU Header time, not callback wall time.
 */
void EskfNode::publishVelocityReports(const StateEstimator::VelocityReports& reports)
{
  for (const auto& report : reports.reports) consumeSubmission(report);
}

void EskfNode::compareShadowState(const std::string& source, uint64_t event_id,
                                  bool accepted, const std::string& reason)
{
  if (!shadow_estimator_ || !shadow_trace_file_) return;
  const auto n0 = estimator_->current();
  const auto s0 = shadow_estimator_->current();
  const auto imu_n0 = estimator_->currentImu();
  const auto imu_s0 = shadow_estimator_->currentImu();
  const double p_error = (n0.x.p - s0.x.p).norm();
  const double v_error = (n0.x.v - s0.x.v).norm();
  const Eigen::Matrix3d dR = n0.x.R.transpose() * s0.x.R;
  const double attitude_error = Eigen::AngleAxisd(dR).angle();
  const double bias_error = std::max((n0.x.bg - s0.x.bg).cwiseAbs().maxCoeff(),
                                     (n0.x.ba - s0.x.ba).cwiseAbs().maxCoeff());
  const double p_fro = (n0.P - s0.P).norm() / std::max(1.0, n0.P.norm());
  const double p_max = (n0.P - s0.P).cwiseAbs().maxCoeff();
  const bool stamps_match = n0.x.stamp_ns == s0.x.stamp_ns &&
                            imu_n0.stamp_ns == imu_s0.stamp_ns;
  const bool state_match = stamps_match && p_error <= 1e-5 && v_error <= 1e-5 &&
      attitude_error <= 1e-6 && bias_error <= 1e-6 && p_fro <= 1e-6;
  ++shadow_comparison_count_;
  if (!state_match && shadow_gain_mode_ == 0) {
    ++shadow_state_mismatch_count_;
    if (!shadow_expected_divergence_) ++shadow_mismatch_count_;
    if (shadow_first_mismatch_.empty()) {
      std::ostringstream first;
      first << source << ":" << event_id << "@" << n0.x.stamp_ns
            << " p=" << p_error << " v=" << v_error << " theta=" << attitude_error
            << " bias=" << bias_error << " P_rel=" << p_fro;
      shadow_first_mismatch_ = first.str();
    }
  }
  // Full P snapshots are expensive. Compare every submission in memory, but
  // persist on a configurable simulated-time cadence and optionally on mismatch.
  const bool checkpoint_due = shadow_last_trace_stamp_ns_ == std::numeric_limits<int64_t>::min() ||
      std::llabs(n0.x.stamp_ns - shadow_last_trace_stamp_ns_) >= shadow_trace_period_ns_;
  if (shadow_seed_trace_file_ && source == "IMU" && event_id > 0 &&
      n0.x.stamp_ns == event_id && s0.x.stamp_ns == event_id &&
      n0.x.stamp_ns >= research_map_pose_start_ns_ &&
      n0.x.stamp_ns <= research_map_pose_end_ns_ &&
      n0.x.stamp_ns / 10000000LL > last_shadow_seed_trace_ns_ / 10000000LL) {
    const Eigen::Quaterniond q(s0.x.R);
    shadow_seed_trace_file_ << std::setprecision(17) << s0.x.stamp_ns << ','
        << s0.x.p.x() << ',' << s0.x.p.y() << ',' << s0.x.p.z() << ','
        << s0.x.v.x() << ',' << s0.x.v.y() << ',' << s0.x.v.z() << ','
        << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w() << ','
        << s0.x.bg.x() << ',' << s0.x.bg.y() << ',' << s0.x.bg.z() << ','
        << s0.x.ba.x() << ',' << s0.x.ba.y() << ',' << s0.x.ba.z();
    for (int i = 0; i < 15; ++i)
      for (int j = 0; j < 15; ++j) shadow_seed_trace_file_ << ',' << s0.P(i, j);
    shadow_seed_trace_file_ << '\n';
    last_shadow_seed_trace_ns_ = s0.x.stamp_ns;
  }
  if (!checkpoint_due && (!shadow_trace_every_mismatch_ || state_match || shadow_gain_mode_ != 0)) return;
  shadow_last_trace_stamp_ns_ = n0.x.stamp_ns;
  shadow_trace_file_ << std::setprecision(17) << source << ',' << event_id << ','
      << (accepted ? 1 : 0) << ',' << reason << ',' << n0.x.stamp_ns << ','
      << s0.x.stamp_ns << ',' << imu_n0.stamp_ns << ',' << imu_s0.stamp_ns << ','
      << p_error << ',' << v_error << ',' << attitude_error << ',' << bias_error << ','
      << p_fro << ',' << p_max << ',' << (estimator_->initialized() ? 1 : 0) << ','
      << (shadow_estimator_->initialized() ? 1 : 0);
  for (const Estimate* estimate : {&n0, &s0})
  {
    const Eigen::Quaterniond q(estimate->x.R);
    const std::array<double, 16> x{
      estimate->x.p.x(), estimate->x.p.y(), estimate->x.p.z(),
      estimate->x.v.x(), estimate->x.v.y(), estimate->x.v.z(),
      q.x(), q.y(), q.z(), q.w(), estimate->x.bg.x(), estimate->x.bg.y(),
      estimate->x.bg.z(), estimate->x.ba.x(), estimate->x.ba.y(), estimate->x.ba.z()};
    for (double value : x) shadow_trace_file_ << ',' << value;
  }
  for (const Estimate* estimate : {&n0, &s0})
    for (int i = 0; i < 15; ++i)
      for (int j = 0; j < 15; ++j) shadow_trace_file_ << ',' << estimate->P(i, j);
  shadow_trace_file_ << '\n';

}

void EskfNode::compareShadowSubmissions(const std::string& source,
    const std::vector<StateEstimator::Submission>& primary,
    const std::vector<StateEstimator::Submission>& shadow)
{
  if (!shadow_estimator_) return;
  bool outcomes_match = primary.size() == shadow.size();
  const bool enforce_equivalence = shadow_gain_mode_ == 0 && !shadow_expected_divergence_;
  const size_t count = std::min(primary.size(), shadow.size());
  for (size_t i = 0; i < count; ++i) {
    if (enforce_equivalence)
      outcomes_match = outcomes_match && primary[i].accepted == shadow[i].accepted &&
          primary[i].lidar_deferred == shadow[i].lidar_deferred &&
          primary[i].deferred_reason == shadow[i].deferred_reason;
    outcomes_match = outcomes_match && primary[i].completed.size() == shadow[i].completed.size();
    const size_t completed = std::min(primary[i].completed.size(), shadow[i].completed.size());
    for (size_t j = 0; j < completed; ++j) {
      const auto& a = primary[i].completed[j];
      const auto& b = shadow[i].completed[j];
      const auto& au = a.result.update;
      const auto& bu = b.result.update;
      outcomes_match = outcomes_match && a.event.id == b.event.id &&
          a.event.stamp_ns == b.event.stamp_ns && a.source == b.source;
      if (enforce_equivalence)
        outcomes_match = outcomes_match && a.fused == b.fused &&
            a.result.accepted == b.result.accepted && a.result.reason == b.result.reason &&
            au.accepted == bu.accepted && au.reason == bu.reason &&
            au.observation_dimension == bu.observation_dimension;
      auto vec = [](const Eigen::VectorXd& value) {
        std::ostringstream out; out << std::setprecision(17);
        for (Eigen::Index k = 0; k < value.size(); ++k) { if (k) out << ';'; out << value[k]; }
        return out.str();
      };
      auto mat = [](const Eigen::MatrixXd& value) {
        std::ostringstream out; out << std::setprecision(17);
        for (Eigen::Index r = 0; r < value.rows(); ++r)
          for (Eigen::Index c = 0; c < value.cols(); ++c) {
            if (r || c) out << ';';
            out << value(r, c);
        }
        return out.str();
      };
      auto state = [](const Estimate* estimate) {
        if (!estimate) return std::string{};
        const Eigen::Quaterniond q(estimate->x.R);
        const std::array<double, 16> values{
            estimate->x.p.x(), estimate->x.p.y(), estimate->x.p.z(),
            estimate->x.v.x(), estimate->x.v.y(), estimate->x.v.z(),
            q.x(), q.y(), q.z(), q.w(), estimate->x.bg.x(), estimate->x.bg.y(),
            estimate->x.bg.z(), estimate->x.ba.x(), estimate->x.ba.y(), estimate->x.ba.z()};
        std::ostringstream out; out << std::setprecision(17);
        for (size_t k = 0; k < values.size(); ++k) { if (k) out << ';'; out << values[k]; }
        return out.str();
      };
      auto frontier_before = [](const StateEstimator::CompletedEvent& event) {
        if (!event.has_trace_before) return std::string{};
        const std::array<double, 10> values{
            event.p_before.x(), event.p_before.y(), event.p_before.z(),
            event.v_before.x(), event.v_before.y(), event.v_before.z(),
            event.q_before.x(), event.q_before.y(), event.q_before.z(), event.q_before.w()};
        std::ostringstream out; out << std::setprecision(17);
        for (size_t k = 0; k < values.size(); ++k) { if (k) out << ';'; out << values[k]; }
        return out.str();
      };
      const auto& ao = a.header_update;
      const auto& bo = b.header_update;
      const Eigen::MatrixXd empty;
      const Eigen::MatrixXd& ah = ao ? ao->observation.H : empty;
      const Eigen::MatrixXd& bh = bo ? bo->observation.H : empty;
      const Eigen::MatrixXd& ar = ao ? ao->observation.R : empty;
      const Eigen::MatrixXd& br = bo ? bo->observation.R : empty;
      Eigen::MatrixXd ap = empty, bp = empty;
      if (ao) ap = ao->before.P;
      if (bo) bp = bo->before.P;
      if (enforce_equivalence) outcomes_match = outcomes_match &&
          au.innovation.size() == bu.innovation.size() &&
          au.kalman_gain.rows() == bu.kalman_gain.rows() &&
          au.kalman_gain.cols() == bu.kalman_gain.cols() &&
          au.measurement_covariance.rows() == bu.measurement_covariance.rows() &&
          au.measurement_covariance.cols() == bu.measurement_covariance.cols() &&
          (au.innovation.size() == 0 || (au.innovation - bu.innovation).norm() <= 1e-12) &&
          (au.kalman_gain.size() == 0 ||
              (au.kalman_gain - bu.kalman_gain).cwiseAbs().maxCoeff() <= 1e-12) &&
          (au.measurement_covariance.size() == 0 ||
              (au.measurement_covariance - bu.measurement_covariance).cwiseAbs().maxCoeff() <= 1e-12) &&
          (au.innovation_covariance.size() == 0 ||
              (au.innovation_covariance - bu.innovation_covariance).cwiseAbs().maxCoeff() <= 1e-12) &&
          (!ao || !bo || (ao->observation.H - bo->observation.H).cwiseAbs().maxCoeff() <= 1e-12) &&
          (!ao || !bo || (ao->observation.R - bo->observation.R).cwiseAbs().maxCoeff() <= 1e-12) &&
          (!ao || !bo || (ao->before.P - bo->before.P).cwiseAbs().maxCoeff() <= 1e-12);
      const bool trace_event_in_window =
          (shadow_event_trace_start_ns_ == 0 ||
           a.event.stamp_ns >= shadow_event_trace_start_ns_) &&
          (shadow_event_trace_end_ns_ == 0 ||
           a.event.stamp_ns <= shadow_event_trace_end_ns_);
      if (trace_event_in_window) shadow_event_file_ << std::setprecision(17) << a.source << ',' << a.event.id << ','
          << a.event.stamp_ns << ',' << (au.accepted ? 1 : 0) << ',' << (bu.accepted ? 1 : 0)
          << ',' << au.reason << ',' << bu.reason << ',' << au.nis << ',' << bu.nis
          << ',' << vec(au.innovation) << ',' << vec(bu.innovation) << ','
          << mat(ah) << ',' << mat(bh) << ',' << mat(ar) << ',' << mat(br) << ','
          << mat(au.innovation_covariance) << ',' << mat(bu.innovation_covariance) << ','
          << mat(au.raw_kalman_gain.size() ? au.raw_kalman_gain : au.kalman_gain) << ','
          << mat(au.kalman_gain) << ','
          << mat(bu.raw_kalman_gain.size() ? bu.raw_kalman_gain : bu.kalman_gain) << ','
          << mat(bu.kalman_gain) << ',' << (ao ? ao->held_imu_stamp_ns : 0) << ','
          << (bo ? bo->held_imu_stamp_ns : 0) << ',' << mat(ap) << ','
          << mat(bp) << ',' << mat(ao ? Eigen::MatrixXd(ao->after.P) : empty) << ','
          << mat(bo ? Eigen::MatrixXd(bo->after.P) : empty) << ','
          << state(ao ? &ao->before : nullptr) << ',' << state(bo ? &bo->before : nullptr) << ','
          << state(ao ? &ao->after : nullptr) << ',' << state(bo ? &bo->after : nullptr) << ','
          << a.frontier_before_ns << ',' << b.frontier_before_ns << ','
          << a.current.x.stamp_ns << ',' << b.current.x.stamp_ns << ','
          << frontier_before(a) << ',' << frontier_before(b) << ','
          << state(&a.current) << ',' << state(&b.current) << '\n';
    }
    compareShadowState(source, 0, primary[i].accepted, primary[i].deferred_reason);
  }
  if (!outcomes_match) {
    ++shadow_event_mismatch_count_;
    ++shadow_mismatch_count_;
    if (shadow_first_mismatch_.empty()) shadow_first_mismatch_ = source + ":event outcome mismatch";
  }
  if (primary.empty() || shadow.empty()) compareShadowState(source);
}

/** @brief Timestamp and enqueue an IMU message without waiting for filter processing. */
void EskfNode::enqueueImu(const ImuSample& sample, bool is_bosch)
{
  enqueueInput([this, sample, is_bosch] { onImu(sample, is_bosch); }, true,
               nullptr);
}

/** @brief Keep ROS reception short; the compute timer is the sole sensor-event writer. */
void EskfNode::enqueueInput(std::function<void()> process, bool is_imu, const char* source)
{
  const auto received = std::chrono::steady_clock::now();
  if (source != nullptr) estimator_->recordReceived(source, received);
  if (source != nullptr && shadow_estimator_) shadow_estimator_->recordReceived(source, received);
  const uint64_t epoch = input_epoch_.load(std::memory_order_acquire);
  {
    std::lock_guard<std::mutex> lock(imu_queue_mutex_);
    if (is_imu && last_imu_receive_entry_) {
      max_imu_receive_gap_ms_window_ = std::max(
          max_imu_receive_gap_ms_window_,
          std::chrono::duration<double, std::milli>(received - *last_imu_receive_entry_).count());
    }
    if (is_imu) {
      last_imu_receive_entry_ = received;
      ++imu_receive_count_window_;
    }
    if (imu_queue_.size() >= kMaxQueuedInputs) {
      ++input_queue_dropped_window_;
      if (is_imu) {
        ++imu_queue_dropped_window_;
      }
      return;
    }
    imu_queue_.push_back({std::move(process), is_imu, received, epoch});
    max_imu_queue_depth_window_ = std::max(max_imu_queue_depth_window_, imu_queue_.size());
  }
}

/** @brief Process bounded input batches in one mutually exclusive callback group. */
void EskfNode::processQueuedInputs()
{
  const auto started = std::chrono::steady_clock::now();
  for (size_t processed = 0; processed < kMaxInputsPerTick; ++processed) {
    QueuedInput queued;
    {
      std::lock_guard<std::mutex> lock(imu_queue_mutex_);
      if (imu_queue_.empty()) {
        return;
      }
      queued = std::move(imu_queue_.front());
      imu_queue_.pop_front();
      const double queue_wait_ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - queued.received).count();
      max_input_queue_wait_ms_window_ = std::max(max_input_queue_wait_ms_window_, queue_wait_ms);
      if (queued.is_imu) {
        max_imu_queue_wait_ms_window_ = std::max(
            max_imu_queue_wait_ms_window_, queue_wait_ms);
      }
    }
    if (queued.epoch != input_epoch_.load(std::memory_order_acquire)) {
      continue;
    }
    try {
      queued.process();
    } catch (const std::exception& error) {
      RCLCPP_ERROR(get_logger(), "Compute callback rejected input: %s", error.what());
    }
    if (std::chrono::steady_clock::now() - started >= kComputeTickBudget) {
      return;
    }
  }
}

/**
 * @brief Select one source sample, propagate it, retry pending events and publish motion.
 * @param s Converted body-frame IMU sample with original source Header stamp.
 * @param bosch True for primary Bosch; false for backup VectorNav.
 */
void EskfNode::onImu(const ImuSample& sample, bool bosch)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto selection = estimator_->selectImuSource(sample, bosch);
  ImuSelection shadow_selection;
  if (shadow_estimator_) {
    shadow_selection = shadow_estimator_->selectImuSource(sample, bosch);
    bool same_selection = selection.source == shadow_selection.source &&
        selection.switched == shadow_selection.switched &&
        selection.reason == shadow_selection.reason &&
        selection.samples.size() == shadow_selection.samples.size();
    const size_t sample_count = std::min(selection.samples.size(), shadow_selection.samples.size());
    for (size_t i = 0; i < sample_count; ++i)
      same_selection = same_selection &&
          selection.samples[i].stamp_ns == shadow_selection.samples[i].stamp_ns &&
          (selection.samples[i].omega - shadow_selection.samples[i].omega).norm() == 0.0 &&
          (selection.samples[i].force - shadow_selection.samples[i].force).norm() == 0.0;
    if (!same_selection) {
      ++shadow_mismatch_count_;
      if (shadow_first_mismatch_.empty()) shadow_first_mismatch_ = "IMU_SOURCE_SELECTION_MISMATCH";
    }
  }
  if (selection.switched) {
    RCLCPP_WARN(get_logger(),
        "IMU source changed to %s at Header %.9f (%s, calibrated pairs=%d)",
        selection.source == ImuSource::BOSCH ? "Bosch" : "VectorNav",
        selection.samples.front().stamp_ns * 1e-9,
        selection.reason.c_str(), estimator_->imuCalibrationPairs());
  }
  for (size_t selected_index = 0; selected_index < selection.samples.size(); ++selected_index) {
    const auto& selected = selection.samples[selected_index];
    const auto event_steady = std::chrono::steady_clock::now();
    const auto step = estimator_->processSelectedImu(selected, event_steady);
    StateEstimator::ImuStep shadow_step;
    if (shadow_estimator_ && selected_index < shadow_selection.samples.size()) {
      shadow_step = shadow_estimator_->processSelectedImu(
          shadow_selection.samples[selected_index], event_steady);
      compareShadowSubmissions("IMU", step.submissions, shadow_step.submissions);
      if (step.processed != shadow_step.processed ||
          step.initialized_now != shadow_step.initialized_now) {
        ++shadow_mismatch_count_;
        if (shadow_first_mismatch_.empty()) shadow_first_mismatch_ = "IMU_STEP_MISMATCH";
      }
      compareShadowState("IMU", selected.stamp_ns, step.processed,
                         step.processed ? "COMMITTED" : "NOT_COMMITTED");
    }
    if (step.initialized_now) logInitializationReport();
    for (const auto& report : step.submissions) consumeSubmission(report);
    if (!step.processed) continue;
    if (!step.submissions.empty() && step.submissions.front().accepted) {
      const auto primary_retry = estimator_->retryDeferredAfterImu();
      if (shadow_estimator_) {
        const auto shadow_retry = shadow_estimator_->retryDeferredAfterImu();
        compareShadowSubmissions("IMU_RETRY", {primary_retry}, {shadow_retry});
      }
      consumeSubmission(primary_retry);
    }
    if (posterior_perturb_enabled_ && !posterior_perturb_done_ &&
        first_lidar_header_ns_ > 0 &&
        selected.stamp_ns - first_lidar_header_ns_ >=
            static_cast<int64_t>(posterior_perturb_at_s_ * 1e9)) {
      std::string reason;
      const Estimate before = estimator_->current();
      if (estimator_->researchPerturbCurrent(
              posterior_perturb_dp_, posterior_perturb_dtheta_, reason)) {
        if (shadow_estimator_) {
          std::string shadow_reason;
          if (!shadow_estimator_->researchPerturbCurrent(
                  posterior_perturb_dp_, posterior_perturb_dtheta_, shadow_reason)) {
            ++shadow_mismatch_count_;
            if (shadow_first_mismatch_.empty()) shadow_first_mismatch_ =
                "RESEARCH_PERTURB_FAILED:" + shadow_reason;
          }
        }
        posterior_perturb_done_ = true;
        const Estimate after = estimator_->current();
        RCLCPP_WARN(get_logger(),
            "RESEARCH_POSTERIOR_PERTURB header_ns=%ld dp=[%.9g %.9g %.9g] "
            "dtheta_rad=[%.9g %.9g %.9g] Pdiag_p=[%.9g %.9g %.9g]",
            static_cast<long>(after.x.stamp_ns), posterior_perturb_dp_.x(),
            posterior_perturb_dp_.y(), posterior_perturb_dp_.z(),
            posterior_perturb_dtheta_.x(), posterior_perturb_dtheta_.y(),
            posterior_perturb_dtheta_.z(), before.P(0, 0), before.P(1, 1),
            before.P(2, 2));
      } else {
        RCLCPP_ERROR(get_logger(), "RESEARCH_POSTERIOR_PERTURB_FAILED reason=%s",
                     reason.c_str());
        posterior_perturb_done_ = true;
      }
    }
    const auto primary_drain = estimator_->drainVelocity(selected.stamp_ns);
    if (shadow_estimator_) {
      const auto shadow_drain = shadow_estimator_->drainVelocity(selected.stamp_ns);
      compareShadowSubmissions("VELOCITY_DRAIN", primary_drain.reports, shadow_drain.reports);
    }
    publishVelocityReports(primary_drain);
    const auto motion = estimator_->rawMotion(selected.stamp_ns);
    if (motion.velocity_valid) {
      output_->publishRawMotion(step.selected, &motion.velocity, motion.variance);
    } else {
      output_->publishRawMotion(step.selected, nullptr, 0.0);
    }
    if (estimator_->initialized()) {
      const auto current = estimator_->current();
      constexpr int64_t period_ns = 10000000LL;
      if (current.x.stamp_ns == selected.stamp_ns &&
          (last_seed_output_ns_ == 0 ||
           current.x.stamp_ns / period_ns > last_seed_output_ns_ / period_ns)) {
        // Internal state is available to the NDT seed consumer independently of
        // the formal-publication gate.
        output_->publishSeed(current, step.selected);
        if (seed_trace_file_) {
          const auto wall_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
          const Eigen::Quaterniond q(current.x.R);
          seed_trace_file_ << std::setprecision(17) << ++seed_trace_sequence_ << ','
            << wall_ns << ',' << now().nanoseconds() << ',' << current.x.stamp_ns << ','
            << step.selected.stamp_ns << ',' << current.x.p.x() << ',' << current.x.p.y()
            << ',' << current.x.p.z() << ',' << q.x() << ',' << q.y() << ',' << q.z()
            << ',' << q.w();
          for (int i = 0; i < 15; ++i)
            for (int j = 0; j < 15; ++j) seed_trace_file_ << ',' << current.P(i, j);
          seed_trace_file_ << '\n';
        }
        last_seed_output_ns_ = current.x.stamp_ns;
      }
      if (formal_100hz_ &&
          (last_formal_output_ns_ == 0 ||
           current.x.stamp_ns / period_ns > last_formal_output_ns_ / period_ns)) {
        output_->publishEstimate(current, selected);
        last_formal_output_ns_ = current.x.stamp_ns;
      }
    }
    publishScheduledCandidate(step.selected, selection.switched);
  }
  if (activation_requested_) tryActivate();
}

/** Generate candidate slots from committed IMU Header time; no wall-clock prediction. */
void EskfNode::publishScheduledCandidate(const ImuSample& imu, bool source_switched)
{
  if (output_mode_ == 'A' || !estimator_->initialized()) return;
  constexpr int64_t period_ns = 10000000LL;
  Estimate posterior;
  const auto current = estimator_->current();
  const int64_t pose_epoch_ns = estimator_->lastRelocalizedPose();
  const bool pose_epoch_reset = pose_epoch_ns > 0 &&
      pose_epoch_ns != last_candidate_pose_epoch_ns_;
  last_candidate_pose_epoch_ns_ = pose_epoch_ns;
  const bool input_epoch_reset = last_candidate_imu_ns_ > 0 &&
      (imu.stamp_ns <= last_candidate_imu_ns_ ||
       imu.stamp_ns - last_candidate_imu_ns_ > 50000000LL);
  last_candidate_imu_ns_ = imu.stamp_ns;
  if (output_predictor_) {
    if (current.x.stamp_ns == imu.stamp_ns) {
      posterior = current;
    } else if (!estimator_->outputAt(imu.stamp_ns, posterior)) {
      output_predictor_->reset(Estimate{}, ImuSample{});
      next_output_ns_ = 0;
      return;
    }
    if (source_switched || input_epoch_reset || pose_epoch_reset || !output_predictor_->ready()) {
      output_predictor_->reset(posterior, imu);
      next_output_ns_ = 0;
    } else {
      output_predictor_->advance(imu, posterior);
    }
    if (!output_predictor_->ready()) return;
  } else if (source_switched || input_epoch_reset || pose_epoch_reset) {
    next_output_ns_ = 0;
  }
  if (output_mode_ == 'X' || output_mode_ == 'Y' || output_mode_ == 'Z') {
    if (current.x.stamp_ns == imu.stamp_ns) {
      posterior = current;
    } else if (
        !estimator_->outputAt(imu.stamp_ns, posterior)) {
      for (auto& predictor : comparison_predictors_)
        if (predictor) predictor->reset(Estimate{}, ImuSample{});
      if (joint_comparison_predictor_)
        joint_comparison_predictor_->reset(Estimate{}, ImuSample{});
      comparison_next_ns_.fill(0);
      return;
    }
    if (source_switched || input_epoch_reset || pose_epoch_reset) {
      for (auto& predictor : comparison_predictors_)
        if (predictor) predictor->reset(posterior, imu);
      if (joint_comparison_predictor_)
        joint_comparison_predictor_->reset(posterior, imu);
      comparison_next_ns_.fill(0);
    } else {
      for (auto& predictor : comparison_predictors_)
        if (predictor) predictor->advance(imu, posterior);
      if (joint_comparison_predictor_)
        joint_comparison_predictor_->advance(imu, posterior);
    }
    if (trackingState(imu.stamp_ns) == TrackingState::LOST) {
      for (auto& predictor : comparison_predictors_)
        if (predictor) predictor->reset(posterior, imu);
      if (joint_comparison_predictor_)
        joint_comparison_predictor_->reset(posterior, imu);
      comparison_next_ns_.fill(0);
      return;
    }
    publishComparisonCandidates(imu, source_switched || input_epoch_reset || pose_epoch_reset);
    return;
  }
  if (trackingState(imu.stamp_ns) == TrackingState::LOST) {
    if (output_predictor_) output_predictor_->reset(posterior, imu);
    next_output_ns_ = 0;
    return;
  }
  if (next_output_ns_ == 0)
    next_output_ns_ = ((imu.stamp_ns + period_ns - 1) / period_ns) * period_ns;
  // One old slot may have become unreachable after a source gap or replay reset.
  if (imu.stamp_ns - next_output_ns_ > 50000000LL)
    next_output_ns_ = ((imu.stamp_ns + period_ns - 1) / period_ns) * period_ns;
  // Hold one output period so events with the same Header can reach the
  // compute queue before this slot is published. Late replay never republishes.
  while (next_output_ns_ <= imu.stamp_ns - period_ns) {
    Estimate candidate;
    ImuSample held;
    if (output_mode_ == 'B') {
      if (!estimator_->outputAt(next_output_ns_, candidate, &held)) break;
    } else if (!output_predictor_->at(next_output_ns_, candidate, held)) {
      break;
    }
    output_->publishCandidate(candidate, held, output_mode_ == 'B');
    const auto error = output_predictor_ ? output_predictor_->error() :
        OutputPredictor::TrackingError{};
    RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 1000,
        "ESKF output mode=%c stamp_ns=%ld frontier_ns=%ld err_p_m=%.4f "
        "err_v_mps=%.4f err_R_rad=%.4f correction_p_m=%.4f correction_R_rad=%.4f",
        output_mode_, static_cast<long>(next_output_ns_),
        static_cast<long>(current.x.stamp_ns), error.position_m,
        error.velocity_m_s, error.attitude_rad,
        error.correction_position_m, error.correction_attitude_rad);
    next_output_ns_ += period_ns;
  }
}

void EskfNode::publishComparisonCandidates(const ImuSample& imu, bool reset_epoch)
{
  constexpr int64_t period_ns = 10000000LL;
  constexpr int64_t delayed_ns = 10000000LL;
  const std::array<size_t, 3> ab4_streams{0, 2, 4};
  const std::array<size_t, 4> abcd_streams{0, 2, 4, 10};
  if (reset_epoch) comparison_next_ns_.fill(0);
  const int64_t first_slot = ((imu.stamp_ns + period_ns - 1) / period_ns) * period_ns;
  if (output_mode_ == 'Y' || output_mode_ == 'Z') {
    for (const auto stream : ab4_streams)
      if (comparison_next_ns_[stream] == 0) comparison_next_ns_[stream] = first_slot;
    if (output_mode_ == 'Z' && comparison_next_ns_[10] == 0)
      comparison_next_ns_[10] = first_slot;
  } else {
    for (auto& next : comparison_next_ns_)
      if (next == 0) next = first_slot;
  }
  const auto publish_stream = [this, &imu, period_ns, delayed_ns](size_t stream) {
    const bool is_c = stream >= 2;
    const bool delayed = (stream % 2) == 1;
    const int64_t delay_ns = delayed ? delayed_ns : 0;
    auto& next = comparison_next_ns_[stream];
    while (next <= imu.stamp_ns - delay_ns) {
      Estimate candidate;
      ImuSample held;
      if (stream == 10) {
        if (!joint_comparison_predictor_ ||
            !joint_comparison_predictor_->at(next, candidate, held)) break;
      } else if (!is_c) {
        if (!estimator_->outputAt(next, candidate, &held)) break;
      } else if (delayed) {
        Estimate final_posterior;
        if (!estimator_->outputAt(next, final_posterior, &held) ||
            !comparison_predictors_[(stream - 2) / 2]->correctedAt(
                next, final_posterior, candidate, held)) break;
      } else if (!comparison_predictors_[(stream - 2) / 2]->at(next, candidate, held)) {
        break;
      }
      output_->publishComparisonCandidate(stream, candidate, held, !is_c);
      next += period_ns;
    }
  };
  if (output_mode_ == 'Y') {
    for (const auto stream : ab4_streams) publish_stream(stream);
  } else if (output_mode_ == 'Z') {
    for (const auto stream : abcd_streams) publish_stream(stream);
  } else {
    for (size_t stream = 0; stream < comparison_next_ns_.size(); ++stream)
      publish_stream(stream);
  }
}

/**
 * @brief Accept the first valid map/base pose or a stopped global_init retry.
 * @param m Successful global_init output; its unchanged Header is used for freshness/provenance.
 */
void EskfNode::onInitialPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr m)
{
  if (m->header.frame_id != "map") {
    RCLCPP_WARN(get_logger(), "INITIAL_POSE_IGNORED reason=FRAME_ID_NOT_MAP frame=%s",
                m->header.frame_id.c_str());
    return;
  }
  try {
    // global_init and the ESKF share map/base_link pose semantics. Reject all
    // other frames instead of silently applying an unverified transform.
    const auto& q = m->pose.pose.orientation;
    auto Q = checkedQuaternion(q.x, q.y, q.z, q.w);
    const int64_t pose_stamp_ns = stampNs(m->header.stamp);
    const int64_t now_ns = now().nanoseconds();
    // A zero Header is the explicit manual "current pose" form: it is anchored
    // at the newest selected IMU, never at a historical timestamp.
    const bool manual_current = pose_stamp_ns == 0;
    if (!std::isfinite(m->pose.pose.position.x) || !std::isfinite(m->pose.pose.position.y) ||
        !std::isfinite(m->pose.pose.position.z) ||
        (!manual_current &&
         (pose_stamp_ns > now_ns || now_ns - pose_stamp_ns > kGlobalInitPoseFreshnessNs))) {
      RCLCPP_WARN(get_logger(), "INITIAL_POSE_IGNORED reason=INVALID_POSITION_OR_STAMP");
      return;
    }
    std::lock_guard<std::mutex> l(mutex_);
    // global_init publishes only a successful result, with Header=publication
    // time. Its transient-local sample initializes startup; a later, newer
    // success is the existing operator retry path while stationary.
    if (manual_current && estimator_->initialized()) {
      RCLCPP_WARN(get_logger(),
                  "INITIAL_POSE_IGNORED reason=ALREADY_INITIALIZED_USE_RELOCALIZE");
      return;
    }
    if (!manual_current && pose_stamp_ns <= estimator_->lastRelocalizedPose()) {
      RCLCPP_WARN(get_logger(),
                  "INITIAL_POSE_IGNORED reason=RESULT_NOT_NEW pose_header_ns=%ld last_header_ns=%ld",
                  static_cast<long>(pose_stamp_ns),
                  static_cast<long>(estimator_->lastRelocalizedPose()));
      return;
    }
    if (estimator_->initialized()) {
      std::string reason;
      if (!resetToPose(*m, true, reason)) {
        RCLCPP_WARN(get_logger(), "GLOBAL_INIT_RETRY_REJECTED reason=%s pose_header_ns=%ld",
                    reason.c_str(), static_cast<long>(pose_stamp_ns));
        return;
      }
      RCLCPP_WARN(get_logger(), "GLOBAL_INIT_RETRY_ACCEPTED pose_header_ns=%ld",
                  static_cast<long>(pose_stamp_ns));
      return;
    }
    estimator_->acceptInitialPose(
        Eigen::Vector3d(m->pose.pose.position.x, m->pose.pose.position.y, m->pose.pose.position.z),
        Q.toRotationMatrix(),
        stampNs(m->header.stamp));
    if (shadow_estimator_) {
      const bool accepted = shadow_estimator_->acceptInitialPose(
          Eigen::Vector3d(m->pose.pose.position.x, m->pose.pose.position.y, m->pose.pose.position.z),
          Q.toRotationMatrix(), stampNs(m->header.stamp));
      compareShadowState("INITIAL_POSE", static_cast<uint64_t>(pose_stamp_ns), accepted,
                         accepted ? "ACCEPT" : "REJECT");
    }
    RCLCPP_INFO(get_logger(),
                "INITIAL_POSE_ACCEPTED stamp_ns=%ld frame=%s position=[%.3f %.3f %.3f]",
                static_cast<long>(pose_stamp_ns),
                m->header.frame_id.c_str(),
                m->pose.pose.position.x,
                m->pose.pose.position.y,
                m->pose.pose.position.z);
    tryInitialize();
  } catch (const std::invalid_argument&) {
  }
}

/** @brief Convert and enqueue a map/base LiDAR pose using its scan Header time. */
void EskfNode::onLidar(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr m,
                       const msg::LidarMatch* match)
{
  if (!estimator_->modes().use_lidar_pose) {
    return;
  }
  std::lock_guard<std::mutex> l(mutex_);
  if (first_lidar_header_ns_ == 0)
    first_lidar_header_ns_ = stampNs(m->header.stamp);
  const uint64_t input_id = estimator_->nextEventId();
  const auto reserve_shadow_id = [&]() {
    if (!shadow_estimator_) return;
    const auto shadow_id = shadow_estimator_->nextEventId();
    if (shadow_id != input_id) {
      ++shadow_mismatch_count_;
      if (shadow_first_mismatch_.empty()) shadow_first_mismatch_ = "LIDAR_EVENT_ID_RESERVATION";
    }
  };
  const auto rejected_diagnostic=[&](const std::string& rejection) {
    if (!lidar_observation_pub_) return;
    diagnostic_msgs::msg::DiagnosticArray array; array.header=m->header;
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name="eskf_localizer/lidar_observation"; status.level=1; status.message=rejection;
    status.hardware_id=match ? match->backend : "unknown";
    const auto put=[&](const std::string& key,const std::string& value) {
      diagnostic_msgs::msg::KeyValue kv; kv.key=key; kv.value=value; status.values.push_back(kv);
    };
    put("observation_id",std::to_string(match ? match->observation_id :
        static_cast<uint64_t>(stampNs(m->header.stamp))));
    put("event_id",std::to_string(input_id)); put("quality","INVALID");
    put("quality_reason",rejection); put("dimension","0");
    put("header_ns",std::to_string(stampNs(m->header.stamp)));
    put("matcher_valid",match ? (match->matcher_valid ? "true":"false") : "missing");
    put("converged",match ? (match->converged ? "true":"false") : "missing");
    put("fitness",match && match->fitness_available ? std::to_string(match->fitness) : "missing");
    put("match_score",match && match->score_available ? std::to_string(match->score) : "missing");
    std::ostringstream raw; raw<<std::setprecision(17);
    for(double v:m->pose.covariance) raw<<v<<' ';
    put("input_covariance",raw.str());
    put("update_R","unavailable_no_linearization"); put("reference_R","unavailable_no_linearization");
    put("raw_innovation","unavailable_no_historical_prior"); put("nis","unavailable");
    array.status.push_back(std::move(status)); lidar_observation_pub_->publish(array);
  };
  if (!estimator_->initialized()) {
    estimator_->record("LIDAR", false, stampNs(m->header.stamp), "INITIALIZATION_NOT_READY");
    if (shadow_estimator_) {
      reserve_shadow_id();
      shadow_estimator_->record("LIDAR", false, stampNs(m->header.stamp),
                                "INITIALIZATION_NOT_READY");
    }
    RCLCPP_DEBUG(get_logger(),
                 "LIDAR_TRACE event_id=%lu stamp_ns=%ld stage=INITIALIZATION reason=NOT_READY",
                static_cast<unsigned long>(input_id),
                static_cast<long>(stampNs(m->header.stamp)));
    rejected_diagnostic("INITIALIZATION_NOT_READY");
    logLidarEvent(false, "INITIALIZATION_NOT_READY");
    return;
  }
  LidarPoseMeasurement z;
  std::string reason;
  if (!(match ? lidar_adapter_.convert(*match,z,reason,lidar_preserve_invalid_) : lidar_adapter_.convert(*m,z,reason))) {
    estimator_->record("LIDAR", false, stampNs(m->header.stamp), reason);
    if (shadow_estimator_) {
      reserve_shadow_id();
      shadow_estimator_->record("LIDAR", false, stampNs(m->header.stamp), reason);
    }
    RCLCPP_DEBUG(get_logger(),
                 "LIDAR_TRACE event_id=%lu stamp_ns=%ld stage=ADAPTER accepted=0 reason=%s "
                "frame=%s covariance=[%.6g %.6g %.6g %.6g %.6g %.6g]",
                static_cast<unsigned long>(input_id),
                static_cast<long>(stampNs(m->header.stamp)),
                reason.c_str(),
                m->header.frame_id.c_str(),
                m->pose.covariance[0],
                m->pose.covariance[7],
                m->pose.covariance[14],
                m->pose.covariance[21],
                m->pose.covariance[28],
                m->pose.covariance[35]);
    rejected_diagnostic(reason);
    logLidarEvent(false, reason);
    return;
  }
  RCLCPP_DEBUG(get_logger(),
               "LIDAR_TRACE event_id=%lu stamp_ns=%ld stage=ADAPTER accepted=1 frame=%s "
              "covariance=[%.6g %.6g %.6g %.6g %.6g %.6g] pose=[%.3f %.3f %.3f]",
              static_cast<unsigned long>(input_id),
              static_cast<long>(z.stamp_ns),
              m->header.frame_id.c_str(),
              m->pose.covariance[0],
              m->pose.covariance[7],
              m->pose.covariance[14],
              m->pose.covariance[21],
              m->pose.covariance[28],
              m->pose.covariance[35],
              z.p_base.x(),
              z.p_base.y(),
              z.p_base.z());
  z.observation_id = match ? match->observation_id : static_cast<uint64_t>(z.stamp_ns);
  if (static_lidar_ablation_ != "off" && z.stamp_ns >= static_lidar_start_ns_ &&
      z.stamp_ns < static_lidar_end_ns_) {
    if (static_lidar_ablation_ == "attitude_only") {
      Eigen::Matrix<double, 3, 6> attitude = Eigen::Matrix<double, 3, 6>::Zero();
      attitude.rightCols<3>().setIdentity();
      z.reliable_projection = attitude;
    } else if (static_lidar_ablation_ == "xyz_yaw") {
      Eigen::Matrix<double,4,6> xyz_yaw=Eigen::Matrix<double,4,6>::Zero();
      xyz_yaw(0,0)=1.; xyz_yaw(1,1)=1.; xyz_yaw(2,2)=1.; xyz_yaw(3,5)=1.;
      z.horizontal_yaw_only=true; z.reliable_projection=xyz_yaw;
    } else {
      // Keep the physical event and diagnostic, but forbid a measurement correction.
      z.matcher_valid = false;
    }
  }
  const bool in_pose_pair_window = !research_map_pose_pairs_.empty() &&
      z.stamp_ns >= research_map_pose_start_ns_ && z.stamp_ns <= research_map_pose_end_ns_;
  if (in_pose_pair_window) {
    const auto pair = research_map_pose_pairs_.find(z.observation_id);
    if (pair == research_map_pose_pairs_.end()) {
      // Preserve out-of-manifest original observations identically on both
      // branches. These are not silently discarded and do not receive a
      // Map-B pose because no qualified paired re-registration exists.
      ++research_map_pose_passthrough_;
      if (map_pose_pair_passthrough_file_)
        map_pose_pair_passthrough_file_ << z.observation_id << ',' << z.stamp_ns << ",KEEP_ORIGINAL_BOTH\n";
      const SensorEvent event{z.stamp_ns, input_id, z};
      addEvent(event, "LIDAR", event);
      return;
    }
    if (pair->second.map_a.header_ns != z.stamp_ns || pair->second.map_b.header_ns != z.stamp_ns) {
      ++research_map_pose_missing_;
      RCLCPP_ERROR(get_logger(),
          "FA11_MAP_PAIR_HEADER_MISMATCH observation_id=%lu header_ns=%ld; rejecting both arm poses",
          static_cast<unsigned long>(z.observation_id), static_cast<long>(z.stamp_ns));
      z.matcher_valid = false;
      auto shadow_z = z;
      shadow_z.matcher_valid = false;
      const SensorEvent event{z.stamp_ns, input_id, z};
      const SensorEvent shadow_event{z.stamp_ns, input_id, shadow_z};
      addEvent(event, "LIDAR", shadow_event);
      return;
    }
    const auto& map_a = pair->second.map_a;
    const auto& map_b = pair->second.map_b;
    z.p_base = map_a.p;
    z.R_base = map_a.q.toRotationMatrix();
    auto shadow_z = z;
    shadow_z.p_base = map_b.p;
    shadow_z.R_base = map_b.q.toRotationMatrix();
    ++research_map_pose_applied_primary_;
    ++research_map_pose_applied_shadow_;
    const SensorEvent event{z.stamp_ns, input_id, z};
    const SensorEvent shadow_event{z.stamp_ns, input_id, shadow_z};
    addEvent(event, "LIDAR", shadow_event);
    return;
  }
  addEvent({z.stamp_ns, input_id, z}, "LIDAR");
}

/** @brief Convert raw VectorNav GNSS and enqueue only when mode and fix permit. */
void EskfNode::onGnss(const vectornav_msgs::msg::GpsGroup::SharedPtr m)
{
  auto z = gnss_adapter_.convert(*m);
  std::lock_guard<std::mutex> l(mutex_);
  const auto rejection = estimator_->gnssRejection(z, planner_traj_, planner_s_);
  if (!rejection.empty()) {
    estimator_->record("GNSS", false, z.stamp_ns, rejection);
    if (shadow_estimator_) shadow_estimator_->record("GNSS", false, z.stamp_ns, rejection);
    return;
  }
  addEvent({z.stamp_ns, estimator_->nextEventId(), z}, "GNSS");
}

/**
 * @brief Validate Kistler vx/vy and apply mutually exclusive longitudinal arbitration.
 * @note A low-speed Kistler sample may contribute lateral velocity while Wheel supplies vx.
 */
void EskfNode::onKistler(const eav25_bsu_msgs::msg::Kistler::SharedPtr m)
{
  if (!estimator_->modes().use_kistler) {
    return;
  }
  std::lock_guard<std::mutex> l(mutex_);
  if (m->header.frame_id != "kistler") {
    estimator_->record("KISTLER", false, stampNs(m->header.stamp), "FRAME_INVALID");
    if (shadow_estimator_) shadow_estimator_->record(
        "KISTLER", false, stampNs(m->header.stamp), "FRAME_INVALID");
    return;
  }
  const double wheel_speed = estimator_->wheelSpeedAt(stampNs(m->header.stamp));
  auto checked = velocity_adapter_.checkedOptical(*m, wheel_speed);
  auto z = checked.measurement;
  z.variance_x = kistler_axis_variance_m2s2_[0];
  z.variance_y = kistler_axis_variance_m2s2_[1];
  if (!z.status_good) {
    estimator_->record("KISTLER", false, z.stamp_ns, checked.reason);
    if (shadow_estimator_) shadow_estimator_->record("KISTLER", false, z.stamp_ns, checked.reason);
    return;
  }
  const auto primary = estimator_->processOptical(z);
  if (shadow_estimator_) {
    const auto shadow = shadow_estimator_->processOptical(z);
    compareShadowSubmissions("KISTLER", primary.reports, shadow.reports);
  }
  publishVelocityReports(primary);
  const auto primary_drain = estimator_->drainVelocity(z.stamp_ns);
  if (shadow_estimator_) {
    const auto shadow_drain = shadow_estimator_->drainVelocity(z.stamp_ns);
    compareShadowSubmissions("KISTLER_DRAIN", primary_drain.reports, shadow_drain.reports);
  }
  publishVelocityReports(primary_drain);
}

/** @brief Retain the scan Header from the latest successful global_init result. */
void EskfNode::onGlobalInitFinalPose(const geometry_msgs::msg::PoseStamped::SharedPtr message)
{
  if (message->header.frame_id != "map") {
    return;
  }
  const int64_t scan_stamp_ns = stampNs(message->header.stamp);
  if (scan_stamp_ns <= 0) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  estimator_->observeGlobalInitScan(scan_stamp_ns);
  if (shadow_estimator_) shadow_estimator_->observeGlobalInitScan(scan_stamp_ns);
}

/** @brief Convert EAV26 raw wheel rates and use them only as longitudinal fallback. */
void EskfNode::onWheel(const eav26_bsu_msgs::msg::WheelSpeed::SharedPtr m)
{
  if (use_legacy_wheel_twist_.load()) {
    return;
  }
  if (!estimator_->modes().use_wheel_fallback) {
    return;
  }
  std::lock_guard<std::mutex> l(mutex_);
  auto z = velocity_adapter_.wheel(*m, steering_rad_);
  if (!z.valid) {
    estimator_->record("WHEEL", false, z.stamp_ns, "MESSAGE_INVALID");
    if (shadow_estimator_) shadow_estimator_->record("WHEEL", false, z.stamp_ns, "MESSAGE_INVALID");
    return;
  }
  const auto primary = estimator_->processWheel(z, true);
  if (shadow_estimator_) {
    const auto shadow = shadow_estimator_->processWheel(z, true);
    compareShadowSubmissions("WHEEL", primary.reports, shadow.reports);
  }
  publishVelocityReports(primary);
  const auto primary_drain = estimator_->drainVelocity(z.stamp_ns);
  if (shadow_estimator_) {
    const auto shadow_drain = shadow_estimator_->drainVelocity(z.stamp_ns);
    compareShadowSubmissions("WHEEL_DRAIN", primary_drain.reports, shadow_drain.reports);
  }
  publishVelocityReports(primary_drain);
}

/**
 * @brief Consume the old EAV25 node's base_link longitudinal velocity without reconversion.
 * @note The Twist Header is the legacy node publication time; raw CAN identity is checked
 *       against the separately observed EAV25 timestamp before one fusion per source packet.
 */
void EskfNode::onLegacyWheelTwist(
    const geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr message)
{
  if (!use_legacy_wheel_twist_.load() ||
      !estimator_->modes().use_wheel_fallback) return;
  std::lock_guard<std::mutex> lock(mutex_);
  const auto measurement = velocity_adapter_.legacyTwist(*message);
  const auto callback_steady = std::chrono::steady_clock::now();
  const auto reports = estimator_->processLegacyWheel(
      measurement, message->header.frame_id == "base_link",
      callback_steady);
  StateEstimator::VelocityReports shadow_reports;
  if (shadow_estimator_) {
    shadow_reports = shadow_estimator_->processLegacyWheel(
        measurement, message->header.frame_id == "base_link",
        callback_steady);
    compareShadowSubmissions("LEGACY_WHEEL", reports.reports, shadow_reports.reports);
  }
  publishVelocityReports(reports);
  if (reports.should_drain) {
    const auto primary_drain = estimator_->drainVelocity(measurement.stamp_ns);
    if (shadow_estimator_) {
      const auto shadow_drain = shadow_estimator_->drainVelocity(measurement.stamp_ns);
      compareShadowSubmissions("LEGACY_WHEEL_DRAIN", primary_drain.reports,
                               shadow_drain.reports);
    }
    publishVelocityReports(primary_drain);
  }
}

/** Track EAV25 raw packet identity; conversion remains in the legacy node. */
void EskfNode::onLegacyWheelSource(
    const eav25_bsu_msgs::msg::Wheels_Speed_01::SharedPtr message)
{
  if (!use_legacy_wheel_twist_.load()) return;
  std::lock_guard<std::mutex> lock(mutex_);
  const auto callback_steady = std::chrono::steady_clock::now();
  estimator_->observeLegacyWheelRaw(message->timestamp.nanoseconds,
      message->wss_speed_fl_rad_s, callback_steady);
  if (shadow_estimator_) shadow_estimator_->observeLegacyWheelRaw(
      message->timestamp.nanoseconds, message->wss_speed_fl_rad_s, callback_steady);
}

/** Copy a consistent estimator view, then publish and log after releasing the filter lock. */
void EskfNode::publishStatus()
{
  DiagnosticsInput report;
  const auto stamp = now();
  const int64_t now_ns = stamp.nanoseconds();
  const auto steady_now = std::chrono::steady_clock::now();
  report.stamp = stamp;
  report.now_ns = now_ns;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    logInitializationReport();
    if (activation_requested_) tryActivate();
    const bool sim_paused = updateSimulationClockState(now_ns, steady_now);
    const auto active_elapsed = activeElapsedNs(now_ns, steady_now);
    report.health = estimator_->status(now_ns, steady_now, active_, active_elapsed,
                                       sim_paused, use_legacy_wheel_twist_.load(),
                                       planner_traj_, planner_s_, activation_requested_,
                                       activation_wait_reason_);
    if (state_trace_file_ && estimator_->initialized() &&
        (last_state_trace_ns_ == 0 || now_ns - last_state_trace_ns_ >= 100'000'000)) {
      const Estimate e = estimator_->current();
      if (e.x.stamp_ns > last_state_trace_header_ns_) {
        last_state_trace_ns_ = now_ns;
        last_state_trace_header_ns_ = e.x.stamp_ns;
        const Eigen::Quaterniond q(e.x.R);
        const auto steady_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            steady_now.time_since_epoch()).count();
        state_trace_file_ << e.x.stamp_ns << ',' << now_ns << ',' << steady_ns << ','
                          << estimator_->currentEventId()
                          << ',' << e.x.p.x() << ',' << e.x.p.y() << ',' << e.x.p.z()
                          << ',' << e.x.v.x() << ',' << e.x.v.y() << ',' << e.x.v.z()
                          << ',' << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w()
                          << ',' << e.x.bg.x() << ',' << e.x.bg.y() << ',' << e.x.bg.z()
                          << ',' << e.x.ba.x() << ',' << e.x.ba.y() << ',' << e.x.ba.z();
        for (int i = 0; i < 15; ++i)
          for (int j = 0; j < 15; ++j) state_trace_file_ << ',' << e.P(i, j);
        state_trace_file_ << '\n';
        state_trace_file_.flush();
      }
    }
    report.lidar_policy_phase=lidar_preserve_invalid_ ?
        LidarObservationManager::name(estimator_->lidarObservationPhaseAt(now_ns)) : "LEGACY";
    report.lidar_recovery_requested=estimator_->lidarObservationState().recovery_requested;
    report.summary_ready = last_diagnostics_summary_.time_since_epoch().count() == 0 ||
        steady_now - last_diagnostics_summary_ >= std::chrono::seconds(1);
    if (report.summary_ready) {
      last_diagnostics_summary_ = steady_now;
      report.lidar_fused = std::exchange(lidar_fused_window_, 0);
      report.lidar_rejected = std::exchange(lidar_rejected_window_, 0);
      report.lidar_deferred = std::exchange(lidar_deferred_window_, 0);
      report.lidar_reject_reasons.swap(lidar_reject_reasons_window_);
      report.lidar_covariance_stamp_ns = estimator_->fusion().lidar_stamp_ns;
      report.lidar_covariance = {estimator_->fusion().lidar_covariance.x(),
          estimator_->fusion().lidar_covariance.y(), estimator_->fusion().lidar_covariance.z()};
      report.lidar_nis = estimator_->fusion().lidar_nis;
      report.replay_max_ms = std::exchange(max_replay_elapsed_ms_window_, 0.0);
      std::lock_guard<std::mutex> queue_lock(imu_queue_mutex_);
      report.imu_received = std::exchange(imu_receive_count_window_, 0);
      report.imu_dropped = std::exchange(imu_queue_dropped_window_, 0);
      report.input_dropped = std::exchange(input_queue_dropped_window_, 0);
      report.queue_max_depth = std::exchange(max_imu_queue_depth_window_, imu_queue_.size());
      report.receive_gap_ms = std::exchange(max_imu_receive_gap_ms_window_, 0.0);
      report.queue_wait_ms = std::exchange(max_imu_queue_wait_ms_window_, 0.0);
      report.input_wait_ms = std::exchange(max_input_queue_wait_ms_window_, 0.0);
      if (!imu_queue_.empty()) {
        report.oldest_input_ms = std::chrono::duration<double, std::milli>(
            steady_now - imu_queue_.front().received).count();
      }
    }
  }
  diagnostics_->publish(report);
}
} // namespace eskf_localizer
