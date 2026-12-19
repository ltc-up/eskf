#include <stdexcept>
#include <cmath>
#include <cstdint>
#include <limits>
#include <iomanip>
#include <rcl_interfaces/msg/set_parameters_result.hpp>

#include "eskf_localizer/ros/eskf_node.hpp"

namespace eskf_localizer {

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
  declare_parameter("research.shadow_event_trace_start_ns", int64_t{0});
  declare_parameter("research.shadow_event_trace_end_ns", int64_t{0});
  declare_parameter("research.primary_velocity_mode", 0);
  declare_parameter("topics.wheel", std::string("/vehicle/eav26_bsu/wheels_speed"));
  declare_parameter("topics.legacy_wheel_twist", std::string("/localization/wheel_velocity"));
  declare_parameter("topics.legacy_wheel_source",
                    std::string("/flyeagle/a2rl/eav25_bsu/wheels_speed_01"));
  declare_parameter("topics.steering", std::string("/vehicle/eav26_bsu/psa_status"));
  declare_parameter("topics.gnss", std::string("/vectornav/raw/gps"));
  declare_parameter("lidar.mode", std::string("legacy_fixed"));
  declare_parameter("lidar.diagnostics", false);
  declare_parameter("lidar.position_variance_m2", std::vector<double>{.25, .25, .25});
  declare_parameter("lidar.attitude_stddev_deg", std::vector<double>{1., 1., 1.});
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
  declare_parameter("topics.lidar_pose", std::string("/localization/ndt_pose"));
  declare_parameter("topics.initial_pose", std::string("/initialpose3d"));
  declare_parameter("topics.planner_s", std::string("/flyeagle/a2rl/planner/reference_s_distance"));
  declare_parameter("topics.pose", std::string("pose"));
  declare_parameter("topics.pose_with_covariance", std::string("/localization/pose_with_covariance"));
  declare_parameter("topics.filtered_twist", std::string("twist"));
  declare_parameter("topics.filtered_twist_with_covariance", std::string("twist_with_covariance"));
  declare_parameter("topics.odom",
                    std::string("localization/pose_twist_fusion_filter/kinematic_state"));
  declare_parameter("topics.seed_odom", std::string("/localization/eskf/seed_odom"));
  declare_parameter("topics.output_candidate", std::string("/localization/eskf/output_candidate"));
  declare_parameter("topics.output_candidate_b0", std::string("/localization/eskf/i7/b_delay_0ms"));
  declare_parameter("topics.output_candidate_b10",
                    std::string("/localization/eskf/i7/b_delay_10ms"));
  declare_parameter("topics.output_candidate_c20_0",
                    std::string("/localization/eskf/i7/c_tau20_delay_0ms"));
  declare_parameter("topics.output_candidate_c20_10",
                    std::string("/localization/eskf/i7/c_tau20_delay_10ms"));
  declare_parameter("topics.output_candidate_c50_0",
                    std::string("/localization/eskf/i7/c_tau50_delay_0ms"));
  declare_parameter("topics.output_candidate_c50_10",
                    std::string("/localization/eskf/i7/c_tau50_delay_10ms"));
  declare_parameter("topics.output_candidate_c100_0",
                    std::string("/localization/eskf/i7/c_tau100_delay_0ms"));
  declare_parameter("topics.output_candidate_c100_10",
                    std::string("/localization/eskf/i7/c_tau100_delay_10ms"));
  declare_parameter("topics.output_candidate_c200_0",
                    std::string("/localization/eskf/i7/c_tau200_delay_0ms"));
  declare_parameter("topics.output_candidate_c200_10",
                    std::string("/localization/eskf/i7/c_tau200_delay_10ms"));
  declare_parameter("topics.output_candidate_d_joint_0",
                    std::string("/localization/eskf/i7/d_joint_tau50_delay_0ms"));
  declare_parameter("output.mode", std::string("A"));
  declare_parameter("output.formal_100hz", false);
  declare_parameter("research.event_trace_path", std::string(""));
  declare_parameter("research.export_lidar_matrices", false);
  declare_parameter("research.state_trace_path", std::string(""));
  declare_parameter("research.seed_trace_path", std::string(""));
  declare_parameter("research.event_trace_start_ns", int64_t{0});
  declare_parameter("research.event_trace_end_ns", int64_t{0});
  declare_parameter("topics.pose_prediction", std::string("localization/deskew/pose"));
  declare_parameter("topics.twist_compat",
                    std::string("localization/twist_estimator/twist_from_ins"));
  declare_parameter("topics.acc_compat", std::string("localization/acc_lowpass"));
  declare_parameter("use_lidar_pose", true);
  declare_parameter("use_gnss", 0);
  // Compatibility defaults for the existing vehicle. Other deployments can opt out.
  declare_parameter("gnss.auto_region.enabled", true);
  declare_parameter("gnss.auto_region.trajectory_id", 4.0);
  declare_parameter("gnss.auto_region.minimum_station_m", 680.0);
  declare_parameter("gnss.auto_region.maximum_station_m", 2640.0);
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
  const auto interval_ns = [this](const char* name) {
    const double ns = get_parameter(name).as_double() * 1e6;
    if (!std::isfinite(ns) || ns < 1. || ns >= static_cast<double>(INT64_MAX)) {
      throw std::invalid_argument(std::string("invalid IMU interval: ") + name);
    }
    return static_cast<int64_t>(ns);
  };
  imu_config.bosch_timeout_ns = interval_ns("imu.bosch_timeout_ms");
  imu_config.pair_window_ns = interval_ns("imu.pair_window_ms");
  const auto pairs = get_parameter("imu.calibration_min_pairs").as_int();
  if (pairs < 1 || pairs > std::numeric_limits<int>::max()) {
    throw std::invalid_argument("invalid imu.calibration_min_pairs");
  }
  imu_config.calibration_min_pairs = static_cast<int>(pairs);
  imu_config.vectornav_fallback = get_parameter("use_vectornav_fallback").as_bool();
  imu_config.bosch_fir = get_parameter("imu.bosch_fir").as_double_array();
  imu_config.vectornav_fir = get_parameter("imu.vectornav_fir").as_double_array();

  output_ = std::make_unique<OutputAdapter>(*this, imu_in_base_);
  estimator_ = std::make_unique<StateEstimator>(imu_config,
                                                ImuNoise{},
                                                imu_in_base_,
                                                antenna.translation() - imu.translation(),
                                                optical.translation() - imu.translation(),
                                                optical.rotation());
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
  if (lidar_mode == "calibrated_fixed") {
    lc.mode = LidarObservationManager::Mode::CalibratedFixed;
  } else if (lidar_mode == "quality_adaptive") {
    lc.mode = LidarObservationManager::Mode::QualityAdaptive;
  } else if (lidar_mode != "legacy_fixed") {
    throw std::invalid_argument("unknown lidar.mode");
  }
  const auto pv = get_parameter("lidar.position_variance_m2").as_double_array();
  const auto av = get_parameter("lidar.attitude_stddev_deg").as_double_array();
  if (pv.size() != 3 || av.size() != 3) {
    throw std::invalid_argument("lidar variance arrays must have 3 entries");
  }
  for (int i = 0; i < 3; ++i) {
    if (!std::isfinite(av[i]) || av[i] <= 0.) {
      throw std::invalid_argument("invalid lidar attitude stddev");
    }
    lc.position_variance[i] = pv[i];
    lc.attitude_variance[i] = std::pow(av[i] * M_PI / 180., 2);
  }
  lc.position_floor = get_parameter("lidar.position_floor_m2").as_double();
  lc.position_ceiling = get_parameter("lidar.position_ceiling_m2").as_double();
  lc.attitude_floor = get_parameter("lidar.attitude_floor_rad2").as_double();
  lc.attitude_ceiling = get_parameter("lidar.attitude_ceiling_rad2").as_double();
  lc.degraded_scale = get_parameter("lidar.degraded_scale").as_double();
  lc.maximum_scale = get_parameter("lidar.maximum_scale").as_double();
  const auto robust_mode = get_parameter("lidar.robust_update_mode").as_string();
  if (robust_mode == "bounded_xy_inflation") {
    lc.bounded_xy_inflation = true;
  } else if (robust_mode != "hard_gate") {
    throw std::invalid_argument("unknown lidar.robust_update_mode");
  }
  lc.soft_nis_threshold = get_parameter("lidar.soft_nis_threshold").as_double();
  lc.maximum_xy_variance = get_parameter("lidar.maximum_xy_variance_m2").as_double();
  lc.recovery_scale = get_parameter("lidar.recovery_scale").as_double();
  lc.position_in_body = get_parameter("lidar.position_in_body").as_bool();
  lc.enable_subspace = get_parameter("lidar.enable_subspace").as_bool();
  lc.enable_direction_weights = get_parameter("lidar.enable_direction_weights").as_bool();
  lc.capture_update_matrices = get_parameter("research.export_lidar_matrices").as_bool();
  lc.fixed_reference_gate = get_parameter("lidar.fixed_reference_gate").as_bool();
  lc.fitness_backend = get_parameter("lidar.fitness_backend").as_string();
  lc.fitness_good_max = get_parameter("lidar.fitness_good_max_m2").as_double();
  lc.fitness_suspect_min = get_parameter("lidar.fitness_suspect_min_m2").as_double();
  const double interruption_ms = get_parameter("lidar.interruption_ms").as_double();
  const auto confirmations = get_parameter("lidar.recovery_confirmations").as_int();
  const auto requests = get_parameter("lidar.rejected_good_request").as_int();
  if (!std::isfinite(interruption_ms) || interruption_ms <= 0. || interruption_ms > 60000. ||
      confirmations < 0 || confirmations > 100 || requests < 1 || requests > 1000) {
    throw std::invalid_argument("invalid lidar recovery parameters");
  }
  lc.interruption_ns = static_cast<int64_t>(interruption_ms * 1e6);
  lc.recovery_confirmations = static_cast<unsigned>(confirmations);
  lc.rejected_good_request = static_cast<unsigned>(requests);
  lc.monitor.enable = get_parameter("lidar.innovation_monitor").as_bool();
  lc.monitor.release_ratio = get_parameter("lidar.monitor_release_ratio").as_double();
  lc.monitor.action_scale = get_parameter("lidar.monitor_action_scale").as_double();
  const auto release_frames = get_parameter("lidar.monitor_release_frames").as_int();
  const auto isolation_frames = get_parameter("lidar.monitor_max_isolation_frames").as_int();
  const auto settle_frames = get_parameter("lidar.monitor_settle_frames").as_int();
  if (release_frames < 1 || release_frames > 10000 || isolation_frames < 1 ||
      isolation_frames > 100000 || settle_frames < 0 || settle_frames > 1000) {
    throw std::invalid_argument("invalid lidar monitor frame bounds");
  }
  lc.monitor.release_frames = static_cast<unsigned>(release_frames);
  lc.monitor.max_isolation_frames = static_cast<unsigned>(isolation_frames);
  lc.monitor.settle_frames = static_cast<unsigned>(settle_frames);
  const auto delta_thresholds = get_parameter("lidar.monitor_delta_thresholds").as_double_array();
  const auto level_thresholds = get_parameter("lidar.monitor_level_thresholds").as_double_array();
  if (delta_thresholds.size() != 6 || level_thresholds.size() != 6) {
    throw std::invalid_argument("lidar.monitor thresholds need 6 entries");
  }
  for (int i = 0; i < 6; ++i) {
    if (!std::isfinite(delta_thresholds[i]) || delta_thresholds[i] <= 0. ||
        !std::isfinite(level_thresholds[i]) || level_thresholds[i] <= 0.) {
      throw std::invalid_argument("invalid lidar.monitor thresholds");
    }
    lc.monitor.delta_threshold[i] = delta_thresholds[i];
    lc.monitor.level_threshold[i] = level_thresholds[i];
  }
  const auto monitor_action = get_parameter("lidar.monitor_action").as_string();
  if (monitor_action == "isolate") {
    lc.monitor.isolate = true;
  } else if (monitor_action != "downweight") {
    throw std::invalid_argument("unknown lidar.monitor_action");
  }
  const auto normal_scale = get_parameter("lidar.monitor_normal_scale").as_double_array();
  if (normal_scale.size() != 6) {
    throw std::invalid_argument("lidar.monitor_normal_scale needs 6 entries");
  }
  for (int i = 0; i < 6; ++i) {
    if (!std::isfinite(normal_scale[i]) || normal_scale[i] <= 0.) {
      throw std::invalid_argument("invalid lidar.monitor_normal_scale");
    }
    lc.monitor.normal_scale[i] = normal_scale[i];
  }
  const auto gnss_auto_region =
      get_parameter("gnss.auto_region.enabled").as_bool()
          ? std::optional<GnssAutoRegion>(
                GnssAutoRegion{get_parameter("gnss.auto_region.trajectory_id").as_double(),
                               get_parameter("gnss.auto_region.minimum_station_m").as_double(),
                               get_parameter("gnss.auto_region.maximum_station_m").as_double()})
          : std::nullopt;
  estimator_->configureGnssAutoRegion(gnss_auto_region);
  estimator_->configureLidar(lc);
  lidar_preserve_invalid_ = lc.mode != LidarObservationManager::Mode::LegacyFixed;
  if (get_parameter("lidar.diagnostics").as_bool()) {
    lidar_observation_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
        "/localization/eskf/lidar_observation", 10);
    estimator_->setEventTraceEnabled(true);
  }
  const auto trace_path = get_parameter("research.event_trace_path").as_string();
  event_trace_start_ns_ = get_parameter("research.event_trace_start_ns").as_int();
  event_trace_end_ns_ = get_parameter("research.event_trace_end_ns").as_int();
  if (!trace_path.empty()) {
    event_trace_file_.open(trace_path);
    event_trace_file_
        << "source,event_stamp_ns,frontier_before_ns,frontier_after_ns,frontier_age_ms,accepted,reason,replayed,"
        << "before_x,before_y,before_z,after_x,after_y,after_z,dx,dy,dz,forward,lateral,dyaw,"
        << "before_vx,before_vy,before_vz,after_vx,after_vy,after_vz,nis,"
        << "innovation0,innovation1,innovation2,innovation3,innovation4,innovation5,"
        << "R0,R1,R2,R3,R4,R5,m0,m1,m2,m3,m4,m5,m6,m7,revised,"
        << "event_id,observation_id,measurement_fused,measurement_reason,revised_decisions,"
        << "monitor_statistic,monitor_faulted\n";
    estimator_->setEventTraceEnabled(true);
  }
  const auto gain_path = get_parameter("research.kistler_gain_path").as_string();
  if (!gain_path.empty()) {
    kistler_gain_file_.open(gain_path);
    kistler_gain_file_
        << "stamp_ns,axis,accepted,innovation,R,K_px,K_py,K_vx,K_vy,K_yaw,K_bgz,nis\n";
  }
  const auto yaw_path = get_parameter("research.lidar_header_yaw_path").as_string();
  if (!yaw_path.empty()) {
    lidar_header_yaw_file_.open(yaw_path);
    lidar_header_yaw_file_
        << "stamp_ns,observation_id,accepted,prior_yaw_rad,match_yaw_rad,posterior_yaw_rad,prior_bgz,posterior_bgz,innovation_yaw_rad,K_yaw_yaw,R_yaw_rad2,prior_x,prior_y,posterior_x,posterior_y\n";
  }
  const auto state_trace_path = get_parameter("research.state_trace_path").as_string();
  const auto seed_trace_path = get_parameter("research.seed_trace_path").as_string();
  if (!seed_trace_path.empty()) {
    seed_trace_file_.open(seed_trace_path);
    seed_trace_file_
        << "sequence,publish_wall_ns,clock_ns,state_header_ns,selected_imu_header_ns,px,py,pz,qx,qy,qz,qw";
    for (int i = 0; i < 15; ++i) {
      for (int j = 0; j < 15; ++j) {
        seed_trace_file_ << ",P" << i << '_' << j;
      }
    }
    seed_trace_file_ << '\n';
  }
  if (!state_trace_path.empty()) {
    state_trace_file_.open(state_trace_path);
    state_trace_file_
        << "state_header_ns,ros_now_ns,steady_time_ns,event_cutoff_id,px,py,pz,vx,vy,vz,qx,qy,qz,qw,bgx,bgy,bgz,bax,bay,baz";
    for (int i = 0; i < 15; ++i) {
      for (int j = 0; j < 15; ++j) {
        state_trace_file_ << ",P" << i << '_' << j;
      }
    }
    state_trace_file_ << '\n';
  }
  const auto mode = get_parameter("output.mode").as_string();
  if (mode != "A" && mode != "B" && mode != "C" && mode != "ABC" && mode != "AB4" &&
      mode != "ABCD") {
    throw std::invalid_argument("output.mode must be A, B, C, ABC, AB4, or ABCD");
  }
  output_mode_ = mode == "ABC" ? 'X' : (mode == "AB4" ? 'Y' : (mode == "ABCD" ? 'Z' : mode[0]));
  formal_100hz_ = get_parameter("output.formal_100hz").as_bool();
  if (output_mode_ == 'C') {
    output_predictor_ = std::make_unique<OutputPredictor>(ImuNoise{});
  }
  if (output_mode_ == 'X' || output_mode_ == 'Y' || output_mode_ == 'Z') {
    constexpr std::array<double, 4> taus{0.02, 0.05, 0.10, 0.20};
    const size_t count = output_mode_ == 'X' ? taus.size() : 2;
    for (size_t i = 0; i < count; ++i) {
      comparison_predictors_[i] = std::make_unique<OutputPredictor>(ImuNoise{}, taus[i]);
    }
    if (output_mode_ == 'Z') {
      joint_comparison_predictor_ = std::make_unique<OutputPredictor>(
          ImuNoise{}, 0.05, OutputPredictor::FeedbackMode::CoupledCritical);
    }
  }
  SensorModes m;
  m.use_lidar_pose = get_parameter("use_lidar_pose").as_bool();
  const auto gnss_mode = get_parameter("use_gnss").as_int();
  if (gnss_mode < 0 || gnss_mode > 2) {
    throw std::invalid_argument("use_gnss must be 0, 1 or 2");
  }
  m.use_gnss = static_cast<int>(gnss_mode);
  m.use_kistler = get_parameter("use_kistler").as_bool();
  m.use_wheel_fallback = get_parameter("use_wheel_fallback").as_bool();
  use_legacy_wheel_twist_.store(get_parameter("use_legacy_wheel_twist").as_bool());
  std::string why;
  const int primary_velocity_mode = get_parameter("research.primary_velocity_mode").as_int();
  if (primary_velocity_mode < 0 || primary_velocity_mode > 2) {
    throw std::runtime_error("research.primary_velocity_mode must be 0..2");
  }
  estimator_->setResearchVelocityMode(static_cast<uint8_t>(primary_velocity_mode));
  if (!estimator_->setModes(m, why)) {
    throw std::runtime_error(why);
  }
  shadow_trace_path_ = get_parameter("research.native_shadow_path").as_string();
  shadow_gain_mode_ = get_parameter("research.native_shadow_kistler_gain_mode").as_int();
  shadow_expected_divergence_ =
      get_parameter("research.native_shadow_expected_divergence").as_bool();
  const int shadow_trace_period_ms =
      get_parameter("research.native_shadow_trace_period_ms").as_int();
  shadow_trace_every_mismatch_ =
      get_parameter("research.native_shadow_trace_every_mismatch").as_bool();
  if (shadow_trace_period_ms <= 0) {
    throw std::runtime_error("research.native_shadow_trace_period_ms must be positive");
  }
  shadow_trace_period_ns_ = static_cast<int64_t>(shadow_trace_period_ms) * 1'000'000LL;
  const int shadow_velocity_mode = get_parameter("research.native_shadow_velocity_mode").as_int();
  if (shadow_gain_mode_ < 0 || shadow_gain_mode_ > 3) {
    throw std::runtime_error("research.native_shadow_kistler_gain_mode must be 0..3");
  }
  if (shadow_velocity_mode < 0 || shadow_velocity_mode > 2) {
    throw std::runtime_error("research.native_shadow_velocity_mode must be 0..2");
  }
  if (!shadow_trace_path_.empty()) {
    shadow_estimator_ = std::make_unique<StateEstimator>(imu_config,
                                                         ImuNoise{},
                                                         imu_in_base_,
                                                         antenna.translation() - imu.translation(),
                                                         optical.translation() - imu.translation(),
                                                         optical.rotation());
    shadow_estimator_->configureGnssAutoRegion(gnss_auto_region);
    shadow_estimator_->configureLidar(lc);
    const uint16_t attitude_rows = static_cast<uint16_t>((1u << 6) | (1u << 7) | (1u << 8));
    const uint16_t bias_rows = static_cast<uint16_t>((1u << 9) | (1u << 10) | (1u << 11));
    shadow_estimator_->setResearchKistlerGainZeroRows((shadow_gain_mode_ & 1 ? attitude_rows : 0) |
                                                      (shadow_gain_mode_ & 2 ? bias_rows : 0));
    shadow_estimator_->setResearchVelocityMode(static_cast<uint8_t>(shadow_velocity_mode));
    shadow_estimator_->setReliabilityFirstLowSpeed(
        get_parameter("kistler.reliability_first_low_speed").as_bool());
    if (!shadow_estimator_->setModes(m, why)) {
      throw std::runtime_error("native shadow mode initialization failed: " + why);
    }
    shadow_estimator_->setEventTraceEnabled(true);
    estimator_->setEventTraceEnabled(true);
    shadow_trace_file_.open(shadow_trace_path_);
    shadow_trace_file_
        << std::setprecision(17)
        << "source,event_id,accepted,reason,state_stamp_n0,state_stamp_s0,held_imu_n0,held_imu_s0,"
        << "p_error_m,v_error_mps,attitude_error_rad,bias_error_max,p_fro_rel,p_max_abs,"
        << "n0_initialized,s0_initialized";
    for (int arm = 0; arm < 2; ++arm) {
      for (int i = 0; i < 16; ++i) {
        shadow_trace_file_ << ",x" << arm << '_' << i;
      }
    }
    for (int arm = 0; arm < 2; ++arm) {
      for (int i = 0; i < 15; ++i) {
        for (int j = 0; j < 15; ++j) {
          shadow_trace_file_ << ",P" << arm << '_' << i << '_' << j;
        }
      }
    }
    shadow_trace_file_ << '\n';
    const auto event_path = shadow_trace_path_ + ".events.csv";
    shadow_event_file_.open(event_path);
    shadow_qualification_file_.open(shadow_trace_path_ + ".qualification.json");
    shadow_event_file_
        << "source,event_id,header_ns,n0_accepted,s0_accepted,n0_reason,s0_reason,"
        << "n0_nis,s0_nis,n0_innovation,s0_innovation,n0_H,s0_H,n0_R,s0_R,n0_S,s0_S,"
        << "n0_raw_K,n0_applied_K,s0_raw_K,s0_applied_K,"
        << "n0_held_imu_stamp_ns,s0_held_imu_stamp_ns,n0_Pprior,s0_Pprior,"
        << "n0_Pscan_posterior,s0_Pscan_posterior,n0_scan_prior_state,s0_scan_prior_state,"
        << "n0_scan_posterior_state,s0_scan_posterior_state,"
        << "n0_frontier_before_ns,s0_frontier_before_ns,n0_frontier_after_ns,s0_frontier_after_ns,"
        << "n0_frontier_before,s0_frontier_before,n0_frontier_after,s0_frontier_after\n";
  }
  event_trace_file_.checkHeader();
  kistler_gain_file_.checkHeader();
  lidar_header_yaw_file_.checkHeader();
  seed_trace_file_.checkHeader();
  state_trace_file_.checkHeader();
  shadow_trace_file_.checkHeader();
  shadow_event_file_.checkHeader();
}

/** @brief Install atomic runtime mode validation for ROS parameter updates. */
void EskfNode::registerParameterCallback()
{
  simulation_time_ = get_parameter("use_sim_time").as_bool();
  parameter_cb_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& p) {
    for (const auto& x : p) {
      if (x.get_name().rfind("gnss.auto_region.", 0) == 0) {
        rcl_interfaces::msg::SetParametersResult rejected;
        rejected.successful = false;
        rejected.reason = "GNSS AUTO route policy is fixed at startup";
        return rejected;
      }
      if (x.get_name().rfind("lidar.", 0) == 0) {
        rcl_interfaces::msg::SetParametersResult rejected;
        rejected.successful = false;
        rejected.reason = "lidar policy is immutable; restart into a new replay epoch";
        return rejected;
      }
      if (x.get_name() == "use_gnss" && (x.as_int() < 0 || x.as_int() > 2)) {
        rcl_interfaces::msg::SetParametersResult rejected;
        rejected.successful = false;
        rejected.reason = "use_gnss must be 0, 1 or 2";
        return rejected;
      }
    }
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    return result;
  });
  // No source switch is visible until all validators have accepted the batch.
  parameter_post_cb_ = add_post_set_parameters_callback([this](const auto& p) {
    std::lock_guard<std::mutex> lock(mutex_);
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
      } else if (x.get_name() == "use_sim_time") {
        simulation_time_ = x.as_bool();
      }
    }
    std::string reason;
    estimator_->setModes(m, reason);
    if (shadow_estimator_) {
      std::string shadow_reason;
      if (!shadow_estimator_->setModes(m, shadow_reason)) {
        ++shadow_mismatch_count_;
        if (shadow_first_mismatch_.empty()) {
          shadow_first_mismatch_ = "MODE_SET:" + shadow_reason;
        }
      }
    }
  });
}

} // namespace eskf_localizer
