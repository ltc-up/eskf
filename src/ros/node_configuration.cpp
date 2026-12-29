#include <stdexcept>
#include <cmath>
#include <cstdint>
#include <limits>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>

#include "eskf_localizer/ros/eskf_node.hpp"

namespace eskf_localizer {

/** @brief Declare configurable topics, modes, timing and transform fallbacks. */
void EskfNode::declareParameters()
{
  // Old research launch files must not silently start a different experiment.
  for (const auto& entry : get_node_parameters_interface()->get_parameter_overrides()) {
    const auto& name = entry.first;
    if (name.rfind("research.", 0) == 0 ||
        name.rfind("topics.output_candidate", 0) == 0 || name == "output.mode") {
      throw std::invalid_argument("research-only parameter is not supported: " + name);
    }
  }
  // Deployment settings are resolved once, while explicit sensor modes remain live.
  const auto declare_startup = [this](const char* name, const auto& value) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    declare_parameter(name, value, descriptor);
  };
  // Declare the public topic and mode contract first, followed by timing and
  // fixed sensor-transform defaults. YAML/launch overrides are applied by ROS.
  declare_startup("topics.bosch_imu", std::string("/sensor/bosch/imu"));
  declare_startup("topics.vectornav_imu", std::string("/vectornav/raw/imu"));
  declare_startup("topics.kistler", std::string("/sensor/kistler/measurement"));
  declare_startup("topics.kistler_status", std::string("/sensor/kistler/status"));
  declare_startup("kistler.axis_variance_m2s2", std::vector<double>{0.26, 0.26});
  declare_startup("kistler.reliability_first_low_speed", false);
  declare_startup("radar.enabled", false);
  declare_startup("radar.lateral_stddev_mps", .1);
  declare_startup("radar.mode", std::string("B"));
  declare_startup("radar.axes", 3);
  declare_startup("radar.frames", 1);
  declare_startup("radar.add_fit", false);
  declare_startup("radar.corrected_m0", false);
  declare_startup("radar.fa24_r0", false);
  // Research simulator tolerance; default and production legacy path remain 5 ms.
  declare_startup("radar.sync_tolerance_ms", 5.0);
  declare_startup("radar.research_role", std::string("legacy"));
  declare_startup("radar.handoff_mode", std::string("off"));
  declare_startup("radar.handoff_continuous_weight", false);
  declare_startup("radar.enter", .5);
  declare_startup("radar.exit", .8);
  declare_startup("radar.max_x", .5);
  declare_startup("radar.max_y", .5);
  declare_startup("radar.max_rate", .5);
  declare_startup("radar.max_accel", 2.);
  declare_startup("radar.fresh", .2);
  declare_startup("radar.sx", .1);
  declare_startup("radar.rho", 0.);
  declare_startup("radar.gyro_std", 0.);
  declare_startup("radar.tolerance", .12);
  declare_startup("radar.max_condition", 100.);
  declare_startup("radar.max_std", .15);
  declare_startup("nhc.enabled", false);
  declare_startup("nhc.directional_contact", false);
  declare_startup("nhc.directional_sim_zero_bin", true);
  declare_startup("lidar.directional_map_projection", false);
  declare_startup("nhc.independent_gate", false);
  declare_startup("nhc.vehicle_process", false);
  declare_startup("nhc.kinematic_process", false);
  declare_startup("nhc.lateral_stddev_mps", 0.175);
  declare_startup("stationary.enabled", false);
  declare_startup("stationary.strict_radar_stop", false);
  declare_startup("stationary.strict_stop_speed_mps", 0.005);
  declare_startup("stationary.strict_motion_speed_mps", 0.010);
  declare_startup("stationary.min_stop_sources", 2);
  declare_startup("stationary.enter_duration_ms", 250.0);
  declare_startup("stationary.static_enter_duration_ms", 500.0);
  declare_startup("stationary.imu_freshness_ms", 50.0);
  declare_startup("stationary.wheel_freshness_ms", 150.0);
  declare_startup("stationary.kistler_freshness_ms", 250.0);
  declare_startup("stationary.lidar_freshness_ms", 300.0);
  declare_startup("stationary.radar_freshness_ms", 300.0);
  declare_startup("stationary.radar_latency_ms", 90.0);
  declare_startup("stationary.enter_speed_mps", 0.03);
  declare_startup("stationary.lidar_enter_speed_mps", 0.24);
  declare_startup("stationary.lidar_exit_speed_mps", 0.50);
  declare_startup("stationary.lidar_motion_window_ms", 500.0);
  declare_startup("stationary.lidar_motion_min_samples", 5);
  declare_startup("stationary.exit_speed_mps", 0.20);
  declare_startup("stationary.imu_enter_gyro_rad_s", 0.03);
  declare_startup("stationary.imu_static_gyro_rad_s", 0.015);
  declare_startup("stationary.imu_exit_gyro_rad_s", 0.10);
  declare_startup("stationary.imu_enter_accel_dev_mps2", 0.20);
  declare_startup("stationary.imu_static_accel_dev_mps2", 0.10);
  declare_startup("stationary.imu_exit_accel_dev_mps2", 0.60);
  declare_startup("stationary.zupt_stddev_mps", 0.01);
  declare_startup("stationary.zupt_interval_ms", 50.0);
  declare_startup("stationary.zupt_nis_limit", 5.991464);
  declare_startup("stationary.static_noise_multiplier", 1.0);
  declare_startup("stationary.static_nis_limit", 12.591587);
  declare_startup("stationary.lidar_isolation", false);
  declare_startup("stationary.ndt_horizontal_variance_scale", 1.0);
  declare_startup("stationary.first_zupt_half_information", false);
  declare_startup("stationary.creep_ndt_lateral_variance_scale", 1.0);
  declare_startup("stationary.soft_zupt", false);
  declare_startup("topics.wheel", std::string("/vehicle/eav26_bsu/wheels_speed"));
  declare_startup("topics.legacy_wheel_twist", std::string("/localization/wheel_velocity"));
  declare_startup("topics.legacy_wheel_source",
                    std::string("/flyeagle/a2rl/eav25_bsu/wheels_speed_01"));
  declare_startup("topics.steering", std::string("/vehicle/eav26_bsu/psa_status"));
  declare_startup("topics.gnss", std::string("/vectornav/raw/gps"));
  declare_startup("lidar.mode", std::string("legacy_fixed"));
  declare_startup("lidar.pose_observation", std::string("xyz_rpy"));
  declare_startup("lidar.diagnostics", false);
  declare_startup("lidar.diagnostics_topic", std::string("/localization/eskf/lidar_observation"));
  declare_startup("lidar.position_variance_m2", std::vector<double>{.25, .25, .25});
  declare_startup("lidar.attitude_stddev_deg", std::vector<double>{1., 1., 1.});
  declare_startup("lidar.position_floor_m2", 1e-4);
  declare_startup("lidar.position_ceiling_m2", 25.);
  declare_startup("lidar.attitude_floor_rad2", 1e-8);
  declare_startup("lidar.attitude_ceiling_rad2", .1);
  declare_startup("lidar.degraded_scale", 3.);
  declare_startup("lidar.maximum_scale", 5.);
  declare_startup("lidar.robust_update_mode", std::string("hard_gate"));
  declare_startup("lidar.soft_nis_threshold", 22.457744);
  declare_startup("lidar.maximum_xy_variance_m2", 0.25);
  declare_startup("lidar.recovery_scale", 1.);
  declare_startup("lidar.position_in_body", false);
  declare_startup("lidar.enable_subspace", false);
  declare_startup("lidar.enable_direction_weights", false);
  declare_startup("lidar.fixed_reference_gate", true);
  declare_startup("lidar.fitness_backend", std::string(""));
  declare_startup("lidar.fitness_good_max_m2", 4.);
  declare_startup("lidar.fitness_suspect_min_m2", 10.);
  declare_startup("lidar.interruption_ms", 500.);
  declare_startup("lidar.recovery_confirmations", 0);
  declare_startup("lidar.rejected_good_request", 3);
  declare_startup("lidar.innovation_monitor", false);
  declare_startup("lidar.monitor_delta_thresholds",
                    std::vector<double>{8.0, 3.5, 10.5, 10.5, 9.0, 3.0});
  declare_startup("lidar.monitor_level_thresholds",
                    std::vector<double>{8.0, 6.0, 14.0, 13.0, 9.5, 8.0});
  declare_startup("lidar.monitor_release_ratio", 0.5);
  declare_startup("lidar.monitor_release_frames", 3);
  declare_startup("lidar.monitor_max_isolation_frames", 50);
  declare_startup("lidar.monitor_settle_frames", 1);
  declare_startup("lidar.monitor_action_scale", 25.);
  declare_startup("lidar.monitor_action", std::string("downweight"));
  declare_startup("lidar.monitor_normal_scale",
                    std::vector<double>{0.1315, 0.1223, 0.2011, 0.2241, 0.0712, 0.0870});
  declare_startup("lidar.stuck_gate.enabled", false);
  declare_startup("lidar.stuck_gate.profile_dir", std::string(""));
  declare_startup("lidar.stuck_gate.profile_prefix",
                    std::string("lidar_ndt_runtime_profiling_"));
  declare_startup("lidar.stuck_gate.metadata_wait_ms", 50.0);
  declare_startup("lidar.stuck_gate.max_pending_scans", 16);
  declare_startup("lidar.stuck_gate.min_speed_mps", 15.0);
  declare_startup("lidar.stuck_gate.max_iterations", 8.0);
  declare_startup("lidar.stuck_gate.max_corr_xy_m", 0.30);
  declare_startup("lidar.stuck_gate.history_size", 10);
  declare_startup("lidar.stuck_gate.min_history", 5);
  declare_startup("lidar.stuck_gate.max_residual_m", 0.60);
  declare_startup("lidar.stuck_gate.retention_s", 30.0);
  declare_startup("topics.lidar_pose", std::string("/localization/ndt_pose"));
  declare_startup("topics.initial_pose", std::string("/initialpose3d"));
  declare_startup("topics.planner_s", std::string("/flyeagle/a2rl/planner/reference_s_distance"));
  declare_startup("topics.pose", std::string("pose"));
  declare_startup("topics.pose_with_covariance", std::string("/localization/pose_with_covariance"));
  declare_startup("topics.filtered_twist", std::string("twist"));
  declare_startup("topics.filtered_twist_with_covariance", std::string("twist_with_covariance"));
  declare_startup("topics.odom",
                    std::string("localization/pose_twist_fusion_filter/kinematic_state"));
  declare_startup("topics.seed_odom", std::string("/localization/eskf/seed_odom"));
  declare_startup("topics.odom_smooth", std::string("/localization/eskf/odom_smooth"));
  declare_startup("topics.smoother_diagnostics",
                    std::string("/localization/eskf/correction_smoother"));
  declare_startup("smoothing.enabled", false);
  declare_startup("smoothing.time_constant_s", 0.3);
  declare_startup("smoothing.max_lateral_step_m", 0.002);
  declare_startup("smoothing.max_residual_m", 0.3);
  declare_startup("smoothing.low_speed_max_mps", 8.0);
  declare_startup("smoothing.braking_decel_mps2", 3.0);
  declare_startup("smoothing.braking_max_speed_mps", 50.0);
  declare_startup("smoothing.reset_gap_s", 0.5);
  declare_startup("smoothing.release_speed_margin_mps", 2.0);
  declare_startup("smoothing.release_max_duration_s", 1.5);
  declare_startup("smoothing.release_time_constant_s", 0.05);
  declare_startup("smoothing.diagnostics", true);
  declare_startup("output.formal_100hz", true);
  declare_startup("shadow.c20_enabled", false);
  declare_startup("shadow.d_enabled", false);
  declare_startup("shadow.local_enabled", false);
  declare_startup("output.handover_history", false);
  declare_startup("topics.pose_prediction", std::string("/localization/eskf/prediction"));
  declare_startup("topics.twist_compat",
                    std::string("localization/twist_estimator/twist_from_ins"));
  declare_startup("topics.acc_compat", std::string("localization/acc_lowpass"));
  declare_parameter("use_lidar_pose", true);
  declare_parameter("use_gnss", 0);
  declare_startup("gnss.header_delay_ms", 0.0);
  const double delay_ms = get_parameter("gnss.header_delay_ms").as_double();
  if (!std::isfinite(delay_ms) || delay_ms < 0.0 || delay_ms > 1000.0) {
    throw std::invalid_argument("gnss.header_delay_ms must be in [0, 1000]");
  }
  gnss_delay_ns_ = std::llround(delay_ms * 1e6);
  declare_startup("gnss.time_std_ms", 0.0);
  const double std_ms = get_parameter("gnss.time_std_ms").as_double();
  if (!std::isfinite(std_ms) || std_ms < 0. || std_ms > 1000.) {
    throw std::invalid_argument("gnss.time_std_ms must be in [0, 1000]");
  }
  gnss_time_std_s_ = std_ms * 1e-3;
  // Compatibility defaults for the existing vehicle. Other deployments can opt out.
  declare_startup("gnss.auto_region.enabled", true);
  declare_startup("gnss.auto_region.trajectory_id", 4.0);
  declare_startup("gnss.auto_region.minimum_station_m", 680.0);
  declare_startup("gnss.auto_region.maximum_station_m", 2640.0);
  declare_parameter("use_kistler", true);
  declare_parameter("use_wheel_fallback", true);
  declare_parameter("use_legacy_wheel_twist", false);
  declare_startup("use_vectornav_fallback", true);
  declare_startup("imu.bosch_timeout_ms", 50.0);
  declare_startup("imu.pair_window_ms", 10.0);
  declare_startup("imu.calibration_min_pairs", 20);
  declare_startup("imu.bosch_fir", std::vector<double>{1.0});
  declare_startup("imu.vectornav_fir", std::vector<double>{1.0});
  // Explicit fallbacks from a2rl_race.urdf.xacro, ordered x y z qx qy qz qw.
  declare_startup("extrinsics.imu_bosch",
                    std::vector<double>{1.465, 0.172, 0.0403, 0., 0., 1., 0.});
  declare_startup("extrinsics.kistler", std::vector<double>{3.066, 0., 0.189, 0., 0., 0., 1.});
  declare_startup("extrinsics.vectornav_ant1",
                    std::vector<double>{3.247, 0., 0.583, 0., 0., 0., 1.});
  declare_startup("extrinsics.vectornav", std::vector<double>{1.677, 0., 0.056, 1., 0., 0., 0.});
  declare_startup(
      "extrinsics.lidar_front",
      std::vector<double>{
          2.308, 0., 0.666, -0.7019102036, -0.0008611177, -0.7122609284, 0.0023862871});
  declare_startup(
      "extrinsics.lidar_left",
      std::vector<double>{
          1.640, 0.190, 0.737, -0.3516801814, -0.6105421494, -0.3522360302, 0.6160268767});
  declare_startup(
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
  handover_history_ = get_parameter("output.handover_history").as_bool();
  const bool d_enabled = get_parameter("shadow.d_enabled").as_bool();
  if (get_parameter("shadow.local_enabled").as_bool() && !d_enabled)
    throw std::invalid_argument("Local research output requires shadow.d_enabled");
  if ((d_enabled || handover_history_) && !get_parameter("output.formal_100hz").as_bool()) {
    throw std::invalid_argument("Research outputs require output.formal_100hz");
  }
  if (get_parameter("shadow.c20_enabled").as_bool() || d_enabled) {
    c20_shadow_ = std::make_unique<OutputPredictor>(ImuNoise{}, 0.02);
  }
  estimator_ = std::make_unique<StateEstimator>(imu_config,
                                                ImuNoise{},
                                                imu_in_base_,
                                                antenna.translation() - imu.translation(),
                                                optical.translation() - imu.translation(),
                                                optical.rotation());
  radar_enabled_ = get_parameter("radar.enabled").as_bool();
  radar_lateral_stddev_ = get_parameter("radar.lateral_stddev_mps").as_double();
  if (!std::isfinite(radar_lateral_stddev_) || radar_lateral_stddev_ < .05 ||
      radar_lateral_stddev_ > 1.) {
    throw std::invalid_argument("radar lateral stddev must be [0.05,1]");
  }
  const bool vehicle = get_parameter("nhc.vehicle_process").as_bool();
  const bool kinematic = get_parameter("nhc.kinematic_process").as_bool();
  const bool directional = get_parameter("nhc.directional_contact").as_bool();
  const bool directional_map = get_parameter("lidar.directional_map_projection").as_bool();
  if(directional_map && (!directional || get_parameter("lidar.mode").as_string()!="legacy_fixed" ||
      get_parameter("lidar.pose_observation").as_string()!="xyz_rpy"))
    throw std::invalid_argument("directional map requires directional contact and legacy full 6D lidar");
  estimator_->configureDirectionalMap(directional_map,get_parameter("nhc.directional_sim_zero_bin").as_bool());
  if (directional && (vehicle || (radar_enabled_ && !directional_map) || get_parameter("nhc.enabled").as_bool() ||
                      get_parameter("nhc.independent_gate").as_bool() ||
                      get_parameter("stationary.enabled").as_bool())) {
    throw std::invalid_argument("directional contact excludes NHC, vehicle, Radar and stationary policies");
  }
  if (kinematic && !vehicle) throw std::invalid_argument("Kinematic process requires vehicle_process");
  if (vehicle && (get_parameter("nhc.enabled").as_bool() ||
                  get_parameter("stationary.enabled").as_bool())) {
    throw std::invalid_argument("vehicle process excludes NHC and stationary policies");
  }
  if (radar_enabled_ && (vehicle || get_parameter("nhc.enabled").as_bool())) {
    throw std::invalid_argument("Radar and NHC lateral observations must not overlap");
  }
  radar_policy_.sy = radar_lateral_stddev_;
  radar_policy_.mode = get_parameter("radar.mode").as_string();
  radar_policy_.axes = get_parameter("radar.axes").as_int();
  radar_policy_.frames = get_parameter("radar.frames").as_int();
  radar_policy_.add_fit = get_parameter("radar.add_fit").as_bool();
  radar_corrected_ = get_parameter("radar.corrected_m0").as_bool();
  radar_fa24_r0_ = get_parameter("radar.fa24_r0").as_bool();
  radar_research_role_ = get_parameter("radar.research_role").as_string();
  if (radar_research_role_ != "legacy" && radar_research_role_ != "evidence_only" &&
      radar_research_role_ != "vy_only" && radar_research_role_ != "evidence_and_vy") {
    throw std::invalid_argument("invalid radar.research_role");
  }
  if (radar_research_role_ != "legacy" &&
      (!radar_enabled_ || !radar_fa24_r0_ || radar_policy_.mode != "B")) {
    throw std::invalid_argument("research Radar role requires R0 legacy mode B");
  }
  const auto handoff_mode_name = get_parameter("radar.handoff_mode").as_string();
  RadarHandoffConfig handoff_config;
  if (handoff_mode_name == "off") {
    handoff_config.mode = RadarHandoffMode::Off;
  } else if (handoff_mode_name == "fa49_control") {
    handoff_config.mode = RadarHandoffMode::Fa49Control;
  } else if (handoff_mode_name == "decoupled") {
    handoff_config.mode = RadarHandoffMode::Decoupled;
  } else {
    throw std::invalid_argument("invalid radar.handoff_mode");
  }
  handoff_config.continuous_weight = get_parameter("radar.handoff_continuous_weight").as_bool();
  handoff_config.conservative_variance = radar_lateral_stddev_ * radar_lateral_stddev_;
  handoff_config.strong_variance = .0025;
  if (!handoff_config.valid()) {
    throw std::invalid_argument("invalid Radar handoff configuration");
  }
  if (handoff_config.mode != RadarHandoffMode::Off &&
      (!radar_enabled_ || radar_research_role_ != "evidence_and_vy" ||
       !radar_fa24_r0_)) {
    throw std::invalid_argument("Radar handoff requires evidence_and_vy R0 Radar");
  }
  radar_handoff_enabled_ = handoff_config.mode != RadarHandoffMode::Off;
  if (radar_fa24_r0_ && (radar_policy_.mode != "B" || radar_corrected_)) {
    throw std::invalid_argument("FA24 R0 requires legacy lateral mode B");
  }
  const double sync_ms = get_parameter("radar.sync_tolerance_ms").as_double();
  if (!std::isfinite(sync_ms) || sync_ms < 5.0 || sync_ms > 10.0 ||
      (sync_ms != 5.0 && (!radar_fa24_r0_ || radar_research_role_ == "legacy"))) {
    throw std::invalid_argument("non-default Radar synchronization is research R0 only (5..10 ms)");
  }
  radar_sync_ns_ = static_cast<int64_t>(std::llround(sync_ms * 1e6));
  radar_policy_.enter = get_parameter("radar.enter").as_double();
  radar_policy_.exit = get_parameter("radar.exit").as_double();
  radar_policy_.max_x = get_parameter("radar.max_x").as_double();
  radar_policy_.max_y = get_parameter("radar.max_y").as_double();
  radar_policy_.max_rate = get_parameter("radar.max_rate").as_double();
  radar_policy_.max_accel = get_parameter("radar.max_accel").as_double();
  radar_policy_.fresh = get_parameter("radar.fresh").as_double();
  radar_policy_.sx = get_parameter("radar.sx").as_double();
  radar_policy_.rho = get_parameter("radar.rho").as_double();
  radar_policy_.gyro_std = get_parameter("radar.gyro_std").as_double();
  radar_options_.tolerance = get_parameter("radar.tolerance").as_double();
  radar_options_.max_condition = get_parameter("radar.max_condition").as_double();
  radar_options_.max_std = get_parameter("radar.max_std").as_double();
  if (!radar_policy_.valid() ||
      !(radar_options_.tolerance > 0 && radar_options_.max_condition > 1 &&
        radar_options_.max_std > 0) ||
      (radar_corrected_ && (radar_policy_.mode == "B" || radar_policy_.add_fit))) {
    throw std::invalid_argument("invalid Radar policy or M0 covariance selection");
  }
  estimator_->configureRadar(radar_enabled_);
  if (radar_enabled_) {
    radar_adapter_ = std::make_unique<RadarAdapter>();
  }
  if (directional) {
    estimator_->configureRearModel(StateEstimator::RearModel::DirectionalContact);
    RCLCPP_INFO(get_logger(), "Research directional contact enabled");
  } else if (vehicle || get_parameter("nhc.enabled").as_bool()) {
    const double sigma = get_parameter("nhc.lateral_stddev_mps").as_double();
    if (!(sigma > 0.)) throw std::invalid_argument("invalid nhc.lateral_stddev_mps");
    estimator_->configureRearConstraint(sigma, vehicle, kinematic,
                                         get_parameter("nhc.independent_gate").as_bool());
    RCLCPP_INFO(get_logger(), "Rear axle %s enabled, sigma %.4f m/s",
                vehicle ? "process" : "NHC", sigma);
  }
  {
    StationaryConfig sc;
    const auto interval = [this](const char* name) {
      const double ms = get_parameter(name).as_double();
      if (!std::isfinite(ms) || ms < 0. || ms > 1e7) {
        throw std::invalid_argument(std::string("invalid stationary interval: ") + name);
      }
      return static_cast<int64_t>(std::llround(ms * 1e6));
    };
    sc.enabled = get_parameter("stationary.enabled").as_bool();
    sc.strict_radar_stop = get_parameter("stationary.strict_radar_stop").as_bool();
    sc.strict_stop_speed_mps = get_parameter("stationary.strict_stop_speed_mps").as_double();
    sc.strict_motion_speed_mps = get_parameter("stationary.strict_motion_speed_mps").as_double();
    if (sc.strict_radar_stop &&
        (!sc.enabled || (radar_research_role_ != "evidence_only" &&
                         radar_research_role_ != "evidence_and_vy"))) {
      throw std::invalid_argument("strict Radar stop requires evidence role and stationary.enabled");
    }
    const auto min_sources = get_parameter("stationary.min_stop_sources").as_int();
    if (min_sources < 0 || min_sources > std::numeric_limits<int>::max()) {
      throw std::invalid_argument("invalid stationary.min_stop_sources");
    }
    sc.min_stop_sources = static_cast<int>(min_sources);
    sc.enter_duration_ns = interval("stationary.enter_duration_ms");
    sc.static_enter_duration_ns = interval("stationary.static_enter_duration_ms");
    sc.imu_freshness_ns = interval("stationary.imu_freshness_ms");
    sc.wheel_freshness_ns = interval("stationary.wheel_freshness_ms");
    sc.kistler_freshness_ns = interval("stationary.kistler_freshness_ms");
    sc.lidar_freshness_ns = interval("stationary.lidar_freshness_ms");
    sc.radar_freshness_ns = interval("stationary.radar_freshness_ms");
    sc.radar_latency_ns = interval("stationary.radar_latency_ms");
    sc.enter_speed_mps = get_parameter("stationary.enter_speed_mps").as_double();
    sc.lidar_enter_speed_mps = get_parameter("stationary.lidar_enter_speed_mps").as_double();
    sc.lidar_exit_speed_mps = get_parameter("stationary.lidar_exit_speed_mps").as_double();
    sc.lidar_motion_window_ns = interval("stationary.lidar_motion_window_ms");
    const auto lidar_min_samples = get_parameter("stationary.lidar_motion_min_samples").as_int();
    if (lidar_min_samples < 2 || lidar_min_samples > std::numeric_limits<int>::max()) {
      throw std::invalid_argument("invalid stationary.lidar_motion_min_samples");
    }
    sc.lidar_motion_min_samples = static_cast<int>(lidar_min_samples);
    sc.exit_speed_mps = get_parameter("stationary.exit_speed_mps").as_double();
    sc.imu_enter_gyro_rad_s = get_parameter("stationary.imu_enter_gyro_rad_s").as_double();
    sc.imu_static_gyro_rad_s = get_parameter("stationary.imu_static_gyro_rad_s").as_double();
    sc.imu_exit_gyro_rad_s = get_parameter("stationary.imu_exit_gyro_rad_s").as_double();
    sc.imu_enter_accel_dev_mps2 =
        get_parameter("stationary.imu_enter_accel_dev_mps2").as_double();
    sc.imu_static_accel_dev_mps2 =
        get_parameter("stationary.imu_static_accel_dev_mps2").as_double();
    sc.imu_exit_accel_dev_mps2 = get_parameter("stationary.imu_exit_accel_dev_mps2").as_double();
    sc.zupt_stddev_mps = get_parameter("stationary.zupt_stddev_mps").as_double();
    sc.zupt_interval_ns = interval("stationary.zupt_interval_ms");
    sc.zupt_nis_limit = get_parameter("stationary.zupt_nis_limit").as_double();
    sc.static_noise_multiplier = get_parameter("stationary.static_noise_multiplier").as_double();
    sc.static_nis_limit = get_parameter("stationary.static_nis_limit").as_double();
    sc.lidar_isolation = get_parameter("stationary.lidar_isolation").as_bool();
    sc.ndt_horizontal_variance_scale =
        get_parameter("stationary.ndt_horizontal_variance_scale").as_double();
    sc.first_zupt_half_information =
        get_parameter("stationary.first_zupt_half_information").as_bool();
    sc.creep_ndt_lateral_variance_scale =
        get_parameter("stationary.creep_ndt_lateral_variance_scale").as_double();
    sc.soft_zupt = get_parameter("stationary.soft_zupt").as_bool();
    estimator_->configureStationary(sc);
    if (handoff_config.mode != RadarHandoffMode::Off &&
        !(directional_map && !sc.enabled && handoff_config.mode == RadarHandoffMode::Decoupled) &&
        (!sc.enabled || !sc.strict_radar_stop)) {
      throw std::invalid_argument("Radar handoff requires strict stationary stop");
    }
    if (sc.soft_zupt && handoff_config.mode != RadarHandoffMode::Decoupled) {
      throw std::invalid_argument("stationary.soft_zupt requires decoupled Radar handoff");
    }
    estimator_->configureHandoff(handoff_config);
    if (sc.enabled) {
      RCLCPP_INFO(get_logger(),
                  "Stationary detector enabled: min_sources=%d enter_ms=%.1f static_ms=%.1f "
                  "zupt_sigma=%.4f",
                  sc.min_stop_sources,
                  sc.enter_duration_ns * 1e-6,
                  sc.static_enter_duration_ns * 1e-6,
                  sc.zupt_stddev_mps);
    }
  }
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
  const auto pose_observation = get_parameter("lidar.pose_observation").as_string();
  if (pose_observation == "xyz_yaw") {
    lc.pose_observation = LidarObservationManager::PoseObservation::XyzYaw;
  } else if (pose_observation == "xyz_pitch_yaw") {
    lc.pose_observation = LidarObservationManager::PoseObservation::XyzPitchYaw;
  } else if (pose_observation == "xyz_roll_yaw") {
    lc.pose_observation = LidarObservationManager::PoseObservation::XyzRollYaw;
  } else if (pose_observation != "xyz_rpy") {
    throw std::invalid_argument("unknown lidar.pose_observation");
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
  lidar_adapter_.setHorizontalYawOnly(
      lc.pose_observation == LidarObservationManager::PoseObservation::XyzYaw);
  if (get_parameter("stationary.enabled").as_bool() &&
      get_parameter("stationary.lidar_isolation").as_bool() &&
      lc.mode != LidarObservationManager::Mode::LegacyFixed) {
    throw std::invalid_argument("stationary lidar isolation requires legacy_fixed lidar mode");
  }
  lidar_preserve_invalid_ = lc.mode != LidarObservationManager::Mode::LegacyFixed;
  if (get_parameter("lidar.diagnostics").as_bool()) {
    const auto diagnostics_topic = get_parameter("lidar.diagnostics_topic").as_string();
    if (diagnostics_topic.empty()) {
      throw std::invalid_argument("lidar.diagnostics_topic must be nonempty");
    }
    lidar_observation_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
        diagnostics_topic, 10);
    estimator_->setEventTraceEnabled(true);
  }
  {
    NdtStuckGateConfig gate_config;
    gate_config.enabled = get_parameter("lidar.stuck_gate.enabled").as_bool();
    gate_config.min_speed_mps = get_parameter("lidar.stuck_gate.min_speed_mps").as_double();
    gate_config.max_iterations = get_parameter("lidar.stuck_gate.max_iterations").as_double();
    gate_config.max_corr_xy_m = get_parameter("lidar.stuck_gate.max_corr_xy_m").as_double();
    const auto history_size = get_parameter("lidar.stuck_gate.history_size").as_int();
    const auto min_history = get_parameter("lidar.stuck_gate.min_history").as_int();
    if (history_size < 2 || history_size > 1000 || min_history < 2 || min_history > 1000) {
      throw std::invalid_argument("invalid lidar.stuck_gate history bounds");
    }
    gate_config.history_size = static_cast<size_t>(history_size);
    gate_config.min_history = static_cast<size_t>(min_history);
    gate_config.max_residual_m = get_parameter("lidar.stuck_gate.max_residual_m").as_double();
    std::string why;
    if (!gate_config.valid(why)) {
      throw std::invalid_argument(why);
    }
    ndt_gate_ = NdtStuckGate(gate_config);
    ndt_gate_enabled_ = gate_config.enabled;
    if (ndt_gate_enabled_) {
      const auto profile_dir = get_parameter("lidar.stuck_gate.profile_dir").as_string();
      if (profile_dir.empty()) {
        throw std::invalid_argument("lidar.stuck_gate.profile_dir must be nonempty when enabled");
      }
      const auto prefix = get_parameter("lidar.stuck_gate.profile_prefix").as_string();
      if (prefix.empty()) {
        throw std::invalid_argument("lidar.stuck_gate.profile_prefix must be nonempty");
      }
      const double wait_ms = get_parameter("lidar.stuck_gate.metadata_wait_ms").as_double();
      if (!std::isfinite(wait_ms) || wait_ms < 0.0 || wait_ms > 5000.0) {
        throw std::invalid_argument("lidar.stuck_gate.metadata_wait_ms must be in [0, 5000]");
      }
      ndt_metadata_wait_ms_ = wait_ms;
      const auto max_pending = get_parameter("lidar.stuck_gate.max_pending_scans").as_int();
      if (max_pending < 1 || max_pending > 256) {
        throw std::invalid_argument("lidar.stuck_gate.max_pending_scans must be in [1, 256]");
      }
      ndt_max_pending_scans_ = static_cast<size_t>(max_pending);
      const double retention_s = get_parameter("lidar.stuck_gate.retention_s").as_double();
      if (!std::isfinite(retention_s) || retention_s <= 0.0 || retention_s > 3600.0) {
        throw std::invalid_argument("lidar.stuck_gate.retention_s must be in (0, 3600]");
      }
      ndt_metadata_reader_ =
          std::make_unique<NdtProfileMetadataReader>(profile_dir, prefix, retention_s);
      RCLCPP_INFO(get_logger(),
                  "NDT stuck gate enabled: dir=%s min_speed=%.2f max_iter=%.1f max_corr=%.3f "
                  "history=%zu/%zu max_residual=%.3f wait_ms=%.1f",
                  profile_dir.c_str(), gate_config.min_speed_mps, gate_config.max_iterations,
                  gate_config.max_corr_xy_m, gate_config.min_history, gate_config.history_size,
                  gate_config.max_residual_m, wait_ms);
    }
  }
  formal_100hz_ = get_parameter("output.formal_100hz").as_bool();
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
  if (!estimator_->setModes(m, why)) {
    throw std::runtime_error(why);
  }
}

/** @brief Install atomic runtime mode validation for ROS parameter updates. */
void EskfNode::registerParameterCallback()
{
  simulation_time_ = get_parameter("use_sim_time").as_bool();
  parameter_cb_ = add_on_set_parameters_callback([](const std::vector<rclcpp::Parameter>& p) {
    for (const auto& x : p) {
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
    // Do not carry an unfused bundle across source/clock mode transactions.
    for (const auto& x : p) {
      const auto name = x.get_name();
      if (name == "use_lidar_pose" || name == "use_gnss" || name == "use_kistler" ||
          name == "use_wheel_fallback" || name == "use_legacy_wheel_twist" ||
          name == "use_sim_time") {
        pending_radar_.clear();
        resetLidarGateState();
        break;
      }
    }
    std::string reason;
    estimator_->setModes(m, reason);
  });
}

} // namespace eskf_localizer
