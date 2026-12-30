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
  declare_startup("radar.sync_tolerance_ms", 5.0);
  declare_startup("nhc.directional_sim_zero_bin", false);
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
  declare_startup("output.formal_100hz", true);
  declare_startup("shadow.d_enabled", false);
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
  declare_startup("gnss.auto_region.enabled", false);
  declare_startup("gnss.auto_region.trajectory_id", 0.0);
  declare_startup("gnss.auto_region.minimum_station_m", 0.0);
  declare_startup("gnss.auto_region.maximum_station_m", 0.0);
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
  for (const auto& [key, value] : get_node_parameters_interface()->get_parameter_overrides()) {
    if (!has_parameter(key) && key != "use_sim_time")
      throw std::invalid_argument("Unknown ESKF parameter: " + key);
  }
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
  if ((d_enabled || handover_history_) && !get_parameter("output.formal_100hz").as_bool()) {
    throw std::invalid_argument("Research outputs require output.formal_100hz");
  }
  if (d_enabled) {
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
  const bool directional_map = true;
  if(directional_map && (get_parameter("lidar.mode").as_string()!="legacy_fixed" ||
      get_parameter("lidar.pose_observation").as_string()!="xyz_rpy"))
    throw std::invalid_argument("directional map requires directional contact and legacy full 6D lidar");
  estimator_->configureDirectionalMap(directional_map,get_parameter("nhc.directional_sim_zero_bin").as_bool());
  RadarHandoffConfig handoff_config;
  handoff_config.mode = radar_enabled_ ? RadarHandoffMode::Decoupled : RadarHandoffMode::Off;
  handoff_config.conservative_variance = radar_lateral_stddev_ * radar_lateral_stddev_;
  handoff_config.strong_variance = .0025;
  if (!handoff_config.valid()) {
    throw std::invalid_argument("invalid Radar handoff configuration");
  }
  const double sync_ms = get_parameter("radar.sync_tolerance_ms").as_double();
  if (!std::isfinite(sync_ms) || sync_ms < 5.0 || sync_ms > 10.0) {
    throw std::invalid_argument("non-default Radar synchronization is research R0 only (5..10 ms)");
  }
  radar_sync_ns_ = static_cast<int64_t>(std::llround(sync_ms * 1e6));
  estimator_->configureRadar(radar_enabled_);
  if (radar_enabled_) {
    radar_adapter_ = std::make_unique<RadarAdapter>();
  }
  estimator_->configureRearModel(StateEstimator::RearModel::DirectionalContact);
  estimator_->configureHandoff(handoff_config);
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
        break;
      }
    }
    std::string reason;
    estimator_->setModes(m, reason);
  });
}

} // namespace eskf_localizer
