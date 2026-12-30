#include <stdexcept>
#include <cmath>
#include <cstdint>
#include <limits>
#include <functional>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>

#include "eskf_localizer/ros/eskf_node.hpp"

namespace eskf_localizer {
using std::placeholders::_1;

/** @brief Declare configurable topics, modes, timing and transform fallbacks. */
void EskfNode::declareParameters()
{
  // Old research launch files must not silently start a different experiment.
  for (const auto& entry : get_node_parameters_interface()->get_parameter_overrides()) {
    const auto& name = entry.first;
    if (name.rfind("research.", 0) == 0 || name.rfind("topics.output_candidate", 0) == 0 ||
        name == "output.mode") {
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
  declare_startup("radar.enabled", false);
  declare_startup("radar.lateral_stddev_mps", .1);
  declare_startup("radar.sync_tolerance_ms", 5.0);
  declare_startup("nhc.directional_sim_zero_bin", false);
  declare_startup("topics.wheel", std::string("/vehicle/eav26_bsu/wheels_speed"));
  declare_startup("topics.steering", std::string("/vehicle/eav26_bsu/psa_status"));
  declare_startup("topics.gnss", std::string("/vectornav/raw/gps"));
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
  // Canonical output switch. Archived launch files may still supply the
  // old name; resolve it once and reject contradictory configuration.
  const auto& overrides = get_node_parameters_interface()->get_parameter_overrides();
  const auto legacy_d = overrides.find("shadow.d_enabled");
  const bool legacy_enabled = legacy_d != overrides.end() && legacy_d->second.get<bool>();
  if (legacy_d != overrides.end()) {
    declare_startup("shadow.d_enabled", legacy_enabled);
  }
  declare_startup("output.continuous_enabled", legacy_enabled);
  if (legacy_d != overrides.end() &&
      get_parameter("output.continuous_enabled").as_bool() != legacy_enabled) {
    throw std::invalid_argument("conflicting output.continuous_enabled and shadow.d_enabled");
  }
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
  for (const auto& [key, value] : get_node_parameters_interface()->get_parameter_overrides()) {
    // Older parameter dumps include front-end transforms. Accept the keys
    // only for migration; a base_link observation never uses lidar TF.
    if (key == "extrinsics.lidar_front" || key == "extrinsics.lidar_left" ||
        key == "extrinsics.lidar_right") {
      declare_startup(key.c_str(), std::vector<double>{});
      continue;
    }
    // Old YAML remains loadable at its original fixed values; erased research
    // modes are rejected rather than silently substituting another algorithm.
    if (key == "lidar.mode" || key == "lidar.pose_observation") {
      const std::string expected = key == "lidar.mode" ? "legacy_fixed" : "xyz_rpy";
      if (value.get_type() != rclcpp::ParameterType::PARAMETER_STRING ||
          value.get<std::string>() != expected) {
        throw std::invalid_argument("retired LiDAR research parameter: " + key);
      }
      declare_startup(key.c_str(), expected);
      continue;
    }
    if (key == "kistler.reliability_first_low_speed") {
      if (value.get_type() != rclcpp::ParameterType::PARAMETER_BOOL || value.get<bool>()) {
        throw std::invalid_argument("retired low-speed Kistler research mode");
      }
      declare_startup(key.c_str(), false);
      continue;
    }
    if (key == "use_legacy_wheel_twist") {
      if (value.get_type() != rclcpp::ParameterType::PARAMETER_BOOL || value.get<bool>()) {
        throw std::invalid_argument("EAV25 wheel input retired; use EAV26 native wheel input");
      }
      declare_startup(key.c_str(), false);
      continue;
    }
    if (key == "topics.legacy_wheel_twist" || key == "topics.legacy_wheel_source") {
      if (value.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
        throw std::invalid_argument("invalid retired wheel topic setting");
      }
      // Respect old archived YAML schema without creating a subscription.
      declare_startup(key.c_str(), value.get<std::string>());
      continue;
    }
    if (!has_parameter(key) && key != "use_sim_time") {
      throw std::invalid_argument("Unknown ESKF parameter: " + key);
    }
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

  const bool d_enabled = get_parameter("output.continuous_enabled").as_bool();
  output_ = std::make_unique<OutputAdapter>(*this, imu_in_base_, d_enabled);
  handover_history_ = get_parameter("output.handover_history").as_bool();
  if ((d_enabled || handover_history_) && !get_parameter("output.formal_100hz").as_bool()) {
    throw std::invalid_argument(
        "Continuous output and handover history require output.formal_100hz");
  }
  if (d_enabled) {
    rear_output_ = std::make_unique<ContinuousRearOutput>(imu_in_base_);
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
  estimator_->configureDirectionalMap(true,
                                      get_parameter("nhc.directional_sim_zero_bin").as_bool());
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
  const auto kistler_variance = get_parameter("kistler.axis_variance_m2s2").as_double_array();
  if (kistler_variance.size() != 2 || !std::isfinite(kistler_variance[0]) ||
      !std::isfinite(kistler_variance[1]) || kistler_variance[0] <= 0. ||
      kistler_variance[1] <= 0.) {
    throw std::invalid_argument("kistler.axis_variance_m2s2 requires two positive finite values");
  }
  kistler_axis_variance_m2s2_ = {kistler_variance[0], kistler_variance[1]};
  const auto gnss_auto_region =
      get_parameter("gnss.auto_region.enabled").as_bool()
          ? std::optional<GnssAutoRegion>(
                GnssAutoRegion{get_parameter("gnss.auto_region.trajectory_id").as_double(),
                               get_parameter("gnss.auto_region.minimum_station_m").as_double(),
                               get_parameter("gnss.auto_region.maximum_station_m").as_double()})
          : std::nullopt;
  estimator_->configureGnssAutoRegion(gnss_auto_region);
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
        m.use_gnss = static_cast<int>(x.as_int()); // validated in the pre-set callback
      } else if (x.get_name() == "use_kistler") {
        m.use_kistler = x.as_bool();
      } else if (x.get_name() == "use_wheel_fallback") {
        m.use_wheel_fallback = x.as_bool();
      } else if (x.get_name() == "use_sim_time") {
        if (simulation_time_ != x.as_bool()) {
          requireRestart("CLOCK_DOMAIN_RESTART_REQUIRED");
        }
        simulation_time_ = x.as_bool();
      }
    }
    // Do not carry an unfused bundle across source/clock mode transactions.
    for (const auto& x : p) {
      const auto name = x.get_name();
      if (name == "use_lidar_pose" || name == "use_gnss" || name == "use_kistler" ||
          name == "use_wheel_fallback" || name == "use_sim_time") {
        pending_radar_.clear();
        break;
      }
    }
    std::string reason;
    const auto previous = estimator_->modes();
    if (estimator_->setModes(m, reason)) {
      const auto changed = std::chrono::steady_clock::now();
      if (previous.use_lidar_pose != m.use_lidar_pose) {
        lidar_mode_since_ = changed;
      }
      if (previous.use_gnss != m.use_gnss) {
        gnss_mode_since_ = changed;
      }
    }
  });
}

// All ordinary observations enter the same epoch-tagged queue. Keep the
// subscription declarations focused on topic, QoS and handler.
template <class Msg, class Handler>
typename rclcpp::Subscription<Msg>::SharedPtr EskfNode::subscribeQueued(const std::string& topic,
                                                                        const rclcpp::QoS& qos,
                                                                        Handler handler,
                                                                        const char* source,
                                                                        bool critical)
{
  return create_subscription<Msg>(
      topic, qos, [this, handler, source, critical](typename Msg::SharedPtr msg) {
        const auto epoch = input_epoch_.load(std::memory_order_acquire);
        enqueueInput(
            epoch,
            [this, handler, msg] { std::invoke(handler, this, msg); },
            false,
            source,
            critical);
      });
}

void EskfNode::createSubscriptions()
{
  for (const char* source :
       {"IMU_BOSCH", "IMU_VECTORNAV", "LIDAR", "GNSS", "KISTLER", "KISTLER_STATUS", "WHEEL"}) {
    estimator_->expectSource(source);
  }
  const auto topic = [this](const char* key) { return get_parameter(key).as_string(); };
  const auto sensor = rclcpp::SensorDataQoS();
  const auto reliable = rclcpp::QoS(10);
  const auto latched = rclcpp::QoS(1).reliable().transient_local();

  // Dedicated ordered IMU reception; depth covers scheduler bursts at 200 Hz.
  imu_receive_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions imu_options;
  imu_options.callback_group = imu_receive_group_;
  bosch_sub_ =
      create_subscription<sensor_msgs::msg::Imu>(topic("topics.bosch_imu"),
                                                 rclcpp::SensorDataQoS().keep_last(200),
                                                 std::bind(&EskfNode::receiveBosch, this, _1),
                                                 imu_options);
  vn_imu_sub_ = create_subscription<vectornav_msgs::msg::ImuGroup>(
      topic("topics.vectornav_imu"),
      rclcpp::SensorDataQoS().keep_last(100),
      std::bind(&EskfNode::receiveVectorNav, this, _1),
      imu_options);

  // Ordinary queued inputs share the default mutually-exclusive ROS group.
  lidar_sub_ = subscribeQueued<geometry_msgs::msg::PoseWithCovarianceStamped>(
      topic("topics.lidar_pose"), reliable, &EskfNode::onLidar, "LIDAR");
  const auto own_pose =
      get_node_topics_interface()->resolve_topic_name(topic("topics.pose_with_covariance"));
  if (own_pose == lidar_sub_->get_topic_name()) {
    throw std::invalid_argument("Map input cannot consume this node's posterior");
  }
  gnss_sub_ = subscribeQueued<vectornav_msgs::msg::GpsGroup>(
      topic("topics.gnss"), reliable, &EskfNode::onGnss, "GNSS");
  kistler_sub_ = subscribeQueued<eav25_bsu_msgs::msg::Kistler>(
      topic("topics.kistler"), sensor, &EskfNode::onKistler, "KISTLER");
  kistler_status_sub_ = subscribeQueued<eav25_bsu_msgs::msg::KistlerStatus>(
      topic("topics.kistler_status"), sensor, &EskfNode::onKistlerStatus, "KISTLER_STATUS");
  if (radar_enabled_) {
    estimator_->expectSource("RADAR");
    radar_tf_sub_ =
        subscribeQueued<tf2_msgs::msg::TFMessage>("/tf_static",
                                                  rclcpp::QoS(100).transient_local().reliable(),
                                                  &EskfNode::onRadarTransforms,
                                                  nullptr);
    for (size_t i = 0; i < RadarAdapter::frames.size(); ++i) {
      radar_subs_[i] = create_subscription<sensor_msgs::msg::PointCloud2>(
          std::string("/sensor/") + RadarAdapter::frames[i] + "/points",
          rclcpp::SensorDataQoS().keep_last(10),
          [this, i](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { receiveRadar(i, msg); });
    }
  }
  wheel_sub_ = subscribeQueued<eav26_bsu_msgs::msg::WheelSpeed>(
      topic("topics.wheel"), reliable, &EskfNode::onWheel, "WHEEL");
  steering_sub_ = subscribeQueued<eav26_bsu_msgs::msg::PsaStatus>(
      topic("topics.steering"), reliable, &EskfNode::onSteering, "STEERING");
  planner_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
      topic("topics.planner_s"), reliable, std::bind(&EskfNode::receivePlanner, this, _1));

  // Global-init inputs are latched and must not be evicted by ordinary inputs.
  init_sub_ = subscribeQueued<geometry_msgs::msg::PoseWithCovarianceStamped>(
      topic("topics.initial_pose"), latched, &EskfNode::onInitialPose, nullptr, true);
  global_init_final_pose_sub_ = subscribeQueued<geometry_msgs::msg::PoseStamped>(
      "/global_init/debug/final_pose", latched, &EskfNode::onGlobalInitFinalPose, nullptr, true);
}

void EskfNode::createServices()
{
  trigger_ = create_service<std_srvs::srv::SetBool>(
      "trigger_node", std::bind(&EskfNode::onTrigger, this, _1, std::placeholders::_2));
  mode_service_ = create_service<eskf_localizer::srv::SetSensorModes>(
      "set_sensor_modes", std::bind(&EskfNode::onSensorModes, this, _1, std::placeholders::_2));
  history_service_ = create_service<eskf_localizer::srv::GetHistoricalPose>(
      "get_historical_pose",
      std::bind(&EskfNode::onHistoricalPose, this, _1, std::placeholders::_2));
  relocalize_service_ = create_service<eskf_localizer::srv::Relocalize>(
      "relocalize",
      std::bind(&EskfNode::onRelocalize, this, _1, std::placeholders::_2),
      rclcpp::ServicesQoS(),
      compute_group_);
}

} // namespace eskf_localizer
