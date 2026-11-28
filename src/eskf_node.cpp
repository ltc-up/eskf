#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <cstdlib>
#include <cstdio>
#include <sstream>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <rcl_interfaces/msg/set_parameters_result.hpp>

#include "eskf_localizer/eskf_node.hpp"
#include "eskf_localizer/adapters/sensor_adapter.hpp"

namespace eskf_localizer {
using std::placeholders::_1;

namespace {

template<typename Derived>
std::string flatEigen(const Eigen::MatrixBase<Derived>& value)
{
  std::ostringstream out;
  out.precision(10);
  out << '[';
  for (Eigen::Index row = 0; row < value.rows(); ++row) {
    for (Eigen::Index col = 0; col < value.cols(); ++col) {
      if (row != 0 || col != 0) out << ',';
      out << value(row, col);
    }
  }
  out << ']';
  return out.str();
}

/// Existing source-comparison and freshness window, measured on sensor time.
constexpr int64_t kVelocityArbitrationWindowNs = 100000000LL;
/// Maximum lead an observation may wait for matching IMU coverage before retry.
constexpr int64_t kPendingImuCatchupNs = 25000000LL;
/// Bound pending updates so a permanently missing IMU interval cannot grow memory unbounded.
constexpr size_t kMaxPendingObservations = 200;
/// Limit synchronous backlog work inside the single-threaded IMU callback.
constexpr size_t kMaxPendingRetriesPerImu = 8;
constexpr auto kPendingRetryBudget = std::chrono::milliseconds(3);
/// A gap-deferred event is reconsidered only after the state frontier moves by one core interval.
constexpr int64_t kPendingGapRetryAdvanceNs = 25000000LL;
/// Frozen production Kistler/Wheel longitudinal selection boundary, m/s.
constexpr double kKistlerLowSpeedBoundaryMps = 1.0;
/// Existing fixed ENU origin used by the VectorNav position adapter, degrees/metres.
constexpr double kGnssOriginLatitudeDeg = 24.4710399;
constexpr double kGnssOriginLongitudeDeg = 54.605548;
constexpr double kGnssOriginAltitudeM = 0.0;
/// Existing diagnostic age at which a source is marked stale, seconds.
constexpr double kDiagnosticStaleAgeSeconds = 0.1;
/// IMU freshness window used for the sensor-health summary, nanoseconds.
constexpr int64_t kImuDiagnosticFreshnessNs = 25000000LL;
/// Legacy wheel output is only safe when it is close to both source and filter time.
constexpr int64_t kLegacyWheelTimeToleranceNs = 250000000LL;
/// Static relocalization requires current motion evidence; absent speed is never stationary.
constexpr int64_t kRelocalizationInputFreshnessNs = 100000000LL;
/// global_init publishes the pose only after BBS/NDT succeeds, with Header=publish time.
/// Five seconds allows callback/compute scheduling while rejecting an old transient-local latch.
constexpr int64_t kGlobalInitPoseFreshnessNs = 5000000000LL;
constexpr double kRelocalizationMaxSpeedMps = 0.2;
constexpr double kRelocalizationMaxGyroRadS = 0.05;
/// Existing selected-IMU timeout before the node reports its stream as lost.
constexpr int64_t kSelectedImuLostAfterNs = 3000000000LL;
/// Filter-health age of the last Replay-committed IMU, independent of source reception.
constexpr int64_t kCommittedImuDegradedAfterNs = 100000000LL;
/// Additional variance floor for wheel-derived velocity, (m/s)^2.
constexpr double kWheelObservationVarianceFloorM2S2 = 0.25;
/// Bounded receive-to-filter FIFO for all sensor and initialization events.
constexpr size_t kMaxQueuedInputs = 2048;
constexpr size_t kMaxInputsPerTick = 16;
constexpr auto kComputeTickBudget = std::chrono::milliseconds(3);

} // namespace

/** @brief Map internal tracking state to the stable ROS status string. */
static std::string stateName(TrackingState s)
{
  switch (s) {
  case TrackingState::UNINITIALIZED:
    return "UNINITIALIZED";
  case TrackingState::WAITING_IMU:
    return "WAITING_IMU";
  case TrackingState::INITIALIZED:
    return "INITIALIZED";
  case TrackingState::TRACKING:
    return "TRACKING";
  case TrackingState::DEGRADED:
    return "DEGRADED";
  case TrackingState::LOST:
    return "LOST";
  }
  return "UNKNOWN";
}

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

EskfNode::~EskfNode() = default;

/** @brief Declare configurable topics, modes, timing and transform fallbacks. */
void EskfNode::declareParameters()
{
  // Declare the public topic and mode contract first, followed by timing and
  // fixed sensor-transform defaults. YAML/launch overrides are applied by ROS.
  declare_parameter("topics.bosch_imu", std::string("/sensor/bosch/imu"));
  declare_parameter("topics.vectornav_imu", std::string("/vectornav/raw/imu"));
  declare_parameter("topics.kistler", std::string("/sensor/kistler/measurement"));
  declare_parameter("topics.kistler_status", std::string("/sensor/kistler/status"));
  declare_parameter("topics.wheel", std::string("/vehicle/eav26_bsu/wheels_speed"));
  declare_parameter("topics.legacy_wheel_twist", std::string("/localization/wheel_velocity"));
  declare_parameter("topics.legacy_wheel_source",
                    std::string("/flyeagle/a2rl/eav25_bsu/wheels_speed_01"));
  declare_parameter("topics.steering", std::string("/vehicle/eav26_bsu/psa_status"));
  declare_parameter("topics.gnss", std::string("/vectornav/raw/gps"));
  declare_parameter("research.gnss_time_shift_ms", 0.0);
  declare_parameter("research.gnss_shadow_only", false);
  declare_parameter("research.kistler_vy_enabled", true);
  declare_parameter("topics.lidar_pose", std::string("/localization/ndt_pose"));
  declare_parameter("topics.initial_pose", std::string("/initialpose3d"));
  declare_parameter("topics.planner_s", std::string("/flyeagle/a2rl/planner/reference_s_distance"));
  declare_parameter("topics.odom",
                    std::string("localization/pose_twist_fusion_filter/kinematic_state"));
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
  const double gnss_shift_ms = get_parameter("research.gnss_time_shift_ms").as_double();
  if (!std::isfinite(gnss_shift_ms) || std::abs(gnss_shift_ms) > 500.0) {
    throw std::runtime_error("research.gnss_time_shift_ms must be finite and within +/-500 ms");
  }
  gnss_time_shift_ns_ = static_cast<int64_t>(std::llround(gnss_shift_ms * 1e6));
  gnss_shadow_only_ = get_parameter("research.gnss_shadow_only").as_bool();
  research_kistler_vy_enabled_ = get_parameter("research.kistler_vy_enabled").as_bool();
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
  imu_input_ = std::make_unique<ImuInputManager>(imu_config);
  output_ = std::make_unique<OutputAdapter>(*this, imu_in_base_);
  replay_ = std::make_unique<DelayedReplay>(Estimate{},
                                            ImuSample{},
                                            noise_,
                                            imu_in_base_,
                                            antenna.translation() - imu.translation(),
                                            optical.translation() - imu.translation(),
                                            optical.rotation());
  SensorModes m;
  m.use_lidar_pose = get_parameter("use_lidar_pose").as_bool();
  m.use_gnss = get_parameter("use_gnss").as_int();
  m.use_kistler = get_parameter("use_kistler").as_bool();
  m.use_wheel_fallback = get_parameter("use_wheel_fallback").as_bool();
  use_legacy_wheel_twist_.store(get_parameter("use_legacy_wheel_twist").as_bool());
  std::string why;
  if (!modes_.set(m, why)) {
    throw std::runtime_error(why);
  }
}

/** @brief Install atomic runtime mode validation for ROS parameter updates. */
void EskfNode::registerParameterCallback()
{
  // Parameter callbacks validate source-mode changes before publishing them
  // to the thread-safe mode manager.
  parameter_cb_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& p) {
    auto m = modes_.get();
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
    result.successful = modes_.set(m, reason);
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
    health_.expectSource(source);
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
                                                   health_.recordReceived("IMU_BOSCH", std::chrono::steady_clock::now());
                                                   if (x->header.frame_id == "imu_bosch") {
                                                     enqueueImu(bosch_adapter_->bosch(*x), true);
                                                   } else {
                                                     const auto stamp = stampNs(x->header.stamp);
                                                     enqueueInput([this, stamp] {
                                                       std::lock_guard<std::mutex> lock(mutex_);
                                                       health_.record("IMU_BOSCH", false, stamp,
                                                                      "FRAME_INVALID");
                                                     }, false, nullptr);
                                                   }
                                                 },
                                                 imu_options);
  vn_imu_sub_ = create_subscription<vectornav_msgs::msg::ImuGroup>(
      get_parameter("topics.vectornav_imu").as_string(),
      rclcpp::SensorDataQoS().keep_last(100),
      [this](vectornav_msgs::msg::ImuGroup::SharedPtr x) {
        health_.recordReceived("IMU_VECTORNAV", std::chrono::steady_clock::now());
        if (x->header.frame_id == "vectornav") {
          enqueueImu(vectornav_adapter_->vectorNav(*x), false);
        } else {
          const auto stamp = stampNs(x->header.stamp);
          enqueueInput([this, stamp] {
            std::lock_guard<std::mutex> lock(mutex_);
            health_.record("IMU_VECTORNAV", false, stamp, "FRAME_INVALID");
          }, false, nullptr);
        }
      },
      imu_options);
  lidar_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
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
          kistler_good_ = x->stst == 0;
          kistler_status_ns_ = stampNs(x->header.stamp);
          velocity_adapter_.setStatus(kistler_status_ns_, x->stst);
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
          if (active_) RCLCPP_INFO(get_logger(), "ESKF publication disabled; filtering continues");
          active_ = false;
          output_->setPublishingEnabled(false);
          res->success = true;
          res->message = "publication disabled; filtering continues";
          return;
        }
        if (!init_.ready()) {
          active_ = false;
          output_->setPublishingEnabled(false);
          res->success = false;
          res->message = "activation rejected: filter is not initialized";
          return;
        }
        const auto now_ns = now().nanoseconds();
        const auto steady_now = std::chrono::steady_clock::now();
        const bool sim_paused = updateSimulationClockState(now_ns, steady_now);
        const auto state = trackingState(now_ns);
        const auto modes = modes_.get();
        const bool gnss_health_enabled = modes.use_gnss == 1 ||
            (modes.use_gnss == 2 && modes_.gnssEnabled(planner_traj_, planner_s_, true));
        const int64_t imu_age_ns = last_imu_.stamp_ns > 0 ? now_ns - last_imu_.stamp_ns
                                                           : std::numeric_limits<int64_t>::max();
        const bool imu_header_fresh = imu_age_ns >= -25000000LL &&
            imu_age_ns <= kCommittedImuDegradedAfterNs;
        const bool imu_steady_fresh =
            last_selected_imu_steady_.time_since_epoch().count() > 0 &&
            steady_now - last_selected_imu_steady_ <=
                std::chrono::nanoseconds(kCommittedImuDegradedAfterNs);
        const bool imu_fresh = have_imu_ && last_imu_.stamp_ns > 0 &&
            last_imu_.omega.allFinite() && last_imu_.force.allFinite() &&
            (imu_steady_fresh || (sim_paused && imu_header_fresh));
        const auto& velocity_sources = health_.sources();
        const auto fused_velocity_fresh = [&](const char* name, bool enabled) {
          if (!enabled) return false;
          const auto it = velocity_sources.find(name);
          return it != velocity_sources.end() && it->second.last_good_ns > 0 &&
              now_ns - it->second.last_good_ns >= -25000000LL &&
              now_ns - it->second.last_good_ns <= kVelocityArbitrationWindowNs;
        };
        // Activation requires a velocity event that passed DelayedReplay, not
        // merely a valid message selected by the source arbiter.
        const bool velocity_fresh = fused_velocity_fresh(
            "KISTLER_VX", modes.use_kistler) || fused_velocity_fresh(
            "WHEEL_VX", modes.use_wheel_fallback);
        const auto& estimate = replay_->current();
        const bool filter_time_fresh = estimate.x.stamp_ns > 0 &&
            std::abs(now_ns - estimate.x.stamp_ns) <= kCommittedImuDegradedAfterNs;
        const bool filter_finite = filter_time_fresh && estimate.x.p.allFinite() &&
            estimate.x.v.allFinite() && estimate.x.R.allFinite() && estimate.x.bg.allFinite() &&
            estimate.x.ba.allFinite() && estimate.P.allFinite() &&
            estimate.P.diagonal().minCoeff() >= 0.0 &&
            (estimate.x.R.transpose() * estimate.x.R - Eigen::Matrix3d::Identity()).norm() < 1e-3 &&
            std::abs(estimate.x.R.determinant() - 1.0) < 1e-3;
        const bool state_allowed = state == TrackingState::INITIALIZED ||
            state == TrackingState::TRACKING;
        if (!imu_fresh || !velocity_fresh || !filter_finite || !state_allowed) {
          active_ = false;
          output_->setPublishingEnabled(false);
          res->success = false;
          std::ostringstream reason;
          reason << "activation rejected: state=" << stateName(state)
                 << " imu=" << (imu_fresh ? "fresh" : "stale_or_missing")
                 << " velocity=" << (velocity_fresh ? "fresh" : "stale_or_missing")
                 << " filter=" << (filter_finite ? "valid" : "invalid_or_time_misaligned")
                 << " sim_clock=" << (sim_paused ? "paused" : "advancing");
          if (!velocity_fresh) {
            const auto source_reason = [this](const char* name) {
              const auto it = health_.sources().find(name);
              return it == health_.sources().end() || it->second.last_reason.empty()
                  ? std::string("no_accepted_sample") : it->second.last_reason;
            };
            reason << " vx_source=none"
                   << " kistler=" << source_reason("KISTLER_VX")
                   << " wheel=" << source_reason("WHEEL_VX");
          }
          if (!state_allowed) {
            const auto committed_ns = replay_->currentImu().stamp_ns;
            const auto source_reason = [this](const char* name) {
              const auto it = health_.sources().find(name);
              if (it == health_.sources().end()) return std::string("NOT_SEEN");
              return it->second.last_reason.empty() ? std::string("NO_RESULT")
                                                     : it->second.last_reason;
            };
            const auto source_age_ms = [this, now_ns](const char* name) {
              const auto it = health_.sources().find(name);
              return it == health_.sources().end() || it->second.last_good_ns <= 0
                  ? -1.0 : (now_ns - it->second.last_good_ns) * 1e-6;
            };
            reason << " committed_imu_age_ms="
                   << (committed_ns > 0 ? (now_ns - committed_ns) * 1e-6 : -1.0)
                   << " first_position="
                   << (health_.hasAcceptedPosition(modes.use_lidar_pose, gnss_health_enabled)
                           ? "seen" : "waiting_for_seed_loop");
            if (state == TrackingState::DEGRADED || state == TrackingState::LOST) {
              reason << " sources={KISTLER_VX:" << source_reason("KISTLER_VX")
                     << '@' << source_age_ms("KISTLER_VX") << "ms,WHEEL_VX:"
                     << source_reason("WHEEL_VX") << '@' << source_age_ms("WHEEL_VX")
                     << "ms,LIDAR:" << source_reason("LIDAR") << '@'
                     << source_age_ms("LIDAR") << "ms,GNSS:" << source_reason("GNSS")
                     << '@' << source_age_ms("GNSS") << "ms}";
            }
          }
          res->message = reason.str();
          return;
        }
        if (!active_) {
          active_since_steady_ = steady_now;
          active_since_ros_ns_ = now_ns;
          const auto activation_state = stateName(state);
          RCLCPP_INFO(get_logger(), "ESKF publication activated state=%s", activation_state.c_str());
        }
        active_ = true;
        output_->setPublishingEnabled(true);
        output_->publishEstimate(replay_->current(), replay_->currentImu());
        res->success = true;
        res->message = std::string("publication enabled; startup state ") + stateName(state);
      });
  mode_service_ = create_service<eskf_localizer::srv::SetSensorModes>(
      "set_sensor_modes",
      [this](const std::shared_ptr<eskf_localizer::srv::SetSensorModes::Request> req,
             std::shared_ptr<eskf_localizer::srv::SetSensorModes::Response> res) {
        auto m = modes_.get();
        const auto old_modes = m;
        m.use_lidar_pose = req->use_lidar_pose;
        m.use_gnss = req->use_gnss;
        res->success = modes_.set(m, res->message);
        {
          std::lock_guard<std::mutex> l(mutex_);
          res->current_state = stateName(trackingState(now().nanoseconds()));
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
        if (!init_.ready() || !replay_->at(stamp, e)) {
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
  status_timer_ =
      create_wall_timer(std::chrono::milliseconds(100), std::bind(&EskfNode::publishStatus, this));
}

/**
 * @brief Initialize replay exactly once after both the accepted pose and selected IMU exist.
 * @note The state is formed at the IMU reference point using the cached base lever arm.
 */
void EskfNode::tryInitialize()
{
  if (!replay_ || !init_.ready() || !have_imu_) {
    return;
  }
  if (replay_->current().x.stamp_ns != 0) {
    return;
  }
  Estimate e = init_.initial(imu_in_base_);
  last_imu_.stamp_ns = e.x.stamp_ns;
  replay_->reset(e, last_imu_);
  init_.setState(TrackingState::INITIALIZED);
  health_.record("INITIALIZATION", true, e.x.stamp_ns, "INITIALIZED");
  RCLCPP_INFO(get_logger(), "ESKF_INITIALIZED stamp_ns=%ld", static_cast<long>(e.x.stamp_ns));
}

/**
 * @brief Reset from a fresh global_init pose while valid sensors confirm the vehicle is stopped.
 * @note Caller holds mutex_. Biases and covariance return to the established initial values;
 *       event IDs remain monotonic while replay identities and pending observations are cleared.
 */
bool EskfNode::resetToPose(const geometry_msgs::msg::PoseWithCovarianceStamped& message,
                           bool stationary_confirmed,
                           std::string& reason)
{
  if (message.header.frame_id != "map") {
    reason = "FRAME_ID_NOT_MAP";
    return false;
  }
  if (!init_.ready() || !replay_) {
    reason = "FILTER_NOT_INITIALIZED";
    return false;
  }

  if (!stationary_confirmed) {
    reason = "STATIONARY_CONFIRMATION_REQUIRED";
    return false;
  }

  const int64_t now_ns = now().nanoseconds();
  std::optional<ImuSample> recovery_imu;
  const auto steady_now = std::chrono::steady_clock::now();
  const bool selected_imu_recent = last_selected_imu_steady_.time_since_epoch().count() > 0 &&
      steady_now - last_selected_imu_steady_ <=
          std::chrono::nanoseconds(kRelocalizationInputFreshnessNs);
  if (have_imu_ && selected_imu_recent && last_imu_.stamp_ns > 0 &&
      last_imu_.omega.allFinite() && last_imu_.force.allFinite()) {
    recovery_imu = last_imu_;
  }
  if (!recovery_imu) {
    RCLCPP_WARN(get_logger(),
                "Static reinitialization has no recently processed real IMU: have=%d age_ms=%.1f",
                have_imu_,
                last_selected_imu_steady_.time_since_epoch().count() > 0
                    ? std::chrono::duration<double, std::milli>(
                          steady_now - last_selected_imu_steady_).count()
                    : -1.0);
    reason = "NO_FRESH_VALID_IMU";
    return false;
  }
  const bool selected_speed_recent = have_velocity_ && last_velocity_stamp_ns_ > 0 &&
      last_velocity_steady_.time_since_epoch().count() > 0 &&
      steady_now - last_velocity_steady_ <=
          std::chrono::nanoseconds(kRelocalizationInputFreshnessNs);
  if (!selected_speed_recent ||
      std::abs(last_velocity_stamp_ns_ - recovery_imu->stamp_ns) >
          kRelocalizationInputFreshnessNs) {
    reason = "NO_FRESH_VALID_PLANAR_SPEED";
    return false;
  }
  // The selected vx is the same mutually-exclusive Kistler/Wheel result used by
  // normal fusion. A fresh valid Kistler vy adds a lateral motion veto; when it
  // is unavailable, the valid longitudinal wheel observation remains evidence
  // in its own axis and is never synthesized from a missing source.
  const bool lateral_recent = have_lateral_ && last_kistler_ns_ > 0 &&
      std::abs(last_kistler_ns_ - recovery_imu->stamp_ns) <=
          kRelocalizationInputFreshnessNs;
  const bool longitudinal_motion =
      std::abs(last_velocity_.x()) > kRelocalizationMaxSpeedMps;
  const bool lateral_motion = lateral_recent &&
      std::abs(last_velocity_.y()) > kRelocalizationMaxSpeedMps;
  if (longitudinal_motion || lateral_motion ||
      recovery_imu->omega.norm() > kRelocalizationMaxGyroRadS) {
    reason = "MOTION_DETECTED";
    return false;
  }

  const int64_t pose_stamp_ns = stampNs(message.header.stamp);
  const int64_t committed_stamp_ns = replay_->current().x.stamp_ns;
  const bool filter_lost = trackingState(now_ns) == TrackingState::LOST;
  if (pose_stamp_ns <= 0 || pose_stamp_ns > now_ns ||
      now_ns - pose_stamp_ns > kGlobalInitPoseFreshnessNs ||
      pose_stamp_ns <= last_relocalized_pose_ns_ ||
      (filter_lost && recovery_imu->stamp_ns <= committed_stamp_ns)) {
    reason = "INITIALIZATION_RESULT_STALE_OR_NOT_NEW";
    return false;
  }
  if (last_global_init_scan_ns_ <= last_used_global_init_scan_ns_ ||
      last_global_init_scan_ns_ <= 0 || last_global_init_scan_ns_ > pose_stamp_ns ||
      pose_stamp_ns - last_global_init_scan_ns_ > kGlobalInitPoseFreshnessNs) {
    reason = "NO_NEW_GLOBAL_INIT_SCAN_RESULT";
    return false;
  }
  if (stationary_since_ns_ <= 0 ||
      stationary_since_ns_ > last_global_init_scan_ns_ + kRelocalizationInputFreshnessNs ||
      recovery_imu->stamp_ns < pose_stamp_ns - kRelocalizationInputFreshnessNs ||
      last_velocity_stamp_ns_ < pose_stamp_ns - kRelocalizationInputFreshnessNs) {
    reason = "NOT_STATIONARY_FROM_SCAN_TO_COMMIT";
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
  const auto& position = message.pose.pose.position;
  if (!std::isfinite(position.x) || !std::isfinite(position.y) ||
      !std::isfinite(position.z)) {
    reason = "INVALID_POSITION";
    return false;
  }

  // Reinitialization uses the same nominal-state convention as first startup. The
  // fixed initial covariance is intentional; the incoming pose covariance is not
  // substituted for the frozen ESKF initialization model. Keep the original pose
  // Header for provenance/freshness checks, but anchor the new filter epoch only
  // to the selected, fresh sensor sample. Static motion evidence bounds the pose
  // validity; no old committed frontier or 25 ms pose/IMU alignment is required.
  last_imu_ = *recovery_imu;
  have_imu_ = true;
  init_.setImu(last_imu_);
  init_.setPose(Eigen::Vector3d(position.x, position.y, position.z),
                orientation.toRotationMatrix(),
                pose_stamp_ns);
  Estimate estimate = init_.initial(imu_in_base_);
  estimate.x.stamp_ns = last_imu_.stamp_ns;
  replay_->reset(estimate, last_imu_);
  imu_input_->confirmCommitted(last_imu_.stamp_ns);
  last_relocalized_pose_ns_ = pose_stamp_ns;
  last_used_global_init_scan_ns_ = last_global_init_scan_ns_;
  // Inputs received before this explicit relocation belong to the old state
  // epoch. Do not let the compute timer apply them after the reset.
  {
    std::lock_guard<std::mutex> queue_lock(imu_queue_mutex_);
    input_epoch_.fetch_add(1, std::memory_order_release);
    imu_queue_.clear();
  }
  pending_observations_.clear();
  pending_optical_x_.clear();
  pending_wheel_.reset();
  have_velocity_ = false;
  have_lateral_ = false;
  kistler_good_ = false;
  kistler_status_ns_ = 0;
  last_kistler_ns_ = 0;
  last_kistler_steady_ = {};
  last_wheel_ns_ = 0;
  last_kistler_vx_ = 0.0;
  last_wheel_speed_m_s_ = std::numeric_limits<double>::quiet_NaN();
  last_velocity_.setZero();
  last_velocity_stamp_ns_ = 0;
  last_velocity_steady_ = {};
  last_velocity_from_wheel_ = false;
  last_wheel_selected_ns_ = 0;
  last_fused_kistler_vy_stamp_ns_ = 0;
  last_lidar_fused_stamp_ns_ = 0;
  last_lidar_fused_covariance_.setZero();
  last_lidar_fused_nis_ = std::numeric_limits<double>::quiet_NaN();
  health_.resetFreshness();
  health_.record("INITIALIZATION", true, estimate.x.stamp_ns, "RELOCALIZED");
  if (active_) {
    active_since_steady_ = std::chrono::steady_clock::now();
    active_since_ros_ns_ = now().nanoseconds();
  }
  init_.setState(TrackingState::INITIALIZED);

  // The state epoch is stamped at the fresh real IMU time; the pose Header remains
  // unchanged and is used only to establish that this is a new global_init result.
  output_->publishEstimate(estimate, last_imu_);
  reason = "RELOCALIZED";
  RCLCPP_WARN(get_logger(),
              "ESKF_RELOCALIZED pose_header_ns=%ld epoch_imu_ns=%ld pending_cleared=1",
              static_cast<long>(pose_stamp_ns),
              static_cast<long>(estimate.x.stamp_ns));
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
TrackingState EskfNode::trackingState(int64_t now_ns) const
{
  const auto severity = [](TrackingState state) {
    switch (state) {
      case TrackingState::UNINITIALIZED: return 5;
      case TrackingState::WAITING_IMU: return 4;
      case TrackingState::LOST: return 3;
      case TrackingState::DEGRADED: return 2;
      case TrackingState::INITIALIZED: return 1;
      case TrackingState::TRACKING: return 0;
    }
    return 5;
  };
  const auto modes = modes_.get();
  const bool gnss_health_enabled = modes.use_gnss == 1 ||
      (modes.use_gnss == 2 && modes_.gnssEnabled(planner_traj_, planner_s_, true));
  const bool use_sim_time = get_parameter("use_sim_time").as_bool();
  const auto active_elapsed = use_sim_time && active_since_ros_ns_ > 0
      ? std::max<int64_t>(0, now_ns - active_since_ros_ns_)
      : active_since_steady_.time_since_epoch().count() > 0
      ? std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - active_since_steady_).count()
      : 0LL;
  const auto observation_state = health_.state(
      now_ns, init_.ready(), modes.use_lidar_pose, gnss_health_enabled,
      active_, active_elapsed);
  if (!init_.ready()) {
    return observation_state;
  }
  TrackingState propagation_state = TrackingState::TRACKING;
  const int64_t committed_imu_ns = replay_->currentImu().stamp_ns;
  if (committed_imu_ns <= 0 ||
      now_ns - committed_imu_ns > kSelectedImuLostAfterNs) {
    propagation_state = TrackingState::LOST;
  } else if (imu_input_->bothUnavailable(now_ns) ||
      now_ns - committed_imu_ns > kCommittedImuDegradedAfterNs) {
    propagation_state = TrackingState::DEGRADED;
  }
  TrackingState velocity_state = TrackingState::TRACKING;
  const auto& sources = health_.sources();
  const auto fresh_velocity = [&sources, now_ns](const char* name) {
    const auto it = sources.find(name);
    return it != sources.end() && it->second.last_good_ns > 0 &&
           now_ns - it->second.last_good_ns >= -25000000LL &&
           now_ns - it->second.last_good_ns <=
               kVelocityArbitrationWindowNs;
  };
  if (!fresh_velocity("KISTLER_VX") && !fresh_velocity("WHEEL_VX")) {
    const auto age_ns = [&sources, now_ns](const char* name) {
      const auto it = sources.find(name);
      return it == sources.end() || it->second.last_good_ns <= 0
                 ? std::numeric_limits<int64_t>::max()
                 : std::max<int64_t>(0, now_ns - it->second.last_good_ns);
    };
    const auto age = std::min(age_ns("KISTLER_VX"), age_ns("WHEEL_VX"));
    velocity_state = age > kSelectedImuLostAfterNs ? TrackingState::LOST
                                                   : TrackingState::DEGRADED;
  }
  // Preserve the most severe independent fault. A fresh velocity sample must
  // never hide stale LiDAR/GNSS, and a stale velocity must not downgrade LOST.
  TrackingState aggregate = observation_state;
  if (severity(propagation_state) > severity(aggregate)) aggregate = propagation_state;
  if (severity(velocity_state) > severity(aggregate)) aggregate = velocity_state;
  return aggregate;
}

/** @brief Distinguish a paused simulated clock from a real sensor outage. */
bool EskfNode::updateSimulationClockState(
    int64_t now_ns, std::chrono::steady_clock::time_point steady_now)
{
  if (!get_parameter("use_sim_time").as_bool() || now_ns <= 0) {
    last_clock_ros_ns_ = 0;
    last_clock_advance_steady_ = {};
    simulation_clock_paused_ = false;
    return false;
  }
  if (last_clock_ros_ns_ == 0 || now_ns != last_clock_ros_ns_) {
    last_clock_ros_ns_ = now_ns;
    last_clock_advance_steady_ = steady_now;
    simulation_clock_paused_ = false;
  } else if (last_clock_advance_steady_.time_since_epoch().count() > 0) {
    simulation_clock_paused_ = steady_now - last_clock_advance_steady_ >=
        std::chrono::milliseconds(200);
  }
  return simulation_clock_paused_;
}

/**
 * @brief Submit an event or retain it while Header-time IMU history catches up.
 * @param e Core event carrying sensor acquisition time and unique node event ID.
 * @param source Diagnostic channel name; Kistler axis splits remain distinct events.
 */
void EskfNode::traceLidarReplay(const SensorEvent& e,
                                const ReplayResult& r,
                                const Estimate& prior,
                                const Estimate& posterior,
                                int64_t frontier_before_ns,
                                double replay_elapsed_ms)
{
  if (std::getenv("I6_TRACE_LIDAR") == nullptr) return;
  Vector15 correction = Vector15::Zero();
  correction.segment<3>(0) = posterior.x.p - prior.x.p;
  correction.segment<3>(3) = posterior.x.v - prior.x.v;
  correction.segment<3>(6) = so3Log(prior.x.R.transpose() * posterior.x.R);
  correction.segment<3>(9) = posterior.x.bg - prior.x.bg;
  correction.segment<3>(12) = posterior.x.ba - prior.x.ba;
  std::string residual = "[]", r_matrix = "[]", s_matrix = "[]", gain = "[]";
  if (const auto* measurement = std::get_if<LidarPoseMeasurement>(&e.data)) {
    const auto observation = LidarPoseObservation(imu_in_base_).linearize(prior.x, *measurement);
    residual = flatEigen(observation.residual);
    r_matrix = flatEigen(observation.R);
    if (r.update.innovation_covariance.rows() == observation.residual.size()) {
      s_matrix = flatEigen(r.update.innovation_covariance);
      Eigen::LDLT<Eigen::MatrixXd> factor(r.update.innovation_covariance);
      if (factor.info() == Eigen::Success) {
        gain = flatEigen(factor.solve(observation.H * prior.P).transpose());
      }
    }
  }
  RCLCPP_INFO(get_logger(),
              "I6_LIDAR_TRACE stamp_ns=%ld event_id=%lu result=%s replayed=%zu "
              "replay_ms=%.6f frontier_delay_ms=%.3f prior_p=%s prior_v=%s prior_yaw=%.9f "
              "prior_Pdiag=%s innovation=%s R=%s S=%s NIS=%.9g limit=%.9g K=%s "
              "correction15=%s posterior_Pdiag=%s",
              static_cast<long>(e.stamp_ns), static_cast<unsigned long>(e.id),
              r.reason.c_str(), r.replayed, replay_elapsed_ms,
              (frontier_before_ns - e.stamp_ns) * 1e-6,
              flatEigen(prior.x.p).c_str(), flatEigen(prior.x.v).c_str(),
              so3Log(prior.x.R).z(), flatEigen(prior.P.diagonal()).c_str(),
              residual.c_str(), r_matrix.c_str(), s_matrix.c_str(), r.update.nis,
              r.update.nis_limit, gain.c_str(), flatEigen(correction).c_str(),
              flatEigen(posterior.P.diagonal()).c_str());
}

/** @brief Trace Kistler's event-time update and its replay effect for axis ablations. */
void EskfNode::traceKistlerReplay(const SensorEvent& e,
                                  const ReplayResult& r,
                                  const Estimate& prior,
                                  const Estimate& posterior,
                                  const Estimate& frontier_before,
                                  const Estimate& frontier_after,
                                  int64_t frontier_before_ns,
                                  double replay_elapsed_ms)
{
  if (std::getenv("I6_TRACE_KISTLER") == nullptr) return;
  const auto& z = std::get<OpticalVelocityMeasurement>(e.data);
  Vector15 event_correction = Vector15::Zero();
  event_correction.segment<3>(0) = posterior.x.p - prior.x.p;
  event_correction.segment<3>(3) = posterior.x.v - prior.x.v;
  event_correction.segment<3>(6) = so3Log(prior.x.R.transpose() * posterior.x.R);
  event_correction.segment<3>(9) = posterior.x.bg - prior.x.bg;
  event_correction.segment<3>(12) = posterior.x.ba - prior.x.ba;
  Vector15 frontier_correction = Vector15::Zero();
  frontier_correction.segment<3>(0) = frontier_after.x.p - frontier_before.x.p;
  frontier_correction.segment<3>(3) = frontier_after.x.v - frontier_before.x.v;
  frontier_correction.segment<3>(6) = so3Log(frontier_before.x.R.transpose() * frontier_after.x.R);
  frontier_correction.segment<3>(9) = frontier_after.x.bg - frontier_before.x.bg;
  frontier_correction.segment<3>(12) = frontier_after.x.ba - frontier_before.x.ba;
  const auto& optical_extrinsic = extrinsics_->get("kistler");
  const auto& imu_extrinsic = extrinsics_->get("imu_bosch");
  const OpticalVelocityObservation model(
      optical_extrinsic.T_base_sensor.translation() - imu_extrinsic.T_base_sensor.translation(),
      optical_extrinsic.T_base_sensor.rotation());
  const auto observation = model.linearize(prior.x, last_imu_.omega, z);
  std::string gain = "[]";
  if (r.update.innovation_covariance.rows() == observation.residual.size()) {
    Eigen::LDLT<Eigen::MatrixXd> factor(r.update.innovation_covariance);
    if (factor.info() == Eigen::Success) {
      gain = flatEigen(factor.solve(observation.H * prior.P).transpose());
    }
  }
  RCLCPP_INFO(get_logger(),
              "I6_KISTLER_TRACE stamp_ns=%ld event_id=%lu use_x=%d use_y=%d z=[%.9g %.9g] "
              "result=%s replayed=%zu replay_ms=%.6f frontier_delay_ms=%.3f "
              "prior_p=%s prior_v=%s prior_yaw=%.9f prior_Pdiag=%s innovation=%s R=%s S=%s "
              "NIS=%.9g limit=%.9g K=%s event_correction15=%s posterior_Pdiag=%s "
              "frontier_before_ns=%ld frontier_before_p=%s frontier_after_p=%s "
              "frontier_correction15=%s",
              static_cast<long>(e.stamp_ns), static_cast<unsigned long>(e.id),
              z.use_x ? 1 : 0, z.use_y ? 1 : 0, z.xy.x(), z.xy.y(), r.reason.c_str(),
              r.replayed, replay_elapsed_ms, (frontier_before_ns - e.stamp_ns) * 1e-6,
              flatEigen(prior.x.p).c_str(), flatEigen(prior.x.v).c_str(),
              so3Log(prior.x.R).z(), flatEigen(prior.P.diagonal()).c_str(),
              flatEigen(r.update.innovation).c_str(), flatEigen(r.update.measurement_covariance).c_str(),
              flatEigen(r.update.innovation_covariance).c_str(), r.update.nis,
              r.update.nis_limit, gain.c_str(), flatEigen(event_correction).c_str(),
              flatEigen(posterior.P.diagonal()).c_str(),
              static_cast<long>(frontier_before.x.stamp_ns), flatEigen(frontier_before.x.p).c_str(),
              flatEigen(frontier_after.x.p).c_str(), flatEigen(frontier_correction).c_str());
}

bool EskfNode::addEvent(const SensorEvent& e, const std::string& source)
{
  if (!init_.ready()) {
    return false;
  }
  Estimate lidar_prior;
  const bool have_lidar_prior = source == "LIDAR" && replay_->at(e.stamp_ns, lidar_prior);
  Estimate kistler_prior;
  const bool have_kistler_prior = source == "KISTLER" && replay_->at(e.stamp_ns, kistler_prior);
  const int64_t frontier_before_ns = replay_->current().x.stamp_ns;
  const Estimate frontier_before = source == "KISTLER" ? replay_->current() : Estimate{};
  const Estimate before = source == "GNSS" ? replay_->current() : Estimate{};
  const auto replay_begin = std::chrono::steady_clock::now();
  const auto r = replay_->ingest(e);
  const double replay_elapsed_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - replay_begin)
          .count();
  if (source == "LIDAR" && have_lidar_prior) {
    Estimate lidar_posterior;
    if (replay_->at(e.stamp_ns, lidar_posterior)) {
      traceLidarReplay(e, r, lidar_prior, lidar_posterior, frontier_before_ns,
                       replay_elapsed_ms);
    }
  }
  if (source == "KISTLER" && have_kistler_prior) {
    Estimate kistler_posterior;
    if (replay_->at(e.stamp_ns, kistler_posterior)) {
      traceKistlerReplay(e, r, kistler_prior, kistler_posterior, frontier_before,
                         replay_->current(), frontier_before_ns, replay_elapsed_ms);
    }
  }
  if (replay_elapsed_ms > max_replay_elapsed_ms_window_) {
    max_replay_elapsed_ms_window_ = replay_elapsed_ms;
    max_replay_source_window_ = source;
    max_replay_event_id_window_ = e.id;
    max_replay_event_count_window_ = r.replayed;
  }
  if (source != "IMU" && (r.reason == "DEFERRED_IMU_GAP" || r.reason == "FORWARD_HORIZON")) {
    // A duplicate callback may retry the same source/Header pair while replay
    // is still waiting for IMU coverage; keep only one deferred copy.
    const bool duplicate = std::any_of(
        pending_observations_.begin(), pending_observations_.end(), [&](const auto& pending) {
          if (pending.event.stamp_ns != e.stamp_ns ||
              pending.event.data.index() != e.data.index() || pending.source != source) {
            return false;
          }
          const auto* previous = std::get_if<OpticalVelocityMeasurement>(&pending.event.data);
          const auto* incoming = std::get_if<OpticalVelocityMeasurement>(&e.data);
          return !previous ||
                 (previous->use_x == incoming->use_x && previous->use_y == incoming->use_y);
        });
    if (!duplicate) {
      pending_observations_.push_back({e, source});
      if (source == "LIDAR") {
        ++lidar_deferred_window_;
        RCLCPP_DEBUG(get_logger(),
                     "LIDAR_TRACE event_id=%lu stamp_ns=%ld stage=DEFERRED reason=%s pending=%zu",
                    static_cast<unsigned long>(e.id),
                    static_cast<long>(e.stamp_ns),
                    r.reason.c_str(),
                    pending_observations_.size());
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                             "LiDAR delayed for IMU coverage: %s",
                             r.reason.c_str());
      }
      if (pending_observations_.size() > kMaxPendingObservations) {
        auto expired = pending_observations_.front();
        pending_observations_.pop_front();
        recordEventResult(expired.event, expired.source, {false, "PENDING_CAPACITY_EXCEEDED", 0, {}});
      }
    }
    return false;
  }
  if (source == "GNSS" && r.reason != "DEFERRED_IMU_GAP" && r.reason != "FORWARD_HORIZON") {
    logGnssPosterior(e, r, before, replay_->current(), "INGEST");
  }
  recordEventResult(e, source, r);
  if (source == "IMU" && r.accepted) {
    retryPendingObservations();
  }
  return r.accepted;
}

/**
 * @brief Retry deferred non-IMU events after each committed IMU propagation.
 * @note Disabled sources are discarded and duplicate sensor events remain guarded by replay.
 */
void EskfNode::retryPendingObservations()
{
  const auto retry_begin = std::chrono::steady_clock::now();
  const int64_t initial_frontier_ns = replay_->current().x.stamp_ns;
  size_t retry_count = 0;
  for (auto it = pending_observations_.begin(); it != pending_observations_.end();) {
    const auto modes = modes_.get();
    const bool disabled = (it->source == "LIDAR" && !modes.use_lidar_pose) ||
                          (it->source == "KISTLER" && !modes.use_kistler) ||
                          (it->source == "WHEEL" && !modes.use_wheel_fallback) ||
                          (it->source == "GNSS" && modes.use_gnss == 0);
    if (disabled) {
      recordEventResult(it->event, it->source, {false, "MODE_DISABLED", 0, {}});
      it = pending_observations_.erase(it);
      continue;
    }
    if (it->event.stamp_ns > replay_->current().x.stamp_ns + kPendingImuCatchupNs) {
      ++it;
      continue;
    }
    if (it->last_retry_frontier_ns > 0 &&
        initial_frontier_ns - it->last_retry_frontier_ns < kPendingGapRetryAdvanceNs) {
      ++it;
      continue;
    }

    // Replay is synchronous and callbacks share the same executor thread. Bound
    // backlog work per IMU callback so a burst of deferred scans cannot starve
    // subsequent IMU messages. Each replay remains atomic and uses the normal
    // timestamp-sorted event history.
    if (retry_count >= kMaxPendingRetriesPerImu ||
        (retry_count > 0 && std::chrono::steady_clock::now() - retry_begin >=
                              kPendingRetryBudget)) {
      break;
    }
    const auto replay_begin = std::chrono::steady_clock::now();
    const Estimate before = it->source == "GNSS" ? replay_->current() : Estimate{};
    Estimate lidar_prior;
    const bool have_lidar_prior = it->source == "LIDAR" &&
        replay_->at(it->event.stamp_ns, lidar_prior);
    const int64_t frontier_before_ns = replay_->current().x.stamp_ns;
    const auto result = replay_->ingest(it->event);
    ++retry_count;
    const double replay_elapsed_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - replay_begin)
            .count();
    if (it->source == "LIDAR" && have_lidar_prior) {
      Estimate lidar_posterior;
      if (replay_->at(it->event.stamp_ns, lidar_posterior)) {
        traceLidarReplay(it->event, result, lidar_prior, lidar_posterior,
                         frontier_before_ns, replay_elapsed_ms);
      }
    }
    if (replay_elapsed_ms > max_replay_elapsed_ms_window_) {
      max_replay_elapsed_ms_window_ = replay_elapsed_ms;
      max_replay_source_window_ = "PENDING_" + it->source;
      max_replay_event_id_window_ = it->event.id;
      max_replay_event_count_window_ = result.replayed;
    }
    if (it->source == "GNSS" && result.reason != "DEFERRED_IMU_GAP" &&
        result.reason != "FORWARD_HORIZON") {
      logGnssPosterior(it->event, result, before, replay_->current(), "PENDING_RETRY");
    }
    ++pending_retry_events_window_;
    if (result.reason == "DEFERRED_IMU_GAP" || result.reason == "FORWARD_HORIZON") {
      it->last_retry_frontier_ns = replay_->current().x.stamp_ns;
      ++it;
      continue;
    }
    recordEventResult(it->event, it->source, result);
    it = pending_observations_.erase(it);
  }
  const double retry_elapsed_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - retry_begin)
          .count();
  max_pending_retry_elapsed_ms_window_ =
      std::max(max_pending_retry_elapsed_ms_window_, retry_elapsed_ms);
}

/** @brief Update aggregate/source diagnostics and publish after accepted filter events. */
void EskfNode::recordEventResult(const SensorEvent& e,
                                 const std::string& source,
                                 const ReplayResult& r)
{
  const bool fused = r.accepted && r.reason.find(":ACCEPT") != std::string::npos;
  if (source == "LIDAR") {
    RCLCPP_DEBUG(get_logger(),
                 "LIDAR_TRACE event_id=%lu stamp_ns=%ld stage=REPLAY committed=%d fused=%d "
                "reason=%s replayed=%zu",
                static_cast<unsigned long>(e.id),
                static_cast<long>(e.stamp_ns),
                r.accepted,
                fused,
                r.reason.c_str(),
                r.replayed);
    logLidarEvent(fused, r.reason);
  }
  health_.record(source,
                 r.accepted && (r.reason == "IN_ORDER" || r.reason == "REPROPAGATED" ||
                                r.reason.find(":ACCEPT") != std::string::npos),
                 e.stamp_ns,
                 r.reason);
  if (source == "IMU" && !r.accepted && r.reason == "DEFERRED_IMU_GAP") {
    RCLCPP_WARN_THROTTLE(get_logger(),
                         *get_clock(),
                         1000,
                         "IMU replay gap: incoming=%ld current=%ld delta_ms=%.3f",
                         static_cast<long>(e.stamp_ns),
                         static_cast<long>(replay_->current().x.stamp_ns),
                         (e.stamp_ns - replay_->current().x.stamp_ns) * 1e-6);
  }
  if (source == "KISTLER") {
    const auto& z = std::get<OpticalVelocityMeasurement>(e.data);
    if (z.use_x) {
      health_.record("KISTLER_VX", fused, e.stamp_ns, r.reason);
    }
    if (z.use_y) {
      health_.record("KISTLER_VY", fused, e.stamp_ns, r.reason);
    }
  } else if (source == "WHEEL") {
    health_.record("WHEEL_VX", fused, e.stamp_ns, r.reason);
  }
  // This cache feeds stationary evidence, relocalization safety and raw-motion
  // output. Update it only after Replay confirms fusion, not when the arbiter
  // merely selects a sample.
  if (fused && source == "KISTLER") {
    const auto& z = std::get<OpticalVelocityMeasurement>(e.data);
    if (z.use_x && e.stamp_ns >= last_velocity_stamp_ns_) {
      last_velocity_.x() = z.xy.x();
      last_velocity_stamp_ns_ = e.stamp_ns;
      last_velocity_steady_ = std::chrono::steady_clock::now();
      last_velocity_from_wheel_ = false;
      last_velocity_variance_ = 0.26;
      have_velocity_ = true;
    }
    if (z.use_y && e.stamp_ns >= last_fused_kistler_vy_stamp_ns_) {
      last_velocity_.y() = z.xy.y();
      last_fused_kistler_vy_stamp_ns_ = e.stamp_ns;
      have_lateral_ = true;
    }
  } else if (fused && source == "WHEEL") {
    const auto& z = std::get<WheelVelocityMeasurement>(e.data);
    if (e.stamp_ns >= last_velocity_stamp_ns_) {
      last_velocity_.x() = z.speed_m_s;
      last_velocity_stamp_ns_ = e.stamp_ns;
      last_velocity_steady_ = std::chrono::steady_clock::now();
      last_velocity_from_wheel_ = true;
      last_velocity_variance_ = z.variance + kWheelObservationVarianceFloorM2S2;
      have_velocity_ = true;
    }
  }
  if (fused && source == "LIDAR" && e.stamp_ns >= last_lidar_fused_stamp_ns_ &&
      r.update.measurement_covariance.rows() >= 6 &&
      r.update.measurement_covariance.cols() >= 6) {
    last_lidar_fused_stamp_ns_ = e.stamp_ns;
    last_lidar_fused_nis_ = r.update.nis;
    last_lidar_fused_covariance_ << r.update.measurement_covariance(0, 0),
        r.update.measurement_covariance(1, 1), r.update.measurement_covariance(5, 5);
  }
  if (fused && (source == "KISTLER" || source == "WHEEL")) {
    updateStationaryEvidence();
  }
  if (r.accepted && have_imu_) {
    // A replayed historical correction changes the current posterior, so publish
    // the resulting current state rather than the event-time intermediate snapshot.
    output_->publishEstimate(replay_->current(), replay_->currentImu());
  }
}

/** @brief Record the final GNSS replay decision and resulting current-state correction. */
void EskfNode::logGnssPosterior(const SensorEvent& e,
                                const ReplayResult& r,
                                const Estimate& before,
                                const Estimate& after,
                                const char* stage)
{
  if (std::getenv("I6_TRACE_GNSS") == nullptr) return;
  const auto* z = std::get_if<GnssMeasurement>(&e.data);
  if (!z) {
    return;
  }
  const Eigen::Vector3d dp = after.x.p - before.x.p;
  const Eigen::Vector3d dtheta = so3Log(before.x.R.transpose() * after.x.R);
  const bool fused = r.accepted && r.reason.find(":ACCEPT") != std::string::npos;
  RCLCPP_INFO(get_logger(),
              "GNSS_TRACE stage=%s stamp_ns=%ld result=%s fused=%d reason=%s "
              "map_xy=[%.3f %.3f] sigma_xy=[%.3f %.3f] replay_delta_imu=[%.4f %.4f %.4f] "
              "innovation_xy=[%.4f %.4f] Pproj=[%.6f %.6f %.6f] R=[%.6f %.6f %.6f] "
              "S=[%.6f %.6f %.6f] NIS=%.6f limit=%.6f "
              "replay_delta_yaw=%.6f posterior_imu=[%.3f %.3f %.3f] posterior_yaw=%.6f",
              stage,
              static_cast<long>(e.stamp_ns),
              r.accepted ? "COMMITTED" : "NOT_COMMITTED",
              fused,
              r.reason.c_str(),
              z->position_map.x(),
              z->position_map.y(),
              std::sqrt(z->covariance(0, 0)),
              std::sqrt(z->covariance(1, 1)),
              dp.x(),
              dp.y(),
              dp.z(),
              r.update.innovation.size() == 2 ? r.update.innovation(0) : 0.,
              r.update.innovation.size() == 2 ? r.update.innovation(1) : 0.,
              r.update.projected_state_covariance.rows() == 2 ? r.update.projected_state_covariance(0, 0) : 0.,
              r.update.projected_state_covariance.rows() == 2 ? r.update.projected_state_covariance(0, 1) : 0.,
              r.update.projected_state_covariance.rows() == 2 ? r.update.projected_state_covariance(1, 1) : 0.,
              r.update.measurement_covariance.rows() == 2 ? r.update.measurement_covariance(0, 0) : 0.,
              r.update.measurement_covariance.rows() == 2 ? r.update.measurement_covariance(0, 1) : 0.,
              r.update.measurement_covariance.rows() == 2 ? r.update.measurement_covariance(1, 1) : 0.,
              r.update.innovation_covariance.rows() == 2 ? r.update.innovation_covariance(0, 0) : 0.,
              r.update.innovation_covariance.rows() == 2 ? r.update.innovation_covariance(0, 1) : 0.,
              r.update.innovation_covariance.rows() == 2 ? r.update.innovation_covariance(1, 1) : 0.,
              r.update.nis,
              r.update.nis_limit,
              dtheta.z(),
              after.x.p.x(),
              after.x.p.y(),
              after.x.p.z(),
              so3Log(after.x.R).z());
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
void EskfNode::resolveVelocity(int64_t now_ns)
{
  const auto m = modes_.get();
  if (!m.use_kistler) {
    pending_optical_x_.clear();
  }
  if (!m.use_wheel_fallback) {
    pending_wheel_.reset();
  }
  // Hold a leading Wheel sample until the comparison window closes; a fresh
  // Kistler vx sample inside that window owns the longitudinal update instead.
  if (pending_wheel_ && now_ns - pending_wheel_->stamp_ns >= kVelocityArbitrationWindowNs) {
    auto wheel = *pending_wheel_;
    addEvent({wheel.stamp_ns, next_id_++, wheel}, "WHEEL");
    last_wheel_selected_ns_ = wheel.stamp_ns;
    if (!last_kistler_ns_ || now_ns - last_kistler_ns_ > kVelocityArbitrationWindowNs) {
      have_lateral_ = false;
    }
    pending_wheel_.reset();
  }
  while (!pending_optical_x_.empty() &&
         now_ns - pending_optical_x_.front().stamp_ns >= kVelocityArbitrationWindowNs) {
    auto x = pending_optical_x_.front();
    pending_optical_x_.pop_front();
    if (last_wheel_selected_ns_ &&
        std::abs(x.stamp_ns - last_wheel_selected_ns_) <= kVelocityArbitrationWindowNs) {
      continue;
    }
    addEvent({x.stamp_ns, next_id_++, x}, "KISTLER");
  }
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
  if (source != nullptr) health_.recordReceived(source, received);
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
void EskfNode::onImu(const ImuSample& s, bool bosch)
{
  const auto callback_entry = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> l(mutex_);
  const auto callback_lock_acquired = std::chrono::steady_clock::now();
  const double lock_wait_ms =
      std::chrono::duration<double, std::milli>(callback_lock_acquired - callback_entry).count();
  max_imu_lock_wait_ms_window_ = std::max(max_imu_lock_wait_ms_window_, lock_wait_ms);
  if (last_imu_callback_entry_) {
    const double callback_gap_ms =
        std::chrono::duration<double, std::milli>(callback_entry - *last_imu_callback_entry_).count();
    max_imu_callback_gap_ms_window_ = std::max(max_imu_callback_gap_ms_window_, callback_gap_ms);
  }
  last_imu_callback_entry_ = callback_entry;
  ++imu_callback_count_window_;
  if (bosch) {
    ++bosch_callback_count_window_;
  } else {
    ++vectornav_callback_count_window_;
  }

  int64_t& previous_source_stamp = bosch ? last_bosch_header_ns_ : last_vectornav_header_ns_;
  if (previous_source_stamp > 0) {
    const int64_t header_delta_ns = s.stamp_ns - previous_source_stamp;
    if (header_delta_ns < 0) {
      ++imu_header_time_regressions_window_;
    } else {
      const double header_gap_ms = header_delta_ns * 1e-6;
      max_imu_header_gap_ms_window_ = std::max(max_imu_header_gap_ms_window_, header_gap_ms);
      if (bosch) {
        max_bosch_header_gap_ms_window_ =
            std::max(max_bosch_header_gap_ms_window_, header_gap_ms);
      } else {
        max_vectornav_header_gap_ms_window_ =
            std::max(max_vectornav_header_gap_ms_window_, header_gap_ms);
      }
    }
  }
  previous_source_stamp = s.stamp_ns;

  const auto selection = bosch ? imu_input_->ingestBosch(s) : imu_input_->ingestVectorNav(s);
  if (selection.reason != "BOSCH_ACTIVE" && selection.reason != "BOSCH_CONTINUE" &&
      selection.reason != "BOSCH_HEALTHY" && selection.reason != "VECTORNAV_ACTIVE" &&
      selection.reason != "VECTORNAV_CONTINUE") {
    ++imu_selection_reasons_window_[selection.reason];
  }
  if (selection.switched) {
    RCLCPP_WARN(get_logger(),
                "IMU source changed to %s at Header %.9f (%s, calibrated pairs=%d)",
                selection.source == ImuSource::BOSCH ? "Bosch" : "VectorNav",
                selection.samples.front().stamp_ns * 1e-9,
                selection.reason.c_str(),
                imu_input_->calibrationPairs());
  }
  // A handoff may return multiple buffered backup samples. Process every sample
  // in Header order before resolving velocity arbitration at that same time.
  for (const auto& selected : selection.samples) {
    const ImuSample previous_imu = last_imu_;
    const bool previous_have_imu = have_imu_;
    last_imu_ = selected;
    have_imu_ = true;
    last_selected_imu_steady_ = std::chrono::steady_clock::now();
    updateStationaryEvidence();
    init_.setImu(selected);
    const bool was_initialized = replay_->current().x.stamp_ns > 0;
    tryInitialize();
    if (init_.ready() && was_initialized) {
      if (!addEvent({selected.stamp_ns, next_id_++, selected}, "IMU")) {
        last_imu_ = previous_imu;
        have_imu_ = previous_have_imu;
        continue;
      }
    }
    if (init_.ready()) {
      imu_input_->confirmCommitted(selected.stamp_ns);
    }
    resolveVelocity(selected.stamp_ns);
    if (have_velocity_ && have_lateral_ &&
        std::abs(selected.stamp_ns - last_kistler_ns_) <= kVelocityArbitrationWindowNs &&
        std::abs(selected.stamp_ns - std::max(last_kistler_ns_, last_wheel_ns_)) <=
            kVelocityArbitrationWindowNs) {
      output_->publishRawMotion(selected, &last_velocity_, last_velocity_variance_);
    } else {
      output_->publishRawMotion(selected, nullptr, 0.);
    }
  }
  const double callback_elapsed_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - callback_entry)
          .count();
  max_imu_callback_elapsed_ms_window_ =
      std::max(max_imu_callback_elapsed_ms_window_, callback_elapsed_ms);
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
    if (!std::isfinite(m->pose.pose.position.x) || !std::isfinite(m->pose.pose.position.y) ||
        !std::isfinite(m->pose.pose.position.z) || pose_stamp_ns <= 0 ||
        pose_stamp_ns > now_ns || now_ns - pose_stamp_ns > kGlobalInitPoseFreshnessNs) {
      RCLCPP_WARN(get_logger(), "INITIAL_POSE_IGNORED reason=INVALID_POSITION_OR_STAMP");
      return;
    }
    std::lock_guard<std::mutex> l(mutex_);
    // global_init publishes only a successful result, with Header=publication
    // time. Its transient-local sample initializes startup; a later, newer
    // success is the existing operator retry path while stationary.
    if (pose_stamp_ns <= last_relocalized_pose_ns_) {
      RCLCPP_WARN(get_logger(),
                  "INITIAL_POSE_IGNORED reason=RESULT_NOT_NEW pose_header_ns=%ld last_header_ns=%ld",
                  static_cast<long>(pose_stamp_ns),
                  static_cast<long>(last_relocalized_pose_ns_));
      return;
    }
    if (init_.ready()) {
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
    init_.setPose(
        Eigen::Vector3d(m->pose.pose.position.x, m->pose.pose.position.y, m->pose.pose.position.z),
        Q.toRotationMatrix(),
        stampNs(m->header.stamp));
    last_relocalized_pose_ns_ = pose_stamp_ns;
    last_used_global_init_scan_ns_ = last_global_init_scan_ns_;
    RCLCPP_INFO(get_logger(),
                "INITIAL_POSE_ACCEPTED stamp_ns=%ld frame=%s position=[%.3f %.3f %.3f]",
                static_cast<long>(pose_stamp_ns),
                m->header.frame_id.c_str(),
                m->pose.pose.position.x,
                m->pose.pose.position.y,
                m->pose.pose.position.z);
    replay_->reset(Estimate{}, ImuSample{});
    pending_observations_.clear();
    tryInitialize();
  } catch (const std::invalid_argument&) {
  }
}

/** @brief Convert and enqueue a map/base LiDAR pose using its scan Header time. */
void EskfNode::onLidar(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr m)
{
  if (!modes_.get().use_lidar_pose) {
    return;
  }
  std::lock_guard<std::mutex> l(mutex_);
  const uint64_t input_id = next_id_++;
  if (!init_.ready()) {
    health_.record("LIDAR", false, stampNs(m->header.stamp), "INITIALIZATION_NOT_READY");
    RCLCPP_DEBUG(get_logger(),
                 "LIDAR_TRACE event_id=%lu stamp_ns=%ld stage=INITIALIZATION reason=NOT_READY",
                static_cast<unsigned long>(input_id),
                static_cast<long>(stampNs(m->header.stamp)));
    logLidarEvent(false, "INITIALIZATION_NOT_READY");
    return;
  }
  LidarPoseMeasurement z;
  std::string reason;
  if (!lidar_adapter_.convert(*m, z, reason)) {
    health_.record("LIDAR", false, stampNs(m->header.stamp), reason);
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
  addEvent({z.stamp_ns, input_id, z}, "LIDAR");
}

/** @brief Convert raw VectorNav GNSS and enqueue only when mode and fix permit. */
void EskfNode::onGnss(const vectornav_msgs::msg::GpsGroup::SharedPtr m)
{
  auto z = gnss_adapter_.convert(*m);
  std::lock_guard<std::mutex> l(mutex_);
  const auto modes = modes_.get();
  const int64_t stamp_ns = z.stamp_ns;
  const char* decision = nullptr;
  if (modes.use_gnss == 0) {
    decision = "MODE_DISABLED";
  } else if (!z.fix_valid) {
    decision = "FIX_OR_FIELDS_INVALID";
  } else if (!modes_.gnssEnabled(planner_traj_, planner_s_, true)) {
    decision = "AUTO_REGION_DISABLED";
  } else if (!init_.ready()) {
    decision = "FILTER_NOT_INITIALIZED";
  }
  if (decision) {
    health_.record("GNSS", false, stamp_ns, decision);
    if (std::getenv("I6_TRACE_GNSS") != nullptr) RCLCPP_INFO(get_logger(),
                "GNSS_TRACE stage=MODE stamp_ns=%ld decision=%s mode=%d planner_traj=%.1f "
                "planner_s=%.3f fix=%d map_xy=[%.3f %.3f] sigma_xy=[%.3f %.3f]",
                static_cast<long>(stamp_ns),
                decision,
                modes.use_gnss,
                planner_traj_,
                planner_s_,
                m->fix,
                z.position_map.x(),
                z.position_map.y(),
                z.covariance(0, 0) > 0. ? std::sqrt(z.covariance(0, 0)) : 0.,
                z.covariance(1, 1) > 0. ? std::sqrt(z.covariance(1, 1)) : 0.);
    return;
  }
  if (std::getenv("I6_TRACE_GNSS") != nullptr) RCLCPP_INFO(get_logger(),
              "GNSS_TRACE stage=MODE stamp_ns=%ld decision=ALLOW mode=%d planner_traj=%.1f "
              "planner_s=%.3f fix=%d map_xy=[%.3f %.3f] sigma_xy=[%.3f %.3f]",
              static_cast<long>(stamp_ns),
              modes.use_gnss,
              planner_traj_,
              planner_s_,
              m->fix,
              z.position_map.x(),
              z.position_map.y(),
              std::sqrt(z.covariance(0, 0)),
              std::sqrt(z.covariance(1, 1)));
  if (gnss_time_shift_ns_ != 0 || gnss_shadow_only_) {
    const int64_t effective_stamp_ns = stamp_ns + gnss_time_shift_ns_;
    if (gnss_shadow_only_) {
      const auto preview = replay_->previewGnss(effective_stamp_ns, z);
      const auto& u = preview.update;
      RCLCPP_INFO(get_logger(),
                  "GNSS_SHADOW original_ns=%ld effective_ns=%ld shift_ms=%.3f evaluated=%d update_accept=%d "
                  "result=%s innovation=[%.6f %.6f] Pproj=[%.9g %.9g %.9g] "
                  "R=[%.9g %.9g %.9g] S=[%.9g %.9g %.9g] NIS=%.9g limit=%.9g",
                  static_cast<long>(stamp_ns), static_cast<long>(effective_stamp_ns),
                  gnss_time_shift_ns_ * 1e-6, preview.accepted ? 1 : 0,
                  u.accepted ? 1 : 0,
                  preview.reason.c_str(),
                  u.innovation.size() == 2 ? u.innovation(0) : 0.0,
                  u.innovation.size() == 2 ? u.innovation(1) : 0.0,
                  u.projected_state_covariance.rows() == 2 ? u.projected_state_covariance(0, 0) : 0.0,
                  u.projected_state_covariance.rows() == 2 ? u.projected_state_covariance(0, 1) : 0.0,
                  u.projected_state_covariance.rows() == 2 ? u.projected_state_covariance(1, 1) : 0.0,
                  u.measurement_covariance.rows() == 2 ? u.measurement_covariance(0, 0) : 0.0,
                  u.measurement_covariance.rows() == 2 ? u.measurement_covariance(0, 1) : 0.0,
                  u.measurement_covariance.rows() == 2 ? u.measurement_covariance(1, 1) : 0.0,
                  u.innovation_covariance.rows() == 2 ? u.innovation_covariance(0, 0) : 0.0,
                  u.innovation_covariance.rows() == 2 ? u.innovation_covariance(0, 1) : 0.0,
                  u.innovation_covariance.rows() == 2 ? u.innovation_covariance(1, 1) : 0.0,
                  u.nis, u.nis_limit);
      return;
    }
    z.stamp_ns = effective_stamp_ns;
    RCLCPP_WARN(get_logger(),
                "GNSS research time hypothesis active: original_ns=%ld effective_ns=%ld shift_ms=%.3f",
                static_cast<long>(stamp_ns), static_cast<long>(effective_stamp_ns),
                gnss_time_shift_ns_ * 1e-6);
  }
  addEvent({z.stamp_ns, next_id_++, z}, "GNSS");
}

/**
 * @brief Validate Kistler vx/vy and apply mutually exclusive longitudinal arbitration.
 * @note A low-speed Kistler sample may contribute lateral velocity while Wheel supplies vx.
 */
void EskfNode::onKistler(const eav25_bsu_msgs::msg::Kistler::SharedPtr m)
{
  if (!modes_.get().use_kistler) {
    return;
  }
  std::lock_guard<std::mutex> l(mutex_);
  if (m->header.frame_id != "kistler") {
    health_.record("KISTLER", false, stampNs(m->header.stamp), "FRAME_INVALID");
    return;
  }
  const double wheel_speed =
      last_wheel_ns_ > 0 &&
              std::abs(stampNs(m->header.stamp) - last_wheel_ns_) <= kVelocityArbitrationWindowNs
          ? last_wheel_speed_m_s_
          : std::numeric_limits<double>::quiet_NaN();
  auto checked = velocity_adapter_.checkedOptical(*m, wheel_speed);
  auto z = checked.measurement;
  if (!z.status_good) {
    health_.record("KISTLER", false, z.stamp_ns, checked.reason);
    return;
  }
  last_kistler_ns_ = z.stamp_ns;
  last_kistler_steady_ = std::chrono::steady_clock::now();
  last_kistler_vx_ = z.xy.x();
  updateStationaryEvidence();
  if (z.xy.x() >= kKistlerLowSpeedBoundaryMps) {
    // At/above the production low-speed boundary, Kistler owns vx and any
    // pending Wheel sample in the matching window is discarded.
    if (pending_wheel_ &&
        std::abs(pending_wheel_->stamp_ns - z.stamp_ns) <= kVelocityArbitrationWindowNs) {
      pending_wheel_.reset();
    }
    z.use_y = research_kistler_vy_enabled_;
    addEvent({z.stamp_ns, next_id_++, z}, "KISTLER");
  } else {
    // At low Kistler vx retain valid vy, while Wheel may provide the exclusive vx.
    if (research_kistler_vy_enabled_) {
      auto y = z;
      y.use_x = false;
      addEvent({y.stamp_ns, next_id_++, y}, "KISTLER");
    } else {
      // Keep sensor health independent from this research-only fusion ablation.
      health_.record("KISTLER_VY", true, z.stamp_ns, "RESEARCH_FUSION_DISABLED");
    }
    if (pending_wheel_ &&
        std::abs(pending_wheel_->stamp_ns - z.stamp_ns) <= kVelocityArbitrationWindowNs) {
      auto wheel = *pending_wheel_;
      pending_wheel_.reset();
      addEvent({wheel.stamp_ns, next_id_++, wheel}, "WHEEL");
      last_wheel_selected_ns_ = wheel.stamp_ns;
    } else if (!last_wheel_selected_ns_ ||
               std::abs(z.stamp_ns - last_wheel_selected_ns_) > kVelocityArbitrationWindowNs) {
      auto x = z;
      x.use_y = false;
      pending_optical_x_.push_back(x);
    }
  }
  resolveVelocity(z.stamp_ns);
  updateStationaryEvidence();
}

/**
 * @brief Track contiguous low-motion evidence from selected vx and selected IMU samples.
 * Fresh Kistler vy adds a lateral veto; missing speed or a sensor-time gap breaks the interval.
 */
void EskfNode::updateStationaryEvidence()
{
  const bool selected_speed_valid = have_velocity_ && last_velocity_stamp_ns_ > 0 &&
      last_velocity_steady_.time_since_epoch().count() > 0 &&
      std::chrono::steady_clock::now() - last_velocity_steady_ <=
          std::chrono::nanoseconds(kRelocalizationInputFreshnessNs);
  const bool lateral_recent = have_lateral_ && last_kistler_ns_ > 0 &&
      last_imu_.stamp_ns > 0 &&
      std::abs(last_imu_.stamp_ns - last_kistler_ns_) <= kRelocalizationInputFreshnessNs;
  if (!have_imu_ || !selected_speed_valid || last_imu_.stamp_ns <= 0 ||
      std::abs(last_imu_.stamp_ns - last_velocity_stamp_ns_) >
          kRelocalizationInputFreshnessNs ||
      std::abs(last_velocity_.x()) > kRelocalizationMaxSpeedMps ||
      (lateral_recent && std::abs(last_velocity_.y()) > kRelocalizationMaxSpeedMps) ||
      last_imu_.omega.norm() > kRelocalizationMaxGyroRadS) {
    stationary_since_ns_ = 0;
    stationary_evidence_ns_ = 0;
    return;
  }
  const int64_t evidence_ns = std::max(last_imu_.stamp_ns, last_velocity_stamp_ns_);
  if (stationary_since_ns_ <= 0 || stationary_evidence_ns_ <= 0 ||
      evidence_ns - stationary_evidence_ns_ > kRelocalizationInputFreshnessNs ||
      evidence_ns < stationary_evidence_ns_) {
    stationary_since_ns_ = evidence_ns;
  }
  stationary_evidence_ns_ = evidence_ns;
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
  if (scan_stamp_ns > last_global_init_scan_ns_) {
    last_global_init_scan_ns_ = scan_stamp_ns;
  }
}

/** @brief Convert EAV26 raw wheel rates and use them only as longitudinal fallback. */
void EskfNode::onWheel(const eav26_bsu_msgs::msg::WheelSpeed::SharedPtr m)
{
  if (use_legacy_wheel_twist_.load()) {
    return;
  }
  if (!modes_.get().use_wheel_fallback) {
    return;
  }
  std::lock_guard<std::mutex> l(mutex_);
  auto z = velocity_adapter_.wheel(*m, steering_rad_);
  if (!z.valid) {
    health_.record("WHEEL", false, z.stamp_ns, "MESSAGE_INVALID");
    return;
  }
  last_wheel_ns_ = z.stamp_ns;
  last_wheel_speed_m_s_ = z.speed_m_s;
  const bool comparable_kistler = kistler_good_ && last_kistler_ns_ > 0 &&
      std::abs(z.stamp_ns - last_kistler_ns_) <= kVelocityArbitrationWindowNs;
  if (comparable_kistler) {
    // A healthy Kistler sample suppresses Wheel vx when it is already above
    // the low-speed boundary; Wheel remains usable when Kistler is low-speed.
    if (last_kistler_vx_ >= kKistlerLowSpeedBoundaryMps) {
      return;
    }
    addEvent({z.stamp_ns, next_id_++, z}, "WHEEL");
    last_wheel_selected_ns_ = z.stamp_ns;
    pending_optical_x_.erase(std::remove_if(pending_optical_x_.begin(),
                                            pending_optical_x_.end(),
                                            [&](const auto& x) {
                                              return std::abs(x.stamp_ns - z.stamp_ns) <=
                                                     kVelocityArbitrationWindowNs;
                                            }),
                             pending_optical_x_.end());
  } else if (!kistler_good_ || last_kistler_ns_ <= 0 ||
             z.stamp_ns - last_kistler_ns_ > kVelocityArbitrationWindowNs) {
    // A known-invalid, absent, or sensor-time-stale Kistler cannot arbitrate.
    // Select fresh Wheel directly instead of continually replacing a pending
    // sample that can never age out while the wheel stream remains live.
    addEvent({z.stamp_ns, next_id_++, z}, "WHEEL");
    last_wheel_selected_ns_ = z.stamp_ns;
    pending_optical_x_.erase(std::remove_if(pending_optical_x_.begin(),
                                            pending_optical_x_.end(),
                                            [&](const auto& x) {
                                              return std::abs(x.stamp_ns - z.stamp_ns) <=
                                                     kVelocityArbitrationWindowNs;
                                            }),
                             pending_optical_x_.end());
  } else {
    // Status is stale/unhealthy or no paired Kistler sample exists: wait for
    // the arbitration timeout before consuming Wheel as fallback.
    pending_wheel_ = z;
  }
  resolveVelocity(z.stamp_ns);
}

/**
 * @brief Consume the old EAV25 node's base_link longitudinal velocity without reconversion.
 * @note The Twist Header is the legacy node publication time; raw CAN identity is checked
 *       against the separately observed EAV25 timestamp before one fusion per source packet.
 */
void EskfNode::onLegacyWheelTwist(
    const geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr message)
{
  if (!use_legacy_wheel_twist_.load() || !modes_.get().use_wheel_fallback) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  auto measurement = velocity_adapter_.legacyTwist(*message);
  if (message->header.frame_id != "base_link") {
    health_.record("WHEEL", false, measurement.stamp_ns, "LEGACY_FRAME_INVALID");
    return;
  }
  if (!measurement.valid) {
    health_.record("WHEEL", false, measurement.stamp_ns, "LEGACY_FIELDS_INVALID");
    return;
  }
  if (measurement.stamp_ns <= last_legacy_wheel_output_ns_) {
    health_.record("WHEEL", false, measurement.stamp_ns, "LEGACY_OUTPUT_DUPLICATE");
    return;
  }
  if (latest_legacy_raw_wheel_ns_ == 0 || !legacy_raw_wheel_valid_ ||
      last_legacy_raw_wheel_steady_.time_since_epoch().count() == 0 ||
      std::chrono::steady_clock::now() - last_legacy_raw_wheel_steady_ >
          std::chrono::nanoseconds(kRelocalizationInputFreshnessNs)) {
    health_.record("WHEEL", false, measurement.stamp_ns, "LEGACY_RAW_SOURCE_UNSEEN");
    return;
  }
  if (latest_legacy_raw_wheel_ns_ <= last_legacy_fused_raw_wheel_ns_) {
    health_.record("WHEEL", false, measurement.stamp_ns, "LEGACY_RAW_SAMPLE_DUPLICATE");
    return;
  }
  const int64_t raw_output_delta_ns =
      static_cast<int64_t>(latest_legacy_raw_wheel_ns_) - measurement.stamp_ns;
  if (std::abs(raw_output_delta_ns) > kLegacyWheelTimeToleranceNs) {
    health_.record("WHEEL", false, measurement.stamp_ns, "LEGACY_CLOCK_OR_SOURCE_SKEW");
    return;
  }
  if (!init_.ready() || !replay_) {
    return;
  }
  const int64_t filter_delta_ns = measurement.stamp_ns - replay_->current().x.stamp_ns;
  if (std::abs(filter_delta_ns) > kLegacyWheelTimeToleranceNs) {
    health_.record("WHEEL", false, measurement.stamp_ns, "LEGACY_FILTER_TIME_SKEW");
    return;
  }

  // The legacy output is already vx at base_link; only arbitration and the existing
  // one-dimensional Wheel observation remain. The EAV26 adapter is disabled in this mode.
  last_legacy_wheel_output_ns_ = measurement.stamp_ns;
  last_legacy_fused_raw_wheel_ns_ = latest_legacy_raw_wheel_ns_;
  last_wheel_ns_ = measurement.stamp_ns;
  last_wheel_speed_m_s_ = measurement.speed_m_s;
  const bool comparable_kistler = kistler_good_ && last_kistler_ns_ > 0 &&
      std::abs(measurement.stamp_ns - last_kistler_ns_) <= kVelocityArbitrationWindowNs;
  if (comparable_kistler && last_kistler_vx_ >= kKistlerLowSpeedBoundaryMps) {
    health_.record("WHEEL", false, measurement.stamp_ns, "KISTLER_VX_SELECTED");
    return;
  }

  if (comparable_kistler) {
      addEvent({measurement.stamp_ns, next_id_++, measurement}, "WHEEL");
  } else if (!kistler_good_ || last_kistler_ns_ <= 0 ||
             measurement.stamp_ns - last_kistler_ns_ > kVelocityArbitrationWindowNs) {
    addEvent({measurement.stamp_ns, next_id_++, measurement}, "WHEEL");
  } else {
    pending_wheel_ = measurement;
  }
  resolveVelocity(measurement.stamp_ns);
}

/** @brief Track EAV25 raw packet identity only; conversion stays in the legacy node. */
void EskfNode::onLegacyWheelSource(const eav25_bsu_msgs::msg::Wheels_Speed_01::SharedPtr message)
{
  if (!use_legacy_wheel_twist_.load()) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (message->timestamp.nanoseconds > latest_legacy_raw_wheel_ns_) {
    latest_legacy_raw_wheel_ns_ = message->timestamp.nanoseconds;
    last_legacy_raw_wheel_steady_ = std::chrono::steady_clock::now();
    legacy_raw_wheel_valid_ = std::isfinite(message->wss_speed_fl_rad_s) &&
        message->wss_speed_fl_rad_s >= 0.0f && message->wss_speed_fl_rad_s <= 409.5f;
    if (!legacy_raw_wheel_valid_ && last_velocity_from_wheel_) {
      have_velocity_ = false;
      stationary_since_ns_ = 0;
      stationary_evidence_ns_ = 0;
    }
  }
}

/** @brief Publish filter, source and selected-sensor freshness diagnostics. */
void EskfNode::publishStatus()
{
  std::lock_guard<std::mutex> l(mutex_);
  const int64_t now_ns = now().nanoseconds();
  const auto steady_now = std::chrono::steady_clock::now();
  const bool sim_paused = updateSimulationClockState(now_ns, steady_now);
  const auto s = trackingState(now_ns);
  std_msgs::msg::String state;
  state.data = stateName(s);
  state_pub_->publish(state);
  diagnostic_msgs::msg::DiagnosticArray a;
  a.header.stamp = now();
  for (const auto& item : health_.sources()) {
    diagnostic_msgs::msg::DiagnosticStatus d;
    d.name = "eskf_localizer/" + item.first;
    d.hardware_id = "a2rl";
    const double age_s = item.second.last_good_ns
        ? std::max(0.0, (now_ns - item.second.last_good_ns) * 1e-9) : 1e9;
    const double event_header_age_s = item.second.last_event_header_ns > 0
                                          ? (now_ns - item.second.last_event_header_ns) * 1e-9
                                          : std::numeric_limits<double>::infinity();
    d.level = event_header_age_s > kDiagnosticStaleAgeSeconds ? 3
              : age_s > kDiagnosticStaleAgeSeconds      ? 1
              : item.second.last_reason.find("ACCEPT") == std::string::npos &&
                        item.second.last_reason != "IN_ORDER"
                    ? 2
                    : 0;
    d.message = item.second.last_reason;
    const auto& reason = item.second.last_reason;
    const bool inactive = reason == "MODE_DISABLED" || reason == "AUTO_REGION_DISABLED" ||
        reason == "RESEARCH_FUSION_DISABLED" || reason == "KISTLER_VX_SELECTED" ||
        reason == "LEGACY_OUTPUT_DUPLICATE";
    const bool accepted = reason == "IN_ORDER" || reason == "REPROPAGATED" ||
        reason == "INITIALIZED" || reason == "RELOCALIZED" ||
        reason.find("ACCEPT") != std::string::npos;
    const std::string source_state = inactive ? "INACTIVE"
        : (d.level == 1 || d.level == 3) ? "STALE"
        : accepted ? "VALID" : "INVALID_OR_REJECTED";
    auto [source_log, source_inserted] =
        last_source_log_state_.try_emplace(item.first, source_state);
    if (item.first != "INITIALIZATION" && !source_inserted &&
        source_log->second != source_state) {
      if (source_state == "VALID") {
        RCLCPP_INFO(get_logger(), "SENSOR %s recovered (%s)",
                    item.first.c_str(), d.message.c_str());
      } else if (source_state != "INACTIVE") {
        RCLCPP_WARN(get_logger(), "SENSOR %s %s (%s)",
                    item.first.c_str(), source_state.c_str(), d.message.c_str());
      }
      source_log->second = source_state;
    }
    diagnostic_msgs::msg::KeyValue v;
    v.key = "accepted";
    v.value = std::to_string(item.second.accepted);
    d.values.push_back(v);
    v.key = "rejected";
    v.value = std::to_string(item.second.rejected);
    d.values.push_back(v);
    v.key = "age_s";
    v.value = item.second.last_good_ns ? std::to_string(age_s) : "unreceived";
    d.values.push_back(v);
    v.key = "event_header_age_s";
    v.value = item.second.last_event_header_ns > 0
                  ? std::to_string(event_header_age_s)
                  : "unobserved";
    d.values.push_back(v);
    a.status.push_back(d);
  }
  const auto receives = health_.receiveSnapshot();
  const auto receive_timeout = [](const std::string& name) {
    if (name.rfind("IMU_", 0) == 0) return 0.10;
    if (name == "LIDAR") return 0.25;
    if (name == "GNSS") return 1.50;
    if (name.find("WHEEL") != std::string::npos || name.find("KISTLER") != std::string::npos)
      return 0.25;
    return 1.0;
  };
  for (const auto& item : receives) {
    const double receive_age = item.second.received == 0 ?
        std::numeric_limits<double>::infinity() : std::chrono::duration<double>(
        steady_now - item.second.last_receive).count();
    diagnostic_msgs::msg::DiagnosticStatus d;
    d.name = "eskf_localizer/receive/" + item.first;
    d.hardware_id = "a2rl";
    d.level = sim_paused ? 3 : receive_age > receive_timeout(item.first) ? 1 : 0;
    d.message = sim_paused ? "SIM_CLOCK_PAUSED" :
                item.second.received == 0 ? "NEVER_RECEIVED" :
                d.level ? "RECEIVE_TIMEOUT" : "RECEIVING";
    auto [receive_log, receive_inserted] =
        last_receive_log_state_.try_emplace(item.first, d.message);
    if (!sim_paused && !receive_inserted && receive_log->second != d.message) {
      if (d.message == "RECEIVING") {
        RCLCPP_INFO(get_logger(), "SENSOR_RECEIVE %s recovered", item.first.c_str());
      } else if (d.message == "RECEIVE_TIMEOUT") {
        RCLCPP_WARN(get_logger(), "SENSOR_RECEIVE %s timeout (%.3f s)",
                    item.first.c_str(), receive_age);
      }
      receive_log->second = d.message;
    }
    diagnostic_msgs::msg::KeyValue v;
    v.key = "receive_age_s";
    v.value = std::isfinite(receive_age) ? std::to_string(receive_age) : "unreceived";
    d.values.push_back(v);
    v.key = "received";
    v.value = std::to_string(item.second.received);
    d.values.push_back(v);
    diagnostic_msgs::msg::KeyValue timeout;
    timeout.key = "timeout_s";
    timeout.value = std::to_string(receive_timeout(item.first));
    d.values.push_back(timeout);
    a.status.push_back(d);
  }
  diagnostic_msgs::msg::DiagnosticStatus overall;
  overall.name = "eskf_localizer/state";
  overall.hardware_id = "a2rl";
  overall.message = state.data;
  overall.level = s == TrackingState::TRACKING ? 0 : (s == TrackingState::LOST ? 2 : 1);
  diagnostic_msgs::msg::KeyValue age;
  age.key = "last_imu_age_s";
  const int64_t committed_imu_ns = replay_->currentImu().stamp_ns;
  age.value = committed_imu_ns > 0
                  ? std::to_string((now_ns - committed_imu_ns) * 1e-9)
                  : "unreceived";
  overall.values.push_back(age);
  age.key = "first_position_observation";
  age.value = active_ && !health_.hasAcceptedPosition(modes_.get().use_lidar_pose,
      modes_.get().use_gnss == 1 || (modes_.get().use_gnss == 2 &&
      modes_.gnssEnabled(planner_traj_, planner_s_, true))) ? "WAITING" : "SEEN_OR_INACTIVE";
  overall.values.push_back(age);
  age.key = "initialized";
  age.value = init_.ready() ? "true" : "false";
  overall.values.push_back(age);
  age.key = "publication_active";
  age.value = active_ ? "true" : "false";
  overall.values.push_back(age);
  a.status.push_back(overall);
  auto fresh = [&](const char* name, int64_t max_age) {
    auto it = health_.sources().find(name);
    return it != health_.sources().end() && it->second.last_good_ns > 0 &&
           now_ns - it->second.last_good_ns >= -25000000LL &&
           now_ns - it->second.last_good_ns <= max_age;
  };
  // Sensor availability is reported separately from aggregate filter state.
  const bool imu_fresh = fresh("IMU", kImuDiagnosticFreshnessNs);
  const auto current_modes = modes_.get();
  const bool fused_vx_fresh = have_velocity_ && last_velocity_stamp_ns_ > 0 &&
      now_ns - last_velocity_stamp_ns_ >= -25000000LL &&
      now_ns - last_velocity_stamp_ns_ <= kVelocityArbitrationWindowNs;
  const bool optical_vx = fused_vx_fresh && !last_velocity_from_wheel_;
  const bool wheel_vx = fused_vx_fresh && last_velocity_from_wheel_;
  const bool vy_fresh = current_modes.use_kistler && research_kistler_vy_enabled_ &&
      fresh("KISTLER_VY", kVelocityArbitrationWindowNs);
  const bool lidar_fresh = fresh("LIDAR", 3000000000LL);
  diagnostic_msgs::msg::DiagnosticStatus sensor;
  sensor.name = "eskf_localizer/sensor_health";
  sensor.hardware_id = "a2rl";
  sensor.message = !imu_fresh       ? "IMU_UNAVAILABLE"
                   : !lidar_fresh   ? "LIDAR_POSITION_STALE"
                   : !optical_vx && !wheel_vx ? "VELOCITY_UNAVAILABLE"
                   : !vy_fresh      ? "LATERAL_VELOCITY_UNAVAILABLE"
                                    : "SENSORS_AVAILABLE";
  sensor.level = sensor.message == "SENSORS_AVAILABLE" ? 0 : !imu_fresh ? 2 : 1;
  diagnostic_msgs::msg::KeyValue detail;
  detail.key = "vx_source";
  detail.value = optical_vx ? "kistler" : wheel_vx ? "wheel" : "none";
  sensor.values.push_back(detail);
  detail.key = "vy_valid";
  detail.value = vy_fresh ? "true" : "false";
  sensor.values.push_back(detail);
  detail.key = "imu_valid";
  detail.value = imu_fresh ? "true" : "false";
  sensor.values.push_back(detail);
  detail.key = "lidar_position_valid";
  detail.value = lidar_fresh ? "true" : "false";
  sensor.values.push_back(detail);
  detail.key = "imu_source";
  detail.value = imu_input_->source() == ImuSource::BOSCH       ? "bosch"
                 : imu_input_->source() == ImuSource::VECTORNAV ? "vectornav"
                                                                : "none";
  sensor.values.push_back(detail);
  detail.key = "vectornav_calibration_pairs";
  detail.value = std::to_string(imu_input_->calibrationPairs());
  sensor.values.push_back(detail);
  if (init_.ready() && std::getenv("I6_TRACE_STATE") != nullptr) {
    const auto e = replay_->current();
    const auto P = e.P.block<2, 2>(0, 0).eval();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig(P);
    const Eigen::Vector2d longitudinal(e.x.R(0, 0), e.x.R(1, 0));
    const Eigen::Vector2d lateral(-e.x.R(1, 0), e.x.R(0, 0));
    detail.key = "ellipse_major_3sigma_m";
    detail.value = std::to_string(3. * std::sqrt(std::max(0., eig.eigenvalues().maxCoeff())));
    sensor.values.push_back(detail);
    detail.key = "ellipse_lateral_3sigma_m";
    detail.value = std::to_string(3. * std::sqrt(std::max(0., lateral.dot(P * lateral))));
    sensor.values.push_back(detail);
    detail.key = "ellipse_longitudinal_3sigma_m";
    detail.value = std::to_string(3. * std::sqrt(std::max(0., longitudinal.dot(P * longitudinal))));
    sensor.values.push_back(detail);
  }
  a.status.push_back(sensor);
  if (!last_sensor_health_log_state_.empty() &&
      last_sensor_health_log_state_ != sensor.message) {
    if (sensor.message == "SENSORS_AVAILABLE") {
      RCLCPP_INFO(get_logger(), "SENSOR_HEALTH recovered (%s)", sensor.message.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "SENSOR_HEALTH %s", sensor.message.c_str());
    }
  }
  last_sensor_health_log_state_ = sensor.message;
  const auto log_source_change = [this](const char* label, const std::string& current,
                                        std::string& previous) {
    if (!previous.empty() && previous != current) {
      RCLCPP_INFO(get_logger(), "SENSOR_SOURCE %s %s -> %s",
                  label, previous.c_str(), current.c_str());
    }
    previous = current;
  };
  log_source_change("vx", optical_vx ? "kistler" : wheel_vx ? "wheel" : "none",
                    last_vx_source_log_state_);
  diag_pub_->publish(a);

  // State changes are rare, so report them immediately rather than polling logs.
  if (!last_reported_state_ || *last_reported_state_ != s) {
    const std::string message = "ESKF_STATE " + state.data;
    if (s == TrackingState::LOST) {
      RCLCPP_ERROR(get_logger(), "%s", message.c_str());
    } else if (s == TrackingState::DEGRADED) {
      RCLCPP_WARN(get_logger(), "%s", message.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "%s", message.c_str());
    }
    last_reported_state_ = s;
  }

  if (steady_now - last_health_summary_ >= std::chrono::seconds(1)) {
    const auto current_modes = modes_.get();
    const bool gnss_enabled = current_modes.use_gnss == 1 ||
        (current_modes.use_gnss == 2 &&
         modes_.gnssEnabled(planner_traj_, planner_s_, true));
    const auto color = [](const std::string& value) {
      if (value == "OK" || value == "ACTIVE" || value == "TRACKING" ||
          value == "RX" || value == "wheel" || value == "kistler" || value == "bosch" ||
          value == "vectornav") return "\033[32m";
      if (value == "WARN" || value == "WAIT" || value == "STALE" || value == "PAUSED")
        return "\033[33m";
      if (value == "BAD" || value == "LOST" || value == "NO_RX" ||
          value == "INVALID" || value == "none" || value == "FAULT")
        return "\033[31m";
      return "\033[90m";
    };
    const auto tagged = [&color](const char* name, const std::string& value) {
      return std::string(color(value)) + name + "=" + value + "\033[0m";
    };
    const auto receive_state = [&receives, sim_paused, steady_now](const char* name, bool enabled) {
      if (!enabled) return std::string("OFF");
      if (sim_paused) return std::string("PAUSED");
      const auto it = receives.find(name);
      if (it == receives.end() || it->second.received == 0) return std::string("NO_RX");
      const double age = std::chrono::duration<double>(steady_now - it->second.last_receive).count();
      const double timeout = std::string(name).rfind("IMU_", 0) == 0 ? 0.10 : 0.25;
      return age <= timeout ? std::string("RX") : std::string("STALE");
    };
    const auto accepted_fresh = [this, now_ns](const char* name, int64_t max_age_ns) {
      const auto it = health_.sources().find(name);
      return it != health_.sources().end() && it->second.last_good_ns > 0 &&
          now_ns - it->second.last_good_ns >= -25000000LL &&
          now_ns - it->second.last_good_ns <= max_age_ns;
    };
    const auto imu_channel = [&receive_state](const char* name, bool selected) {
      const auto state = receive_state(name, true);
      if (state != "RX") return state;
      return selected ? std::string("ACTIVE") : std::string("STANDBY");
    };
    const auto source_state = [this, &receive_state, now_ns, sim_paused](
        const char* name, const char* receive_name, bool enabled, bool selected,
        int64_t max_age_ns, bool standby_when_unselected) {
      if (!enabled) return std::string("OFF");
      if (sim_paused) return std::string("PAUSED");
      if (selected) return std::string("ACTIVE");
      const auto reception = receive_state(receive_name, true);
      if (reception != "RX") return reception;
      const auto it = health_.sources().find(name);
      if (it == health_.sources().end() || it->second.last_event_header_ns <= 0)
        return standby_when_unselected ? std::string("STANDBY") : std::string("WAIT");
      const auto& reason = it->second.last_reason;
      if (reason == "MODE_DISABLED" || reason == "AUTO_REGION_DISABLED" ||
          reason == "RESEARCH_FUSION_DISABLED") return std::string("OFF");
      if (reason == "KISTLER_VX_SELECTED") return std::string("STANDBY");
      const bool rejected_latest = reason.find("INVALID") != std::string::npos ||
          reason.find("MISMATCH") != std::string::npos ||
          reason.find("REJECT") != std::string::npos ||
          reason.find("FRAME") != std::string::npos ||
          reason.find("NAN") != std::string::npos;
      if (rejected_latest) return std::string("INVALID");
      if (standby_when_unselected) return std::string("STANDBY");
      if (it->second.last_good_ns > 0) {
        const int64_t age_ns = now_ns - it->second.last_good_ns;
        if (age_ns <= max_age_ns) return std::string("WAIT");
        if (age_ns <= 3000000000LL) return std::string("WARN");
        return std::string("STALE");
      }
      return it->second.rejected > 0 ? std::string("INVALID") : std::string("WAIT");
    };
    const bool kistler_enabled = current_modes.use_kistler;
    const bool wheel_enabled = current_modes.use_wheel_fallback;
    const bool vx_cache_fresh = have_velocity_ && last_velocity_stamp_ns_ > 0 &&
        now_ns - last_velocity_stamp_ns_ >= -25000000LL &&
        now_ns - last_velocity_stamp_ns_ <= kVelocityArbitrationWindowNs;
    const std::string vx_source = !vx_cache_fresh ? "none"
        : last_velocity_from_wheel_ ? "wheel" : "kistler";
    const bool vy_fused = current_modes.use_kistler && research_kistler_vy_enabled_ &&
        have_lateral_ && last_fused_kistler_vy_stamp_ns_ > 0 &&
        now_ns - last_fused_kistler_vy_stamp_ns_ >= -25000000LL &&
        now_ns - last_fused_kistler_vy_stamp_ns_ <= kVelocityArbitrationWindowNs;
    const std::string vy_source = vy_fused ? "kistler" : "none";
    const auto selected_imu = imu_input_->source();
    const char* overall_color = s == TrackingState::TRACKING ? "\033[32m"
        : s == TrackingState::DEGRADED ? "\033[33m"
        : s == TrackingState::LOST ? "\033[31m" : "\033[90m";
    RCLCPP_INFO(get_logger(),
        "%sESKF health %s\033[0m %s %s %s %s %s %s %s active=%s clock=%s",
        overall_color, state.data.c_str(),
        tagged("Bosch", imu_channel("IMU_BOSCH", selected_imu == ImuSource::BOSCH)).c_str(),
        tagged("VectorNav", imu_channel("IMU_VECTORNAV", selected_imu == ImuSource::VECTORNAV)).c_str(),
        tagged("Kistler", source_state("KISTLER", "KISTLER", kistler_enabled,
              vx_source == "kistler" || vy_fused, kVelocityArbitrationWindowNs, true)).c_str(),
        tagged("Wheel", source_state("WHEEL", "WHEEL", wheel_enabled,
              vx_source == "wheel", kVelocityArbitrationWindowNs, true)).c_str(),
        tagged("LiDAR", source_state("LIDAR", "LIDAR", current_modes.use_lidar_pose,
              accepted_fresh("LIDAR", 1000000000LL), 1000000000LL, false)).c_str(),
        tagged("GNSS", source_state("GNSS", "GNSS", gnss_enabled,
              accepted_fresh("GNSS", 3000000000LL), 3000000000LL, false)).c_str(),
        tagged("VX", vx_source).c_str(), active_ ? "YES" : "NO",
        sim_paused ? "PAUSED" : "RUNNING");
    last_health_summary_ = steady_now;
  }

  if (steady_now - last_imu_summary_ >= std::chrono::seconds(1)) {
    uint64_t receive_count = 0;
    uint64_t queue_dropped = 0;
    uint64_t input_dropped = 0;
    size_t queue_max_depth = 0;
    double receive_gap_ms = 0.0;
    double queue_wait_ms = 0.0;
    double input_wait_ms = 0.0;
    double oldest_input_age_ms = 0.0;
    {
      std::lock_guard<std::mutex> queue_lock(imu_queue_mutex_);
      receive_count = imu_receive_count_window_;
      queue_dropped = imu_queue_dropped_window_;
      input_dropped = input_queue_dropped_window_;
      queue_max_depth = max_imu_queue_depth_window_;
      receive_gap_ms = max_imu_receive_gap_ms_window_;
      queue_wait_ms = max_imu_queue_wait_ms_window_;
      input_wait_ms = max_input_queue_wait_ms_window_;
      if (!imu_queue_.empty()) {
        oldest_input_age_ms = std::chrono::duration<double, std::milli>(
            steady_now - imu_queue_.front().received).count();
      }
      imu_receive_count_window_ = 0;
      imu_queue_dropped_window_ = 0;
      input_queue_dropped_window_ = 0;
      max_imu_queue_depth_window_ = imu_queue_.size();
      max_imu_receive_gap_ms_window_ = 0.0;
      max_imu_queue_wait_ms_window_ = 0.0;
      max_input_queue_wait_ms_window_ = 0.0;
    }
    std::ostringstream imu_reason_summary;
    for (const auto& [reason, count] : imu_selection_reasons_window_) {
      if (imu_reason_summary.tellp() > 0) {
        imu_reason_summary << ',';
      }
      imu_reason_summary << reason << '=' << count;
    }
    const std::string imu_reason_text =
        imu_reason_summary.tellp() > 0 ? imu_reason_summary.str() : "none";
    if (std::getenv("ESKF_RESEARCH_DIAGNOSTICS") != nullptr) RCLCPP_INFO(get_logger(),
                "IMU_CALLBACK_DIAG received=%lu processed=%lu bosch=%lu vectornav=%lu "
                "max_receive_gap_ms=%.3f queue_wait_ms=%.3f queue_max=%zu queue_dropped=%lu "
                "input_wait_ms=%.3f oldest_input_age_ms=%.3f input_dropped=%lu "
                "max_callback_gap_ms=%.3f imu_callback_ms=%.3f max_lock_wait_ms=%.3f "
                "header_gap_ms_bosch=%.3f header_gap_ms_vectornav=%.3f "
                "replay_max_ms=%.3f replay_source=%s replay_event_id=%lu replayed=%zu "
                "pending_retry_ms=%.3f pending_retry_events=%lu imu_reasons=%s "
                "selected_imu_stamp_ns=%ld filter_stamp_ns=%ld time_regressions=%lu selected=%s",
                static_cast<unsigned long>(receive_count),
                static_cast<unsigned long>(imu_callback_count_window_),
                static_cast<unsigned long>(bosch_callback_count_window_),
                static_cast<unsigned long>(vectornav_callback_count_window_),
                receive_gap_ms,
                queue_wait_ms,
                queue_max_depth,
                static_cast<unsigned long>(queue_dropped),
                input_wait_ms,
                oldest_input_age_ms,
                static_cast<unsigned long>(input_dropped),
                max_imu_callback_gap_ms_window_,
                max_imu_callback_elapsed_ms_window_,
                max_imu_lock_wait_ms_window_,
                max_bosch_header_gap_ms_window_,
                max_vectornav_header_gap_ms_window_,
                max_replay_elapsed_ms_window_,
                max_replay_source_window_.empty() ? "none" : max_replay_source_window_.c_str(),
                static_cast<unsigned long>(max_replay_event_id_window_),
                max_replay_event_count_window_,
                max_pending_retry_elapsed_ms_window_,
                static_cast<unsigned long>(pending_retry_events_window_),
                imu_reason_text.c_str(),
                static_cast<long>(imu_input_->lastOutputStamp()),
                static_cast<long>(replay_->current().x.stamp_ns),
                static_cast<unsigned long>(imu_header_time_regressions_window_),
                imu_input_->source() == ImuSource::BOSCH       ? "bosch"
                : imu_input_->source() == ImuSource::VECTORNAV ? "vectornav"
                                                               : "none");
    imu_callback_count_window_ = 0;
    bosch_callback_count_window_ = 0;
    vectornav_callback_count_window_ = 0;
    max_imu_callback_gap_ms_window_ = 0.0;
    max_imu_callback_elapsed_ms_window_ = 0.0;
    max_imu_lock_wait_ms_window_ = 0.0;
    max_imu_header_gap_ms_window_ = 0.0;
    max_bosch_header_gap_ms_window_ = 0.0;
    max_vectornav_header_gap_ms_window_ = 0.0;
    max_replay_elapsed_ms_window_ = 0.0;
    max_pending_retry_elapsed_ms_window_ = 0.0;
    pending_retry_events_window_ = 0;
    imu_selection_reasons_window_.clear();
    max_replay_source_window_.clear();
    max_replay_event_id_window_ = 0;
    max_replay_event_count_window_ = 0;
    imu_header_time_regressions_window_ = 0;
    last_imu_summary_ = steady_now;
  }
  if (steady_now - last_lidar_summary_ >= std::chrono::seconds(1)) {
    const auto source = health_.sources().find("LIDAR");
    const uint64_t cumulative_fused = source == health_.sources().end() ? 0 : source->second.accepted;
    const uint64_t cumulative_rejected = source == health_.sources().end() ? 0 : source->second.rejected;
    const auto modes = modes_.get();
    const bool gnss_enabled = modes.use_gnss == 1 ||
        (modes.use_gnss == 2 && modes_.gnssEnabled(planner_traj_, planner_s_, true));
    const char* phase = !init_.ready() ? "WAIT_INIT"
        : sim_paused ? "PAUSED" : !active_ ? "WAIT_ACTIVE"
        : !health_.hasAcceptedPosition(modes.use_lidar_pose, gnss_enabled)
            ? "WAIT_FIRST_POSITION" : "RUNNING";
    std::string reject_reason = "none";
    uint64_t reject_count = 0;
    for (const auto& item : lidar_reject_reasons_window_) {
      if (item.second > reject_count) {
        reject_reason = item.first;
        reject_count = item.second;
      }
    }
    std::string covariance = "none";
    if (last_lidar_fused_stamp_ns_ > 0 &&
        now_ns - last_lidar_fused_stamp_ns_ >= -25000000LL &&
        now_ns - last_lidar_fused_stamp_ns_ <= 3000000000LL &&
        last_lidar_fused_covariance_.allFinite()) {
      char value[128];
      std::snprintf(value, sizeof(value), "[%.4g,%.4g,%.4g]",
                    last_lidar_fused_covariance_.x(),
                    last_lidar_fused_covariance_.y(),
                    last_lidar_fused_covariance_.z());
      covariance = value;
    }
    const auto imu_source = imu_input_->source();
    const char* imu_name = imu_source == ImuSource::BOSCH ? "Bosch"
        : imu_source == ImuSource::VECTORNAV ? "VectorNav" : "none";
    const char* vx_name = have_velocity_ && last_velocity_stamp_ns_ > 0 &&
        now_ns - last_velocity_stamp_ns_ >= -25000000LL &&
        now_ns - last_velocity_stamp_ns_ <= kVelocityArbitrationWindowNs
            ? (last_velocity_from_wheel_ ? "Wheel" : "Kistler") : "none";
    const char* vy_name = current_modes.use_kistler && research_kistler_vy_enabled_ &&
        have_lateral_ && last_fused_kistler_vy_stamp_ns_ > 0 &&
        now_ns - last_fused_kistler_vy_stamp_ns_ >= -25000000LL &&
        now_ns - last_fused_kistler_vy_stamp_ns_ <= kVelocityArbitrationWindowNs
            ? "Kistler" : "none";
    const std::string nis = std::isfinite(last_lidar_fused_nis_)
        ? std::to_string(last_lidar_fused_nis_) : "none";
    const int64_t committed_imu_ns = replay_->currentImu().stamp_ns;
    const double committed_imu_age_ms = committed_imu_ns > 0
        ? (now_ns - committed_imu_ns) * 1e-6
        : std::numeric_limits<double>::infinity();
    const std::string imu_age = std::isfinite(committed_imu_age_ms)
        ? std::to_string(committed_imu_age_ms) : "unavailable";
    RCLCPP_INFO(get_logger(),
        "ESKF fusion %s IMU=%s frontier_age_ms=%s VX=%s VY=%s "
        "LiDAR=fused/rejected/deferred:%lu/%lu/%lu Rxyz=%s NIS=%s reject=%s:%lu",
        phase, imu_name, imu_age.c_str(), vx_name, vy_name,
        static_cast<unsigned long>(lidar_fused_window_),
        static_cast<unsigned long>(lidar_rejected_window_),
        static_cast<unsigned long>(lidar_deferred_window_), covariance.c_str(), nis.c_str(),
        reject_reason.c_str(), static_cast<unsigned long>(reject_count));
    if (std::getenv("ESKF_RESEARCH_DIAGNOSTICS") != nullptr) RCLCPP_INFO(get_logger(),
                "LiDAR 1s summary: fused=%lu rejected=%lu deferred=%lu cumulative=%lu/%lu",
                static_cast<unsigned long>(lidar_fused_window_),
                static_cast<unsigned long>(lidar_rejected_window_),
                static_cast<unsigned long>(lidar_deferred_window_),
                static_cast<unsigned long>(cumulative_fused),
                static_cast<unsigned long>(cumulative_rejected));
    if (std::getenv("ESKF_RESEARCH_DIAGNOSTICS") != nullptr && lidar_rejected_window_ > 0) {
      std::ostringstream reasons;
      bool first = true;
      for (const auto& item : lidar_reject_reasons_window_) {
        reasons << (first ? "" : ",") << item.first << "=" << item.second;
        first = false;
      }
      RCLCPP_ERROR(get_logger(), "LiDAR final rejects this second: %s", reasons.str().c_str());
    }
    if (std::getenv("ESKF_RESEARCH_DIAGNOSTICS") != nullptr && lidar_deferred_window_ > 0) {
      RCLCPP_WARN(get_logger(), "LiDAR events deferred for IMU coverage this second: %lu",
                  static_cast<unsigned long>(lidar_deferred_window_));
    }
    lidar_fused_window_ = 0;
    lidar_rejected_window_ = 0;
    lidar_deferred_window_ = 0;
    lidar_reject_reasons_window_.clear();
    last_lidar_summary_ = steady_now;
  }
}
} // namespace eskf_localizer
