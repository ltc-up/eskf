#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <cstdio>
#include <iomanip>
#include <sstream>
#include <utility>

#include "eskf_localizer/ros/eskf_node.hpp"
#include "eskf_localizer/adapters/message_utils.hpp"

namespace eskf_localizer {
using std::placeholders::_1;

namespace {

/// Existing fixed ENU origin used by the VectorNav position adapter, degrees/metres.
constexpr double kGnssOriginLatitudeDeg = 24.4710399;
constexpr double kGnssOriginLongitudeDeg = 54.605548;
constexpr double kGnssOriginAltitudeM = 0.0;
/// global_init publishes the pose only after BBS/NDT succeeds, with Header=publish time.
/// Five seconds allows callback/compute scheduling while rejecting an old transient-local latch.
constexpr int64_t kGlobalInitPoseFreshnessNs = 5000000000LL;
/// Bounded receive-to-filter FIFO for all sensor and initialization events.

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

/** @brief Create sensor subscriptions with their required QoS and Header-time callbacks. */
void EskfNode::createSubscriptions()
{
  for (const char* source : {"IMU_BOSCH",
                             "IMU_VECTORNAV",
                             "LIDAR",
                             "GNSS",
                             "KISTLER",
                             "KISTLER_STATUS",
                             "WHEEL",
                             "LEGACY_WHEEL_TWIST",
                             "LEGACY_WHEEL_RAW"}) {
    estimator_->expectSource(source);
    if (shadow_estimator_) {
      shadow_estimator_->expectSource(source);
    }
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
  bosch_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      get_parameter("topics.bosch_imu").as_string(),
      imu_qos,
      [this](sensor_msgs::msg::Imu::SharedPtr x) {
        const auto epoch = input_epoch_.load(std::memory_order_acquire);
        const auto received = std::chrono::steady_clock::now();
        estimator_->recordReceived("IMU_BOSCH", received);
        if (shadow_estimator_) {
          shadow_estimator_->recordReceived("IMU_BOSCH", received);
        }
        if (x->header.frame_id == "imu_bosch") {
          enqueueImu(bosch_adapter_->bosch(*x), true, epoch);
        } else {
          const auto stamp = stampNs(x->header.stamp);
          enqueueInput(epoch,
              [this, stamp] {
                std::lock_guard<std::mutex> lock(mutex_);
                estimator_->record("IMU_BOSCH", false, stamp, "FRAME_INVALID");
                if (shadow_estimator_) {
                  shadow_estimator_->record("IMU_BOSCH", false, stamp, "FRAME_INVALID");
                }
              },
              false,
              nullptr);
        }
      },
      imu_options);
  vn_imu_sub_ = create_subscription<vectornav_msgs::msg::ImuGroup>(
      get_parameter("topics.vectornav_imu").as_string(),
      rclcpp::SensorDataQoS().keep_last(100),
      [this](vectornav_msgs::msg::ImuGroup::SharedPtr x) {
        const auto epoch = input_epoch_.load(std::memory_order_acquire);
        const auto received = std::chrono::steady_clock::now();
        estimator_->recordReceived("IMU_VECTORNAV", received);
        if (shadow_estimator_) {
          shadow_estimator_->recordReceived("IMU_VECTORNAV", received);
        }
        if (x->header.frame_id == "vectornav") {
          enqueueImu(vectornav_adapter_->vectorNav(*x), false, epoch);
        } else {
          const auto stamp = stampNs(x->header.stamp);
          enqueueInput(epoch,
              [this, stamp] {
                std::lock_guard<std::mutex> lock(mutex_);
                estimator_->record("IMU_VECTORNAV", false, stamp, "FRAME_INVALID");
                if (shadow_estimator_) {
                  shadow_estimator_->record("IMU_VECTORNAV", false, stamp, "FRAME_INVALID");
                }
              },
              false,
              nullptr);
        }
      },
      imu_options);
  lidar_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      get_parameter("topics.lidar_pose").as_string(),
      10,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr x) {
        const auto epoch = input_epoch_.load(std::memory_order_acquire);
        enqueueInput(epoch, [this, x] { onLidar(x); }, false, "LIDAR");
      });
  gnss_sub_ = create_subscription<vectornav_msgs::msg::GpsGroup>(
      get_parameter("topics.gnss").as_string(),
      10,
      [this](vectornav_msgs::msg::GpsGroup::SharedPtr x) {
        const auto epoch = input_epoch_.load(std::memory_order_acquire);
        enqueueInput(epoch, [this, x] { onGnss(x); }, false, "GNSS");
      });
  kistler_sub_ = create_subscription<eav25_bsu_msgs::msg::Kistler>(
      get_parameter("topics.kistler").as_string(),
      rclcpp::SensorDataQoS(),
      [this](eav25_bsu_msgs::msg::Kistler::SharedPtr x) {
        const auto epoch = input_epoch_.load(std::memory_order_acquire);
        enqueueInput(epoch, [this, x] { onKistler(x); }, false, "KISTLER");
      });
  kistler_status_sub_ = create_subscription<eav25_bsu_msgs::msg::KistlerStatus>(
      get_parameter("topics.kistler_status").as_string(),
      rclcpp::SensorDataQoS(),
      [this](eav25_bsu_msgs::msg::KistlerStatus::SharedPtr x) {
        const auto epoch = input_epoch_.load(std::memory_order_acquire);
        enqueueInput(epoch,
            [this, x] {
              std::lock_guard<std::mutex> l(mutex_);
              velocity_adapter_.setStatus(stampNs(x->header.stamp), x->stst);
            },
            false,
            "KISTLER_STATUS");
      });
  wheel_sub_ = create_subscription<eav26_bsu_msgs::msg::WheelSpeed>(
      get_parameter("topics.wheel").as_string(),
      10,
      [this](eav26_bsu_msgs::msg::WheelSpeed::SharedPtr x) {
        const auto epoch = input_epoch_.load(std::memory_order_acquire);
        enqueueInput(epoch, [this, x] { onWheel(x); }, false, "WHEEL");
      });
  legacy_wheel_sub_ = create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
      get_parameter("topics.legacy_wheel_twist").as_string(),
      10,
      [this](geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr x) {
        const auto epoch = input_epoch_.load(std::memory_order_acquire);
        enqueueInput(epoch, [this, x] { onLegacyWheelTwist(x); }, false, "LEGACY_WHEEL_TWIST");
      });
  legacy_wheel_source_sub_ = create_subscription<eav25_bsu_msgs::msg::Wheels_Speed_01>(
      get_parameter("topics.legacy_wheel_source").as_string(),
      rclcpp::SensorDataQoS(),
      [this](eav25_bsu_msgs::msg::Wheels_Speed_01::SharedPtr x) {
        const auto epoch = input_epoch_.load(std::memory_order_acquire);
        enqueueInput(epoch, [this, x] { onLegacyWheelSource(x); }, false, "LEGACY_WHEEL_RAW");
      });
  steering_sub_ = create_subscription<eav26_bsu_msgs::msg::PsaStatus>(
      get_parameter("topics.steering").as_string(),
      10,
      [this](eav26_bsu_msgs::msg::PsaStatus::SharedPtr x) {
        const auto epoch = input_epoch_.load(std::memory_order_acquire);
        enqueueInput(epoch,
            [this, x] {
              std::lock_guard<std::mutex> l(mutex_);
              steering_rad_ = x->actual_pos_rad;
            },
            false,
            "STEERING");
      });
  planner_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
      get_parameter("topics.planner_s").as_string(),
      10,
      [this](std_msgs::msg::Float32MultiArray::SharedPtr x) {
        const auto epoch = input_epoch_.load(std::memory_order_acquire);
        if (x->data.size() < 4) {
          return;
        }
        enqueueInput(epoch,
            [this, x] {
              std::lock_guard<std::mutex> l(mutex_);
              planner_traj_ = x->data[1];
              planner_s_ = x->data[3];
            },
            false,
            "PLANNER");
      });
  // global_init keeps its latest successful pose as a transient-local sample;
  // request matching durability so an ESKF started later can initialize from it.
  const auto init_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  init_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      get_parameter("topics.initial_pose").as_string(),
      init_qos,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr x) {
        const auto epoch = input_epoch_.load(std::memory_order_acquire);
        enqueueInput(epoch, [this, x] { onInitialPose(x); }, false, nullptr, true);
      });
  const auto debug_pose_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  global_init_final_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/global_init/debug/final_pose",
      debug_pose_qos,
      [this](geometry_msgs::msg::PoseStamped::SharedPtr x) {
        const auto epoch = input_epoch_.load(std::memory_order_acquire);
        enqueueInput(epoch, [this, x] { onGlobalInitFinalPose(x); }, false, nullptr, true);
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
          if (active_ || activation_requested_) {
            RCLCPP_INFO(get_logger(), "ESKF publication disabled; filtering continues");
          }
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
            if (shadow_first_mismatch_.empty()) {
              shadow_first_mismatch_ = "SERVICE_MODE_SET:" + shadow_reason;
            }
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
            RCLCPP_INFO(get_logger(),
                        "ESKF fusion mode LiDAR=%s GNSS=%d",
                        m.use_lidar_pose ? "ON" : "OFF",
                        m.use_gnss);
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

/**
 * @brief Initialize replay exactly once after both the accepted pose and selected IMU exist.
 * @note The state is formed at the IMU reference point using the cached base lever arm.
 */
void EskfNode::tryInitialize()
{
  if (!estimator_->haveImu()) {
    return;
  }
  estimator_->initializeIfReady();
  if (shadow_estimator_) {
    shadow_estimator_->initializeIfReady();
    compareShadowState("INITIALIZE");
  }
  logInitializationReport();
  if (activation_requested_) {
    tryActivate();
  }
}

/** @brief Fulfil a persistent activation request once health is satisfied. Caller holds mutex_. */
bool EskfNode::tryActivate()
{
  if (active_) {
    return true;
  }
  if (!activation_requested_) {
    return false;
  }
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
  if (formal_100hz_) {
    last_formal_output_ns_ = estimator_->current().x.stamp_ns;
  }
  RCLCPP_INFO(
      get_logger(), "ESKF publication activated state=%s", trackingStateName(activation.state));
  return true;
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
  if (!estimator_->relocalize(request, reason)) {
    return false;
  }
  if (shadow_estimator_) {
    std::string shadow_reason;
    if (!shadow_estimator_->relocalize(request, shadow_reason)) {
      ++shadow_mismatch_count_;
      if (shadow_first_mismatch_.empty()) {
        shadow_first_mismatch_ = "RELOCALIZE:" + shadow_reason;
      }
    }
    compareShadowState("RELOCALIZE", static_cast<uint64_t>(request.pose_stamp_ns));
  }
  if (output_predictor_) {
    output_predictor_->reset(estimator_->current(), estimator_->currentImu());
  }
  next_output_ns_ = 0;
  velocity_adapter_ = {};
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
  if (formal_100hz_) {
    last_formal_output_ns_ = estimator_->current().x.stamp_ns;
  }
  RCLCPP_WARN(get_logger(),
              "ESKF_RELOCALIZED pose_header_ns=%ld epoch_imu_ns=%ld pending_cleared=1",
              static_cast<long>(request.pose_stamp_ns),
              static_cast<long>(estimator_->current().x.stamp_ns));
  return true;
}

/** @brief Apply operator-requested relocation without treating transient-local repeats as commands.
 */
void EskfNode::onRelocalize(const std::shared_ptr<eskf_localizer::srv::Relocalize::Request> request,
                            std::shared_ptr<eskf_localizer::srv::Relocalize::Response> response)
{
  std::lock_guard<std::mutex> lock(mutex_);
  response->success = resetToPose(request->pose, request->stationary_confirmed, response->reason);
  if (!response->success) {
    RCLCPP_ERROR(get_logger(), "ESKF_RELOCALIZE_REJECTED reason=%s", response->reason.c_str());
  }
}

/** @brief Combine observation freshness with selected-IMU availability. */
int64_t EskfNode::activeElapsedNs(int64_t now_ns,
                                  std::chrono::steady_clock::time_point steady_now) const
{
  if (get_parameter("use_sim_time").as_bool() && active_since_ros_ns_ > 0) {
    return std::max<int64_t>(0, now_ns - active_since_ros_ns_);
  }
  if (active_since_steady_.time_since_epoch().count() > 0) {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(steady_now - active_since_steady_)
        .count();
  }
  return 0;
}

TrackingState EskfNode::trackingState(int64_t now_ns) const
{
  return estimator_->trackingState(now_ns,
                                   active_,
                                   activeElapsedNs(now_ns, std::chrono::steady_clock::now()),
                                   planner_traj_,
                                   planner_s_);
}

/** @brief Distinguish a paused simulated clock from a real sensor outage. */
bool EskfNode::updateSimulationClockState(int64_t now_ns,
                                          std::chrono::steady_clock::time_point steady_now)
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

bool EskfNode::addEvent(const SensorEvent& event,
                        const std::string& source,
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
      if (shadow_first_mismatch_.empty()) {
        shadow_first_mismatch_ = source + ":generated event id mismatch";
      }
    }
  }
  consumeSubmission(report);
  return report.accepted;
}

void EskfNode::consumeSubmission(const StateEstimator::Submission& report)
{
  max_replay_elapsed_ms_window_ = std::max(max_replay_elapsed_ms_window_, report.max_replay_ms);
  if (report.lidar_deferred) {
    ++lidar_deferred_window_;
    RCLCPP_WARN_THROTTLE(get_logger(),
                         *get_clock(),
                         1000,
                         "LiDAR delayed for IMU coverage: %s",
                         report.deferred_reason.c_str());
  }
  for (const auto& completed : report.completed) {
    recordEventResult(completed);
  }
}

/**
 * @brief Resolve the 100 ms Kistler/Wheel arbitration window using sensor timestamps.
 * @param now_ns Current selected IMU Header time, not callback wall time.
 */
void EskfNode::publishVelocityReports(const StateEstimator::VelocityReports& reports)
{
  for (const auto& report : reports.reports) {
    consumeSubmission(report);
  }
}

/** @brief Timestamp and enqueue an IMU message without waiting for filter processing. */
void EskfNode::enqueueImu(const ImuSample& sample, bool is_bosch, uint64_t epoch)
{
  enqueueInput(epoch, [this, sample, is_bosch] { onImu(sample, is_bosch); }, true, nullptr);
}

/** @brief Keep ROS reception short; the compute timer is the sole sensor-event writer. */
void EskfNode::enqueueInput(uint64_t epoch,
                            std::function<void()> process,
                            bool is_imu,
                            const char* source,
                            bool control)
{
  const auto received = std::chrono::steady_clock::now();
  if (source != nullptr) {
    estimator_->recordReceived(source, received);
  }
  if (source != nullptr && shadow_estimator_) {
    shadow_estimator_->recordReceived(source, received);
  }
  // A callback queued before a pose reset belongs to the previous estimator epoch.
  {
    std::lock_guard<std::mutex> lock(imu_queue_mutex_);
    if (epoch != input_epoch_.load(std::memory_order_acquire)) {
      ++input_queue_dropped_window_;
      return;
    }
    if (is_imu && last_imu_receive_entry_) {
      max_imu_receive_gap_ms_window_ = std::max(
          max_imu_receive_gap_ms_window_,
          std::chrono::duration<double, std::milli>(received - *last_imu_receive_entry_).count());
    }
    if (is_imu) {
      last_imu_receive_entry_ = received;
      ++imu_receive_count_window_;
    }
    // Reserve one scan/result pair. Keep FIFO ordering across both topics.
    if (imu_queue_.size() >= inputLimit(control)) {
      if (control) {
        RCLCPP_ERROR(get_logger(), "INITIALIZATION_QUEUE_FULL retry global initialization");
      }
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
  const auto ros_ns = now().nanoseconds();
  const bool rewind = ros_ns < last_compute_ros_ns_;
  last_compute_ros_ns_ = ros_ns;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (rewind) {
      {
        std::lock_guard<std::mutex> queue_lock(imu_queue_mutex_);
        ++input_epoch_;
        imu_queue_.clear();
      }
      velocity_adapter_ = {};
      RCLCPP_ERROR(get_logger(), "CLOCK_REWIND: reinitialize cold node or restart running node");
      active_ = activation_requested_ = false;
      output_->setPublishingEnabled(false);
    }
    if (estimator_->expireInitialPose(started, rewind)) {
      logInitializationReport();
    }
    if (shadow_estimator_) {
      shadow_estimator_->expireInitialPose(started, rewind);
    }
  }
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
                                       std::chrono::steady_clock::now() - queued.received)
                                       .count();
      max_input_queue_wait_ms_window_ = std::max(max_input_queue_wait_ms_window_, queue_wait_ms);
      if (queued.is_imu) {
        max_imu_queue_wait_ms_window_ = std::max(max_imu_queue_wait_ms_window_, queue_wait_ms);
      }
    }
    if (queued.epoch != input_epoch_.load(std::memory_order_acquire)) {
      continue;
    }
    // Run callbacks without the queue lock: sensor handlers acquire the estimator lock.
    event_received_ = queued.received;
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
    for (size_t i = 0; i < sample_count; ++i) {
      same_selection =
          same_selection && selection.samples[i].stamp_ns == shadow_selection.samples[i].stamp_ns &&
          (selection.samples[i].omega - shadow_selection.samples[i].omega).norm() == 0.0 &&
          (selection.samples[i].force - shadow_selection.samples[i].force).norm() == 0.0;
    }
    if (!same_selection) {
      ++shadow_mismatch_count_;
      if (shadow_first_mismatch_.empty()) {
        shadow_first_mismatch_ = "IMU_SOURCE_SELECTION_MISMATCH";
      }
    }
  }
  if (selection.switched) {
    RCLCPP_WARN(get_logger(),
                "IMU source changed to %s at Header %.9f (%s, calibrated pairs=%d)",
                selection.source == ImuSource::BOSCH ? "Bosch" : "VectorNav",
                selection.samples.front().stamp_ns * 1e-9,
                selection.reason.c_str(),
                estimator_->imuCalibrationPairs());
  }
  for (size_t selected_index = 0; selected_index < selection.samples.size(); ++selected_index) {
    const auto& selected = selection.samples[selected_index];
    const auto event_steady = event_received_;
    const auto step = estimator_->processSelectedImu(selected, event_steady);
    StateEstimator::ImuStep shadow_step;
    if (shadow_estimator_ && selected_index < shadow_selection.samples.size()) {
      shadow_step = shadow_estimator_->processSelectedImu(shadow_selection.samples[selected_index],
                                                          event_steady);
      compareShadowSubmissions("IMU", step.submissions, shadow_step.submissions);
      if (step.processed != shadow_step.processed ||
          step.initialized_now != shadow_step.initialized_now) {
        ++shadow_mismatch_count_;
        if (shadow_first_mismatch_.empty()) {
          shadow_first_mismatch_ = "IMU_STEP_MISMATCH";
        }
      }
      compareShadowState(
          "IMU", selected.stamp_ns, step.processed, step.processed ? "COMMITTED" : "NOT_COMMITTED");
    }
    if (step.initialized_now) {
      logInitializationReport();
    }
    for (const auto& report : step.submissions) {
      consumeSubmission(report);
    }
    if (!step.processed) {
      continue;
    }
    if (!step.submissions.empty() && step.submissions.front().accepted) {
      const auto primary_retry = estimator_->retryDeferredAfterImu();
      if (shadow_estimator_) {
        const auto shadow_retry = shadow_estimator_->retryDeferredAfterImu();
        compareShadowSubmissions("IMU_RETRY", {primary_retry}, {shadow_retry});
      }
      consumeSubmission(primary_retry);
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
        if (seed_trace_file_.is_open() && seed_trace_file_) {
          const auto wall_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                   std::chrono::system_clock::now().time_since_epoch())
                                   .count();
          const Eigen::Quaterniond q(current.x.R);
          seed_trace_file_ << std::setprecision(17) << ++seed_trace_sequence_ << ',' << wall_ns
                           << ',' << now().nanoseconds() << ',' << current.x.stamp_ns << ','
                           << step.selected.stamp_ns << ',' << current.x.p.x() << ','
                           << current.x.p.y() << ',' << current.x.p.z() << ',' << q.x() << ','
                           << q.y() << ',' << q.z() << ',' << q.w();
          for (int i = 0; i < 15; ++i) {
            for (int j = 0; j < 15; ++j) {
              seed_trace_file_ << ',' << current.P(i, j);
            }
          }
          seed_trace_file_ << '\n';
        }
        last_seed_output_ns_ = current.x.stamp_ns;
      }
      if (formal_100hz_ && (last_formal_output_ns_ == 0 ||
                            current.x.stamp_ns / period_ns > last_formal_output_ns_ / period_ns)) {
        output_->publishEstimate(current, selected);
        last_formal_output_ns_ = current.x.stamp_ns;
      }
    }
    publishScheduledCandidate(step.selected, selection.switched);
  }
  if (activation_requested_) {
    tryActivate();
  }
}

/**
 * @brief Accept the first valid map/base pose or a stopped global_init retry.
 * @param m Successful global_init output; its unchanged Header is used for freshness/provenance.
 */
void EskfNode::onInitialPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr m)
{
  if (m->header.frame_id != "map") {
    RCLCPP_WARN(get_logger(),
                "INITIAL_POSE_IGNORED reason=FRAME_ID_NOT_MAP frame=%s",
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
    if (now_ns <= 0) {
      RCLCPP_WARN(get_logger(), "INITIAL_POSE_IGNORED reason=CLOCK_NOT_READY");
      return;
    }
    const bool manual_current = pose_stamp_ns == 0;
    if (!std::isfinite(m->pose.pose.position.x) || !std::isfinite(m->pose.pose.position.y) ||
        !std::isfinite(m->pose.pose.position.z) ||
        (!manual_current &&
         (pose_stamp_ns < 0 || pose_stamp_ns > now_ns || now_ns - pose_stamp_ns > kGlobalInitPoseFreshnessNs))) {
      RCLCPP_WARN(get_logger(), "INITIAL_POSE_IGNORED reason=INVALID_POSITION_OR_STAMP");
      return;
    }
    std::lock_guard<std::mutex> l(mutex_);
    // global_init publishes only a successful result, with Header=publication
    // time. Its transient-local sample initializes startup; a later, newer
    // success is the existing operator retry path while stationary.
    if (manual_current && estimator_->initialized()) {
      RCLCPP_WARN(get_logger(), "INITIAL_POSE_IGNORED reason=ALREADY_INITIALIZED_USE_RELOCALIZE");
      return;
    }
    if (!manual_current && pose_stamp_ns <= estimator_->lastRelocalizedPose()) {
      RCLCPP_WARN(
          get_logger(),
          "INITIAL_POSE_IGNORED reason=RESULT_NOT_NEW pose_header_ns=%ld last_header_ns=%ld",
          static_cast<long>(pose_stamp_ns),
          static_cast<long>(estimator_->lastRelocalizedPose()));
      return;
    }
    if (estimator_->initialized()) {
      std::string reason;
      if (!resetToPose(*m, true, reason)) {
        RCLCPP_WARN(get_logger(),
                    "GLOBAL_INIT_RETRY_REJECTED reason=%s pose_header_ns=%ld",
                    reason.c_str(),
                    static_cast<long>(pose_stamp_ns));
        return;
      }
      RCLCPP_WARN(get_logger(),
                  "GLOBAL_INIT_RETRY_ACCEPTED pose_header_ns=%ld",
                  static_cast<long>(pose_stamp_ns));
      return;
    }
    estimator_->acceptInitialPose(
        Eigen::Vector3d(m->pose.pose.position.x, m->pose.pose.position.y, m->pose.pose.position.z),
        Q.toRotationMatrix(),
        pose_stamp_ns, event_received_);
    if (shadow_estimator_) {
      const bool accepted = shadow_estimator_->acceptInitialPose(
          Eigen::Vector3d(
              m->pose.pose.position.x, m->pose.pose.position.y, m->pose.pose.position.z),
          Q.toRotationMatrix(),
          pose_stamp_ns, event_received_);
      compareShadowState("INITIAL_POSE",
                         static_cast<uint64_t>(pose_stamp_ns),
                         accepted,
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
    if (!estimator_->initialized() && estimator_->initializationReport().rejection.empty()) {
      RCLCPP_INFO(get_logger(), "INITIALIZATION_WAITING_FOR_IMU");
    }
  } catch (const std::invalid_argument& error) {
    RCLCPP_WARN(get_logger(), "INITIAL_POSE_IGNORED reason=%s", error.what());
  }
}

/** @brief Convert and enqueue a map/base LiDAR pose using its scan Header time. */
void EskfNode::onLidar(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr m)
{
  if (!estimator_->modes().use_lidar_pose) {
    return;
  }
  std::lock_guard<std::mutex> l(mutex_);
  const uint64_t input_id = estimator_->nextEventId();
  const auto reserve_shadow_id = [&]() {
    if (!shadow_estimator_) {
      return;
    }
    const auto shadow_id = shadow_estimator_->nextEventId();
    if (shadow_id != input_id) {
      ++shadow_mismatch_count_;
      if (shadow_first_mismatch_.empty()) {
        shadow_first_mismatch_ = "LIDAR_EVENT_ID_RESERVATION";
      }
    }
  };
  const auto rejected_diagnostic = [&](const std::string& rejection) {
    if (!lidar_observation_pub_) {
      return;
    }
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header = m->header;
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "eskf_localizer/lidar_observation";
    status.level = 1;
    status.message = rejection;
    status.hardware_id = "unknown";
    const auto put = [&](const std::string& key, const std::string& value) {
      diagnostic_msgs::msg::KeyValue kv;
      kv.key = key;
      kv.value = value;
      status.values.push_back(kv);
    };
    put("observation_id", std::to_string(static_cast<uint64_t>(stampNs(m->header.stamp))));
    put("event_id", std::to_string(input_id));
    put("quality", "INVALID");
    put("quality_reason", rejection);
    put("dimension", "0");
    put("header_ns", std::to_string(stampNs(m->header.stamp)));
    put("matcher_valid", "missing");
    put("converged", "missing");
    put("fitness", "missing");
    put("match_score", "missing");
    std::ostringstream raw;
    raw << std::setprecision(17);
    for (double v : m->pose.covariance) {
      raw << v << ' ';
    }
    put("input_covariance", raw.str());
    put("update_R", "unavailable_no_linearization");
    put("reference_R", "unavailable_no_linearization");
    put("raw_innovation", "unavailable_no_historical_prior");
    put("nis", "unavailable");
    array.status.push_back(std::move(status));
    lidar_observation_pub_->publish(array);
  };
  if (!estimator_->initialized()) {
    estimator_->record("LIDAR", false, stampNs(m->header.stamp), "INITIALIZATION_NOT_READY");
    if (shadow_estimator_) {
      reserve_shadow_id();
      shadow_estimator_->record(
          "LIDAR", false, stampNs(m->header.stamp), "INITIALIZATION_NOT_READY");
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
  if (!lidar_adapter_.convert(*m, z, reason)) {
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
  z.observation_id = static_cast<uint64_t>(z.stamp_ns);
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
    if (shadow_estimator_) {
      shadow_estimator_->record("GNSS", false, z.stamp_ns, rejection);
    }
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
    if (shadow_estimator_) {
      shadow_estimator_->record("KISTLER", false, stampNs(m->header.stamp), "FRAME_INVALID");
    }
    return;
  }
  const double wheel_speed = estimator_->wheelSpeedAt(stampNs(m->header.stamp));
  auto checked = velocity_adapter_.checkedOptical(*m, wheel_speed);
  auto z = checked.measurement;
  z.variance_x = kistler_axis_variance_m2s2_[0];
  z.variance_y = kistler_axis_variance_m2s2_[1];
  if (!z.status_good) {
    estimator_->record("KISTLER", false, z.stamp_ns, checked.reason);
    if (shadow_estimator_) {
      shadow_estimator_->record("KISTLER", false, z.stamp_ns, checked.reason);
    }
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
  if (shadow_estimator_) {
    shadow_estimator_->observeGlobalInitScan(scan_stamp_ns);
  }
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
    if (shadow_estimator_) {
      shadow_estimator_->record("WHEEL", false, z.stamp_ns, "MESSAGE_INVALID");
    }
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
  if (!use_legacy_wheel_twist_.load() || !estimator_->modes().use_wheel_fallback) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  const auto measurement = velocity_adapter_.legacyTwist(*message);
  const auto callback_steady = event_received_;
  const auto reports = estimator_->processLegacyWheel(
      measurement, message->header.frame_id == "base_link", callback_steady);
  StateEstimator::VelocityReports shadow_reports;
  if (shadow_estimator_) {
    shadow_reports = shadow_estimator_->processLegacyWheel(
        measurement, message->header.frame_id == "base_link", callback_steady);
    compareShadowSubmissions("LEGACY_WHEEL", reports.reports, shadow_reports.reports);
  }
  publishVelocityReports(reports);
  if (reports.should_drain) {
    const auto primary_drain = estimator_->drainVelocity(measurement.stamp_ns);
    if (shadow_estimator_) {
      const auto shadow_drain = shadow_estimator_->drainVelocity(measurement.stamp_ns);
      compareShadowSubmissions("LEGACY_WHEEL_DRAIN", primary_drain.reports, shadow_drain.reports);
    }
    publishVelocityReports(primary_drain);
  }
}

/** Track EAV25 raw packet identity; conversion remains in the legacy node. */
void EskfNode::onLegacyWheelSource(const eav25_bsu_msgs::msg::Wheels_Speed_01::SharedPtr message)
{
  if (!use_legacy_wheel_twist_.load()) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  const auto callback_steady = event_received_;
  estimator_->observeLegacyWheelRaw(
      message->timestamp.nanoseconds, message->wss_speed_fl_rad_s, callback_steady);
  if (shadow_estimator_) {
    shadow_estimator_->observeLegacyWheelRaw(
        message->timestamp.nanoseconds, message->wss_speed_fl_rad_s, callback_steady);
  }
}

} // namespace eskf_localizer
