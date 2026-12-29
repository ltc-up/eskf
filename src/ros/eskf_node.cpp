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
        if (x->header.frame_id == "imu_bosch") {
          enqueueImu(bosch_adapter_->bosch(*x), true, epoch);
        } else {
          const auto stamp = stampNs(x->header.stamp);
          enqueueInput(
              epoch,
              [this, stamp] {
                std::lock_guard<std::mutex> lock(mutex_);
                estimator_->record("IMU_BOSCH", false, stamp, "FRAME_INVALID");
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
        if (x->header.frame_id == "vectornav") {
          enqueueImu(vectornav_adapter_->vectorNav(*x), false, epoch);
        } else {
          const auto stamp = stampNs(x->header.stamp);
          enqueueInput(
              epoch,
              [this, stamp] {
                std::lock_guard<std::mutex> lock(mutex_);
                estimator_->record("IMU_VECTORNAV", false, stamp, "FRAME_INVALID");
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
        enqueueInput(
            epoch,
            [this, x] {
              std::lock_guard<std::mutex> l(mutex_);
              velocity_adapter_.setStatus(stampNs(x->header.stamp), x->stst);
            },
            false,
            "KISTLER_STATUS");
      });
  if (radar_enabled_) {
    estimator_->expectSource("RADAR");
    radar_tf_sub_=create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf_static",rclcpp::QoS(100).transient_local().reliable(),
        [this](tf2_msgs::msg::TFMessage::ConstSharedPtr x){
          const auto epoch=input_epoch_.load(std::memory_order_acquire);
          enqueueInput(epoch,[this,x]{std::lock_guard<std::mutex> lock(mutex_);radar_adapter_->staticTransforms(*x);pending_radar_.clear();},false,nullptr);
        });
    for(size_t i=0;i<RadarAdapter::frames.size();++i){
      radar_subs_[i]=create_subscription<sensor_msgs::msg::PointCloud2>(
          std::string("/sensor/")+RadarAdapter::frames[i]+"/points",rclcpp::SensorDataQoS().keep_last(10),
          [this,i](sensor_msgs::msg::PointCloud2::ConstSharedPtr x){
            const auto epoch=input_epoch_.load(std::memory_order_acquire);
            enqueueInput(epoch,[this,i,x]{onRadar(i,x);},false,"RADAR");
          });
    }
  }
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
        enqueueInput(
            epoch,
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
        const auto received_ns = now().nanoseconds();
        enqueueInput(
            epoch,
            [this, x, received_ns] {
              std::lock_guard<std::mutex> l(mutex_);
              if (x->data.size() < 4) {
                planner_received_ns_ = 0;
                return;
              }
              planner_received_ns_ = received_ns;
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
          if (d_status_) reportD(now().nanoseconds(), RearTracker::Inactive);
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
        const auto old_modes = [this] {
          std::lock_guard<std::mutex> lock(mutex_);
          return estimator_->modes();
        }();
        auto m = old_modes;
        m.use_lidar_pose = req->use_lidar_pose;
        m.use_gnss = req->use_gnss;
        // Use the same transaction as parameter clients. Never acquire the
        // ROS parameter lock while holding the estimator lock.
        const auto result =
            set_parameters_atomically({rclcpp::Parameter("use_lidar_pose", m.use_lidar_pose),
                                       rclcpp::Parameter("use_gnss", m.use_gnss)});
        res->success = result.successful;
        res->message = result.successful ? "ACCEPT" : result.reason;
        {
          std::lock_guard<std::mutex> l(mutex_);
          res->current_state = trackingStateName(trackingState(now().nanoseconds()));
        }
        if (res->success) {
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
  estimator_->initializeIfReady();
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
      now_ns, steady_now, active_, 0, sim_paused, plannerTrajectory(now_ns), planner_s_);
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
  const auto snapshot = estimator_->outputSnapshot();
  output_->publishEstimate(snapshot.estimate, snapshot.held);
  if (formal_100hz_) {
    last_formal_output_ns_ = snapshot.estimate.x.stamp_ns;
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
  const auto snapshot = estimator_->outputSnapshot();
  velocity_adapter_ = {};
  if(radar_adapter_) radar_adapter_->resetFrames();
  pending_radar_.clear();
  radar_wheel_history_.clear();
  radar_optical_.clear();radar_gate_={};
  resetLidarGateState();
  output_->resetSmoother();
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
  output_->publishEstimate(snapshot.estimate, snapshot.held);
  if (formal_100hz_) {
    last_formal_output_ns_ = snapshot.estimate.x.stamp_ns;
  }
  RCLCPP_WARN(get_logger(),
              "ESKF_RELOCALIZED pose_header_ns=%ld epoch_imu_ns=%ld pending_cleared=1",
              static_cast<long>(request.pose_stamp_ns),
              static_cast<long>(snapshot.estimate.x.stamp_ns));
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
  if (simulation_time_ && active_since_ros_ns_ > 0) {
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
                                   plannerTrajectory(now_ns),
                                   planner_s_);
}

/** @brief Distinguish a paused simulated clock from a real sensor outage. */
bool EskfNode::updateSimulationClockState(int64_t now_ns,
                                          std::chrono::steady_clock::time_point steady_now)
{
  return estimator_->observeClock(now_ns, simulation_time_, steady_now);
}

/**
 * @brief Submit an event or retain it while Header-time IMU history catches up.
 * @param e Core event carrying sensor acquisition time and unique node event ID.
 * @param source Diagnostic channel name; Kistler axis splits remain distinct events.
 */

bool EskfNode::addEvent(const SensorEvent& event, const std::string& source)
{
  auto report = estimator_->submit(event, source);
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
void EskfNode::enqueueInput(
    uint64_t epoch, std::function<void()> process, bool is_imu, const char* source, bool control)
{
  const auto received = std::chrono::steady_clock::now();
  if (source != nullptr) {
    estimator_->recordReceived(source, received);
  }
  // A callback queued before a pose reset belongs to the previous estimator epoch.
  {
    std::lock_guard<std::mutex> lock(imu_queue_mutex_);
    if (epoch != input_epoch_.load(std::memory_order_acquire)) {
      ++input_queue_dropped_window_;
      ++input_queue_dropped_total_;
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
      ++input_queue_dropped_total_;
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
      ++clock_rewinds_;
      {
        std::lock_guard<std::mutex> queue_lock(imu_queue_mutex_);
        ++input_epoch_;
        imu_queue_.clear();
      }
      velocity_adapter_ = {};
      if (radar_adapter_) radar_adapter_->resetFrames();
      pending_radar_.clear();
      radar_wheel_history_.clear();
      radar_optical_.clear();
      radar_gate_ = {};
      resetLidarGateState();
      RCLCPP_ERROR(get_logger(), "CLOCK_REWIND: reinitialize cold node or restart running node");
      active_ = activation_requested_ = false;
      output_->setPublishingEnabled(false);
    }
    if (estimator_->expireInitialPose(started, rewind)) {
      logInitializationReport();
    }
    if (!rewind && pending_radar_.size()) drainRadar();
    if (!rewind && !pending_lidar_.empty()) flushPendingLidar();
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
  if (selection.switched) {
    RCLCPP_WARN(get_logger(),
                "IMU source changed to %s at Header %.9f (%s, calibrated pairs=%d)",
                selection.source == ImuSource::BOSCH ? "Bosch" : "VectorNav",
                selection.samples.front().stamp_ns * 1e-9,
                selection.reason.c_str(),
                estimator_->imuCalibrationPairs());
  }
  for (const auto& selected : selection.samples) {
    const auto event_steady = event_received_;
    const auto step = estimator_->processSelectedImu(selected, event_steady);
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
      consumeSubmission(primary_retry);
    }
    const auto primary_drain = estimator_->drainVelocity(selected.stamp_ns);
    publishVelocityReports(primary_drain);
    if (pending_radar_.size()) drainRadar();
    const auto motion = estimator_->rawMotion(selected.stamp_ns);
    if (motion.velocity_valid) {
      output_->publishRawMotion(step.selected, &motion.velocity, motion.variance);
    } else {
      output_->publishRawMotion(step.selected, nullptr, Eigen::Vector2d::Zero());
    }
    if (estimator_->initialized()) {
      // A committed observation can advance the posterior beyond this IMU.
      // Keep its state time and held rate together. Only Seed requires exact alignment.
      const auto snapshot = estimator_->outputSnapshot();
      const auto& current = snapshot.estimate;
      constexpr int64_t period_ns = 10000000LL;
      if (snapshot.matchesImuHeader(selected.stamp_ns) &&
          (last_seed_output_ns_ == 0 ||
           current.x.stamp_ns / period_ns > last_seed_output_ns_ / period_ns)) {
        // Internal state is available to the NDT seed consumer independently of
        // the formal-publication gate.
        output_->publishSeed(current, snapshot.held);
        last_seed_output_ns_ = current.x.stamp_ns;
      }
      const Estimate* formal = nullptr;
      Estimate aligned;
      ImuSample held;
      const bool historical = useHandoverSnapshot(
          handover_history_, selection.switched, selected.stamp_ns, current.x.stamp_ns);
      const bool available = !historical || estimator_->outputAt(selected.stamp_ns, aligned, &held);
      const auto& slot = historical ? aligned : current;
      if (formal_100hz_ && available && (last_formal_output_ns_ == 0 ||
          slot.x.stamp_ns / period_ns > last_formal_output_ns_ / period_ns)) {
        output_->publishEstimate(slot, historical ? held : snapshot.held);
        last_formal_output_ns_ = slot.x.stamp_ns;
        formal = &slot;
      }
      if (c20_shadow_) publishC20Shadow(step.selected, selection.switched, formal);
      if (!available && d_status_) reportD(selected.stamp_ns, RearTracker::BadInput);
    }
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
        (!manual_current && (pose_stamp_ns < 0 || pose_stamp_ns > now_ns ||
                             now_ns - pose_stamp_ns > kGlobalInitPoseFreshnessNs))) {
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
    const auto serial = estimator_->initializationReport().serial;
    estimator_->acceptInitialPose(
        Eigen::Vector3d(m->pose.pose.position.x, m->pose.pose.position.y, m->pose.pose.position.z),
        Q.toRotationMatrix(),
        pose_stamp_ns,
        event_received_);
    RCLCPP_INFO(get_logger(),
                "INITIAL_POSE_ACCEPTED stamp_ns=%ld frame=%s position=[%.3f %.3f %.3f]",
                static_cast<long>(pose_stamp_ns),
                m->header.frame_id.c_str(),
                m->pose.pose.position.x,
                m->pose.pose.position.y,
                m->pose.pose.position.z);
    tryInitialize();
    if (!estimator_->initialized() && serial == estimator_->initializationReport().serial) {
      RCLCPP_INFO(get_logger(), "INITIALIZATION_WAITING_FOR_IMU");
    }
  } catch (const std::invalid_argument& error) {
    RCLCPP_WARN(get_logger(), "INITIAL_POSE_IGNORED reason=%s", error.what());
  }
}

/** @brief Buffer NDT pose until its read-only profile metadata row is visible. */
void EskfNode::onLidar(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr m)
{
  if (!estimator_->modes().use_lidar_pose) {
    return;
  }
  std::lock_guard<std::mutex> l(mutex_);
  if (!ndt_gate_enabled_ || !ndt_metadata_reader_) {
    processLidarLocked(m, std::nullopt, "gate_disabled");
    return;
  }
  if (!estimator_->initialized()) {
    processLidarLocked(m, std::nullopt, "not_initialized");
    return;
  }
  const auto stamp_ns = stampNs(m->header.stamp);
  ndt_metadata_reader_->poll();
  if (auto metadata = ndt_metadata_reader_->find(stamp_ns)) {
    ndt_metadata_reader_->erase(stamp_ns);
    processLidarLocked(m, *metadata, "profile");
    return;
  }
  if (ndt_metadata_wait_ms_ <= 0.0) {
    processLidarLocked(m, std::nullopt, "timeout_zero_wait");
    return;
  }
  pending_lidar_.push_back({m, std::chrono::steady_clock::now(), stamp_ns});
  if (pending_lidar_.size() > ndt_max_pending_scans_) {
    auto overflow = pending_lidar_.front();
    pending_lidar_.pop_front();
    RCLCPP_WARN(get_logger(),
                "NDT_STUCK_GATE pending queue overflow stamp_ns=%ld wait_ms=%.1f",
                static_cast<long>(overflow.stamp_ns), ndt_metadata_wait_ms_);
    processLidarLocked(overflow.message, std::nullopt, "queue_overflow");
  }
}

/** @brief Flush pending NDT scans whose metadata arrived or whose wait grace elapsed. */
void EskfNode::flushPendingLidar()
{
  if (pending_lidar_.empty() || !ndt_metadata_reader_) {
    return;
  }
  ndt_metadata_reader_->poll();
  const auto now = std::chrono::steady_clock::now();
  const auto wait = std::chrono::duration<double, std::milli>(ndt_metadata_wait_ms_);
  while (!pending_lidar_.empty()) {
    const auto& front = pending_lidar_.front();
    if (auto metadata = ndt_metadata_reader_->find(front.stamp_ns)) {
      ndt_metadata_reader_->erase(front.stamp_ns);
      auto message = front.message;
      pending_lidar_.pop_front();
      processLidarLocked(message, *metadata, "profile");
      continue;
    }
    if (now - front.received >= wait) {
      auto message = front.message;
      pending_lidar_.pop_front();
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                           "NDT_STUCK_GATE metadata_timeout stamp_ns=%ld wait_ms=%.1f",
                           static_cast<long>(front.stamp_ns), ndt_metadata_wait_ms_);
      processLidarLocked(message, std::nullopt, "timeout");
      continue;
    }
    break;
  }
}

void EskfNode::resetLidarGateState()
{
  pending_lidar_.clear();
  lidar_entry_diag_.clear();
  ndt_gate_.reset();
}

/** @brief Apply optional NDT stuck-scan gate and submit the converted LiDAR event. */
void EskfNode::processLidarLocked(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr& m,
    const std::optional<NdtScanMetadata>& metadata,
    const std::string& metadata_status)
{
  const uint64_t input_id = estimator_->nextEventId();
  LidarEntryDiagnostic entry;
  entry.metadata_status = metadata_status;
  if (metadata) {
    entry.metadata = *metadata;
    entry.metadata_available = true;
  }
  const auto number = [](double value) {
    if (!std::isfinite(value)) {
      return std::string("missing");
    }
    std::ostringstream text;
    text << std::setprecision(9) << value;
    return text.str();
  };
  const auto append_entry = [&](diagnostic_msgs::msg::DiagnosticStatus& status) {
    if (!entry.metadata_available && !ndt_gate_enabled_) {
      return;
    }
    const auto add = [&](const std::string& key, const std::string& value) {
      diagnostic_msgs::msg::KeyValue kv;
      kv.key = key;
      kv.value = value;
      status.values.push_back(kv);
    };
    add("metadata_status", entry.metadata_status);
    add("metadata_available", entry.metadata_available ? "true" : "false");
    if (entry.metadata_available) {
      const auto& meta = entry.metadata;
      add("iterations", number(meta.iterations));
      add("corr_body_x", number(meta.corr_body_x));
      add("corr_body_y", number(meta.corr_body_y));
      add("corr_body_z", number(meta.corr_body_z));
      add("corr_body_xy_norm_m", number(meta.corrBodyXYNorm()));
      add("profile_fitness_score", number(meta.fitness_score));
      add("seed_dt_ms", number(meta.seed_dt_ms));
      add("matching_total_ms", number(meta.matching_total_ms));
      add("profile_measurement_valid", meta.measurement_valid ? "true" : "false");
      add("profile_converged", meta.converged ? "true" : "false");
    } else {
      for (const char* key : {"iterations", "corr_body_x", "corr_body_y", "corr_body_z",
                              "corr_body_xy_norm_m", "profile_fitness_score", "seed_dt_ms",
                              "matching_total_ms"}) {
        add(key, "missing");
      }
    }
    add("ndt_stuck_gate", entry.gate_status);
    add("ndt_stuck_suspect", entry.stuck_suspect ? "true" : "false");
    add("stuck_gate_evaluated", entry.gate_evaluated ? "true" : "false");
    add("stuck_gate_high_speed_valid", entry.high_speed_valid ? "true" : "false");
    add("stuck_gate_history_size", std::to_string(entry.history_size));
    add("stuck_gate_residual_m", number(entry.residual_m));
    add("stuck_gate_median_offset_x_m", number(entry.median_offset_x_m));
    add("stuck_gate_median_offset_y_m", number(entry.median_offset_y_m));
    add("stuck_gate_offset_x_m", number(entry.offset_x_m));
    add("stuck_gate_offset_y_m", number(entry.offset_y_m));
    add("stuck_gate_speed_mps", number(entry.speed_mps));
    add("stuck_gate_iterations", number(entry.iterations));
    add("stuck_gate_corr_xy_m", number(entry.corr_xy_m));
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
    put("matcher_valid", entry.metadata_available
                            ? (entry.metadata.measurement_valid ? "true" : "false")
                            : "missing");
    put("converged", entry.metadata_available
                         ? (entry.metadata.converged ? "true" : "false")
                         : "missing");
    put("fitness", entry.metadata_available ? number(entry.metadata.fitness_score) : "missing");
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
    append_entry(status);
    array.status.push_back(std::move(status));
    lidar_observation_pub_->publish(array);
  };
  if (!estimator_->initialized()) {
    estimator_->record("LIDAR", false, stampNs(m->header.stamp), "INITIALIZATION_NOT_READY");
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

  if (ndt_gate_enabled_) {
    if (!entry.metadata_available) {
      entry.gate_status = "METADATA_MISSING";
    } else {
      Estimate prior;
      ImuSample held;
      if (!estimator_->outputAt(z.stamp_ns, prior, &held)) {
        entry.gate_status = "NO_HISTORICAL_PRIOR";
      } else {
        const Eigen::Vector3d p_base = prior.x.p - prior.x.R * imu_in_base_;
        const Eigen::Vector3d w = held.omega - prior.x.bg;
        const Eigen::Vector3d vb = prior.x.R.transpose() * prior.x.v - w.cross(imu_in_base_);
        const Eigen::Vector3d v_map = prior.x.R * vb;
        NdtStuckGateSample sample;
        sample.stamp_ns = z.stamp_ns;
        sample.measurement_valid = entry.metadata.valid();
        sample.iterations = entry.metadata.iterations;
        sample.corr_xy_m = entry.metadata.corrBodyXYNorm();
        sample.offset_xy = z.p_base.head<2>() - p_base.head<2>();
        sample.speed_mps = v_map.head<2>().norm();
        const auto decision = ndt_gate_.evaluate(sample);
        entry.gate_evaluated = decision.evaluated;
        entry.high_speed_valid = decision.high_speed_valid;
        entry.stuck_suspect = decision.suspect;
        entry.history_size = decision.history_size;
        entry.residual_m = decision.residual_m;
        entry.median_offset_x_m = decision.median_offset_x_m;
        entry.median_offset_y_m = decision.median_offset_y_m;
        entry.speed_mps = decision.speed_mps;
        entry.corr_xy_m = decision.corr_xy_m;
        entry.iterations = decision.iterations;
        entry.offset_x_m = sample.offset_xy.x();
        entry.offset_y_m = sample.offset_xy.y();
        if (decision.suspect) {
          entry.gate_status = "NDT_STUCK_SUSPECT";
        } else if (!decision.high_speed_valid) {
          entry.gate_status = "LOW_SPEED_OR_INVALID";
        } else if (!decision.evaluated) {
          entry.gate_status = "NO_HISTORY";
        } else {
          entry.gate_status = "PASS";
        }
      }
    }
    if (entry.stuck_suspect) {
      estimator_->record("LIDAR", false, z.stamp_ns, "NDT_STUCK_SUSPECT");
      logLidarEvent(false, "NDT_STUCK_SUSPECT");
      RCLCPP_WARN(get_logger(),
                  "NDT_STUCK_SUSPECT stamp_ns=%ld iterations=%.0f corr_xy_m=%.4f fitness=%.4f "
                  "seed_dt_ms=%.3f speed_mps=%.2f residual_m=%.3f history=%zu",
                  static_cast<long>(z.stamp_ns), entry.metadata.iterations, entry.corr_xy_m,
                  entry.metadata.fitness_score, entry.metadata.seed_dt_ms, entry.speed_mps,
                  entry.residual_m, entry.history_size);
      rejected_diagnostic("NDT_STUCK_SUSPECT");
      return;
    }
    if (lidar_entry_diag_.size() > 2048) {
      lidar_entry_diag_.clear();
    }
    lidar_entry_diag_[z.observation_id] = entry;
  }
  addEvent({z.stamp_ns, input_id, z}, "LIDAR");
}

double EskfNode::plannerTrajectory(int64_t now_ns) const
{
  // The planner array has no Header. Fail closed on missing, stale or rewound ROS time.
  return planner_received_ns_ > 0 && now_ns >= planner_received_ns_ &&
                 now_ns - planner_received_ns_ <= 500000000LL
             ? planner_traj_
             : std::numeric_limits<double>::quiet_NaN();
}

/** @brief Convert raw VectorNav GNSS and enqueue only when mode and fix permit. */
void EskfNode::onGnss(const vectornav_msgs::msg::GpsGroup::SharedPtr m)
{
  const auto now_ns = now().nanoseconds();
  auto z = gnss_adapter_.convert(*m);
  z.time_std_s = gnss_time_std_s_;
  if (z.stamp_ns <= gnss_delay_ns_) {
    z.fix_valid = false;
  } else {
    z.stamp_ns -= gnss_delay_ns_;
  }
  std::lock_guard<std::mutex> l(mutex_);
  const auto rejection = estimator_->gnssRejection(z, plannerTrajectory(now_ns), planner_s_);
  if (!rejection.empty()) {
    estimator_->record("GNSS", false, z.stamp_ns, rejection);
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
    return;
  }
  const double wheel_speed = estimator_->wheelSpeedAt(stampNs(m->header.stamp));
  auto checked = velocity_adapter_.checkedOptical(*m, wheel_speed);
  auto z = checked.measurement;
  z.received = event_received_;
  z.variance_x = kistler_axis_variance_m2s2_[0];
  z.variance_y = kistler_axis_variance_m2s2_[1];
  if (!z.status_good) {
    estimator_->record("KISTLER", false, z.stamp_ns, checked.reason);
    return;
  }
  if(radar_enabled_){
    if (!radar_handoff_enabled_) radar_optical_.push_back(z.stamp_ns);
    if (radar_optical_.size() > 256) {
      radar_optical_.pop_front();
    }
  }
  const auto primary = estimator_->processOptical(z);
  publishVelocityReports(primary);
  const auto primary_drain = estimator_->drainVelocity(z.stamp_ns);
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
  {
    std::array<double, 4> rates{{m->fl_rad_s, m->fr_rad_s, m->rl_rad_s, m->rr_rad_s}};
    const bool raw_ok = std::all_of(rates.begin(), rates.end(), [](double x) {
      return std::isfinite(x) && std::abs(x) <= 409.5;
    });
    if (raw_ok) {
      auto sorted = rates;
      std::sort(sorted.begin(), sorted.end());
      z.raw_median_mps = kWheelRadiusM * (sorted[1] + sorted[2]) * .5;
      z.raw_max_mps = kWheelRadiusM * std::max(std::abs(sorted.front()), std::abs(sorted.back()));
    }
  }
  if(radar_enabled_ && !radar_handoff_enabled_) observeRadarWheel(z.stamp_ns,{m->fl_rad_s,m->fr_rad_s,m->rl_rad_s,m->rr_rad_s});
  if (!z.valid) {
    estimator_->record("WHEEL", false, z.stamp_ns, "MESSAGE_INVALID");
    return;
  }
  z.received = event_received_;
  const auto primary = estimator_->processWheel(z, true);
  publishVelocityReports(primary);
  const auto primary_drain = estimator_->drainVelocity(z.stamp_ns);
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
  publishVelocityReports(reports);
  if (reports.should_drain) {
    const auto primary_drain = estimator_->drainVelocity(measurement.stamp_ns);
    publishVelocityReports(primary_drain);
  }
}

void EskfNode::observeRadarWheel(int64_t t, std::array<double, 4> rates)
{
  if (t <= 0 || (!radar_wheel_history_.empty() && t <= radar_wheel_history_.back().stamp_ns)) {
    return;
  }
  bool valid = std::all_of(rates.begin(), rates.end(), [](double x) {
    return std::isfinite(x) && std::abs(x) <= 409.5;
  });
  double median = std::numeric_limits<double>::quiet_NaN(), maximum = median;
  if (valid) {
    std::sort(rates.begin(), rates.end());
    median = kWheelRadiusM * (rates[1] + rates[2]) * .5;
    maximum = kWheelRadiusM * std::max(std::abs(rates.front()), std::abs(rates.back()));
  }
  radar_wheel_history_.push_back({t, median, maximum});
  while (!radar_wheel_history_.empty() && radar_wheel_history_.front().stamp_ns < t - 500000000LL) {
    radar_wheel_history_.pop_front();
  }
}

/** Accept only a complete, unique, low-speed synchronized radar velocity observation.
 * Header is the latest of the four physical headers, never arrival time. */
void EskfNode::onRadar(size_t index, const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!radar_enabled_ || !estimator_->initialized()) {
    return;
  }
  std::string reason;
  auto b = radar_adapter_->ingest(index, cloud, reason, 15, radar_fa24_r0_, radar_sync_ns_);
  if (!b) {
    if (reason != "SYNC_WAIT" && reason != "DUPLICATE_OR_OLD") {
      radar_gate_ = {};
    }
    if (reason != "SYNC_WAIT") {
      estimator_->record("RADAR", false, stampNs(cloud->header.stamp), reason);
    }
    return;
  }
  const auto t = b->stamp_ns;
  const auto ros_ns = now().nanoseconds();
  const auto frontier = estimator_->selectedImu().stamp_ns;
  const auto decision = pending_radar_.push(t, event_received_, std::move(*b),
      ros_ns, frontier, std::chrono::steady_clock::now());
  if (decision != PendingRadar::Decision::Ready && decision != PendingRadar::Decision::Wait) {
    rejectPendingRadar(decision, t);
    return;
  }
  drainRadar();
}

void EskfNode::rejectPendingRadar(PendingRadar::Decision decision, int64_t stamp_ns)
{
  using D = PendingRadar::Decision;
  const char* reason = "RADAR_PENDING_INVALID_CLOCK";
  switch (decision) {
    case D::Expired: reason = "RADAR_PENDING_EXPIRED"; break;
    case D::Future: reason = "RADAR_PENDING_FUTURE_LIMIT"; break;
    case D::Duplicate: reason = "RADAR_PENDING_DUPLICATE"; break;
    case D::Capacity: reason = "RADAR_PENDING_CAPACITY"; break;
    default: break;
  }
  if (decision != D::Duplicate) radar_gate_ = {};
  estimator_->record("RADAR", false, stamp_ns, reason);
}

// Caller holds mutex_. Only real, committed selected IMU samples advance the
// release frontier, not a posterior extrapolated by another observation.
void EskfNode::drainRadar()
{
  if (!radar_enabled_ || !estimator_->initialized()) {
    pending_radar_.clear();
    return;
  }
  pending_radar_.drain(now().nanoseconds(), estimator_->selectedImu().stamp_ns,
      std::chrono::steady_clock::now(), [this](auto d, auto entry) {
        if (d == PendingRadar::Decision::Ready) {
          processRadarBundle(entry.payload);
        } else {
          rejectPendingRadar(d, entry.stamp_ns);
        }
      });
}

// Re-evaluate historical sensor eligibility only after a causal prior exists.
void EskfNode::processRadarBundle(const RadarAdapter::Bundle& b)
{
  std::string reason;
  const auto t = b.stamp_ns;
  const auto current = estimator_->current();
  const auto reject = [&](const char* why) {
    if (reason != "RADAR_AXIS_OR_WARMUP") {
      radar_gate_ = {};
    }
    estimator_->record("RADAR", false, t, why);
  };
  const int64_t received_ros_ns = now().nanoseconds();
  const auto ros_age = received_ros_ns - t;
  if (ros_age < 0 || ros_age > 250000000LL || current.x.stamp_ns - t > 200000000LL ||
      t > current.x.stamp_ns) {
    reject("RADAR_HEADER_STALE_OR_FUTURE");
    return;
  }
  if (radar_research_role_ == "evidence_only" ||
      radar_research_role_ == "evidence_and_vy") {
    const auto fit = fitRadarFa24R0(b.points);
    if (fit.axes != 3 || !fit.motion.head<2>().allFinite()) {
      if (estimator_->directionalMapEnabled() && radar_handoff_enabled_) {
        // Explicit negative evidence must participate in physical-time replay.
        RadarLateralMeasurement invalid;
        invalid.stamp_ns = t;
        invalid.invalid_fit = true;
        addEvent({t, estimator_->nextEventId(), invalid}, "RADAR");
        return;
      }
      reject("RADAR_R0_INCOMPLETE");
      return;
    }
    RadarLateralMeasurement z{fit.motion.y(), radar_lateral_stddev_ * radar_lateral_stddev_, t};
    z.planar_evidence_valid = true;
    z.planar_evidence_mps = fit.motion.head<2>();
    z.evidence_available_ns = received_ros_ns;
    z.evidence_only = true;
    z.suppress_vy_while_stopped = true;
    z.quality_points =
        std::make_shared<const std::vector<RadarPoint>>(b.points.begin(), b.points.end());
    if (radar_research_role_ == "evidence_and_vy" &&
        !estimator_->stationaryStatus().enabled &&
        !(estimator_->directionalMapEnabled() && radar_handoff_enabled_)) {
      reject("RADAR_STRICT_POLICY_MISSING");
      return;
    }
    if (radar_handoff_enabled_) {
      // Replay owns qualification, physical-time history and axis ownership.
      z.evidence_only = false;
      addEvent({t, estimator_->nextEventId(), z}, "RADAR");
      return;
    }
    if (radar_research_role_ == "evidence_and_vy" &&
        estimator_->stationaryState() != StationaryState::TRANSLATION_STOPPED &&
        estimator_->stationaryState() != StationaryState::INERTIALLY_STATIC) {
      Estimate prior, older;
      ImuSample held;
      constexpr int64_t dt_ns = 200000000LL;
      auto w = std::find_if(radar_wheel_history_.rbegin(), radar_wheel_history_.rend(),
                            [t](const auto& x) { return x.stamp_ns <= t; });
      if (estimator_->outputAt(t, prior, &held) && estimator_->at(t - dt_ns, older) &&
          held.stamp_ns <= t && t - held.stamp_ns <= 30000000LL &&
          w != radar_wheel_history_.rend() && t - w->stamp_ns <= 80000000LL &&
          std::isfinite(w->max_mps) && w->max_mps <= .8) {
        const auto omega = (held.omega - prior.x.bg).eval();
        const auto v = (prior.x.R.transpose() * prior.x.v - omega.cross(imu_in_base_)).eval();
        const auto p = (prior.x.p - prior.x.R * imu_in_base_).eval();
        const auto q = (older.x.p - older.x.R * imu_in_base_).eval();
        const bool kistler = estimator_->modes().use_kistler &&
            std::any_of(radar_optical_.begin(), radar_optical_.end(), [t](int64_t h) {
              return h <= t && t - h <= 100000000LL;
            });
        z.evidence_only = !RadarAdapter::eligible(w->median_mps, v,
            (p - q).head<2>().norm(), dt_ns * 1e-9, kistler);
      }
    }
    addEvent({t, estimator_->nextEventId(), z}, "RADAR");
    return;
  }
  Estimate prior, older;
  ImuSample held;
  constexpr int64_t dt_ns = 200000000LL;
  if (!estimator_->outputAt(t, prior, &held) || !estimator_->at(t - dt_ns, older) ||
      held.stamp_ns > t || t - held.stamp_ns > 30000000LL) {
    reject("RADAR_NO_CAUSAL_PRIOR");
    return;
  }
  auto w = std::find_if(radar_wheel_history_.rbegin(),
                        radar_wheel_history_.rend(),
                        [t](const auto& z) { return z.stamp_ns <= t; });
  if (w == radar_wheel_history_.rend() || t - w->stamp_ns > 80000000LL ||
      !std::isfinite(w->max_mps) || w->max_mps > .8) {
    reject("RADAR_RAW_WHEEL_GUARD");
    return;
  }
  const auto omega = (held.omega - prior.x.bg).eval();
  const auto v = (prior.x.R.transpose() * prior.x.v - omega.cross(imu_in_base_)).eval();
  const auto p = (prior.x.p - prior.x.R * imu_in_base_).eval();
  const auto q = (older.x.p - older.x.R * imu_in_base_).eval();
  const bool kistler = estimator_->modes().use_kistler &&
                       std::any_of(radar_optical_.begin(), radar_optical_.end(), [t](int64_t h) {
                         return h <= t && t - h <= 100000000LL;
                       });
  if (radar_policy_.mode != "B") {
    RadarMotion motion;
    std::optional<RadarAdapter::Fit> legacy;
    if (radar_corrected_) {
      legacy = RadarAdapter::estimate(b.points, omega, w->median_mps, reason);
      if (!legacy) {
        radar_gate_ = {};
        reject(reason.c_str());
        return;
      }
      motion.motion = legacy->velocity;
      motion.axes = 3;
    } else {
      motion = fitRadarMotion(b.points, 15, radar_options_);
    }
    const double accel =
        (prior.x.R * (held.force - prior.x.ba) + Eigen::Vector3d(0, 0, -9.80665)).norm();
    auto z = radar_gate_.select(radar_policy_,
                                motion,
                                t,
                                ros_age * 1e-9,
                                w->max_mps,
                                v,
                                (p - q).head<2>().norm() / .2,
                                omega,
                                accel,
                                kistler,
                                reason);
    if (!z.research) {
      reject(reason.c_str());
      return;
    }
    if (legacy) {
      auto update = std::make_shared<RadarUpdate>(*z.research);
      update->reference_rate = omega;
      update->sensitivity = legacy->dz_dbg.topRows<2>();
      for (int j = 0; j < 2; ++j) {
        if (!(update->axes & (1 << j))) {
          update->sensitivity.row(j).setZero();
        }
      }
      z.research = update;
    }
    addEvent({t, estimator_->nextEventId(), z}, "RADAR");
    return;
  }
  if (!RadarAdapter::eligible(w->median_mps, v, (p - q).head<2>().norm(), dt_ns * 1e-9, kistler)) {
    reject(kistler ? "RADAR_KISTLER_PRIORITY" : "RADAR_LOW_SPEED_GUARD");
    return;
  }
  if (radar_fa24_r0_) {
    const auto fit = fitRadarFa24R0(b.points);
    if (fit.axes != 3) {
      estimator_->record("RADAR", false, t, fit.reason);
      return;
    }
    RadarLateralMeasurement z{fit.motion.y(), radar_lateral_stddev_ * radar_lateral_stddev_, t};
    z.planar_evidence_valid = fit.motion.head<2>().allFinite();
    z.planar_evidence_mps = fit.motion.head<2>();
    z.evidence_available_ns = std::max(t, now().nanoseconds());
    addEvent({t, estimator_->nextEventId(), z}, "RADAR");
    return;
  }
  auto fit = RadarAdapter::estimate(b.points, omega, w->median_mps, reason);
  if (!fit) {
    estimator_->record("RADAR", false, t, reason);
    return;
  }
  RadarLateralMeasurement z{fit->velocity.y(), radar_lateral_stddev_ * radar_lateral_stddev_, t};
  addEvent({t, estimator_->nextEventId(), z}, "RADAR");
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
  if(radar_enabled_) observeRadarWheel(message->timestamp.nanoseconds,
      {message->wss_speed_fl_rad_s,message->wss_speed_fr_rad_s,
       message->wss_speed_rl_rad_s,message->wss_speed_rr_rad_s});
}

} // namespace eskf_localizer
