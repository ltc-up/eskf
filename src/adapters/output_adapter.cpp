#include "eskf_localizer/adapters/output_adapter.hpp"
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace eskf_localizer {

namespace {
/// Fixed gyro-noise contribution transported to the base reference point.
constexpr double kAngularRateVariance = 0.005;
} // namespace

/** @brief Convert signed nanoseconds into the ROS builtin time representation. */
static builtin_interfaces::msg::Time toStamp(int64_t ns)
{
  builtin_interfaces::msg::Time t;
  t.sec = ns / 1000000000LL;
  t.nanosec = ns % 1000000000LL;
  return t;
}

/**
 * @brief Create compatible localization and raw-motion publishers.
 * @param n Node owning publishers and output topic parameters.
 * @param lever IMU origin in base_link coordinates, metres.
 */
OutputAdapter::OutputAdapter(rclcpp::Node& n, const Eigen::Vector3d& lever) : lever_(lever)
{
  odom_ =
      n.create_publisher<nav_msgs::msg::Odometry>(n.get_parameter("topics.odom").as_string(), 10);
  pose_ = n.create_publisher<geometry_msgs::msg::PoseStamped>(
      n.get_parameter("topics.pose").as_string(), 1);
  pose_cov_ = n.create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      n.get_parameter("topics.pose_with_covariance").as_string(), 1);
  filtered_twist_ = n.create_publisher<geometry_msgs::msg::TwistStamped>(
      n.get_parameter("topics.filtered_twist").as_string(), 1);
  filtered_twist_cov_ = n.create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
      n.get_parameter("topics.filtered_twist_with_covariance").as_string(), 1);
  seed_ = n.create_publisher<nav_msgs::msg::Odometry>(
      n.get_parameter("topics.seed_odom").as_string(), 10);
  if (n.get_parameter("shadow.c20_enabled").as_bool()) {
    shadow_b_ = n.create_publisher<nav_msgs::msg::Odometry>("shadow/B", 10);
    shadow_c20_ = n.create_publisher<nav_msgs::msg::Odometry>("shadow/C20", 10);
  }
  if (n.has_parameter("shadow.d_enabled") && n.get_parameter("shadow.d_enabled").as_bool()) {
    shadow_d_ = n.create_publisher<nav_msgs::msg::Odometry>("shadow/D", 10);
  }
  if (n.has_parameter("shadow.local_enabled") && n.get_parameter("shadow.local_enabled").as_bool()) {
    map_odom_ = n.create_publisher<geometry_msgs::msg::TransformStamped>("shadow/MapOdom", 10);
    local_ = n.create_publisher<nav_msgs::msg::Odometry>("shadow/Local", 10);
    control_ = n.create_publisher<nav_msgs::msg::Odometry>("shadow/Control", 10);
  }
  prediction_pose_ = n.create_publisher<geometry_msgs::msg::PoseStamped>(
      n.get_parameter("topics.pose_prediction").as_string(), rclcpp::QoS(200).best_effort());
  twist_ = n.create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
      n.get_parameter("topics.twist_compat").as_string(), 10);
  acc_ = n.create_publisher<geometry_msgs::msg::Vector3Stamped>(
      n.get_parameter("topics.acc_compat").as_string(), 10);
  if (n.has_parameter("smoothing.enabled") && n.get_parameter("smoothing.enabled").as_bool()) {
    CorrectionSmootherConfig config;
    config.time_constant_s = n.get_parameter("smoothing.time_constant_s").as_double();
    config.max_lateral_step_m = n.get_parameter("smoothing.max_lateral_step_m").as_double();
    config.max_residual_m = n.get_parameter("smoothing.max_residual_m").as_double();
    config.low_speed_max_mps = n.get_parameter("smoothing.low_speed_max_mps").as_double();
    config.braking_decel_mps2 = n.get_parameter("smoothing.braking_decel_mps2").as_double();
    config.braking_max_speed_mps = n.get_parameter("smoothing.braking_max_speed_mps").as_double();
    config.reset_gap_s = n.get_parameter("smoothing.reset_gap_s").as_double();
    if (n.has_parameter("smoothing.release_speed_margin_mps")) {
      config.release_speed_margin_mps =
          n.get_parameter("smoothing.release_speed_margin_mps").as_double();
    }
    if (n.has_parameter("smoothing.release_max_duration_s")) {
      config.release_max_duration_s =
          n.get_parameter("smoothing.release_max_duration_s").as_double();
    }
    if (n.has_parameter("smoothing.release_time_constant_s")) {
      config.release_time_constant_s =
          n.get_parameter("smoothing.release_time_constant_s").as_double();
    }
    std::string why;
    if (!config.valid(why)) {
      throw std::invalid_argument(why);
    }
    smoother_ = std::make_unique<CorrectionSmoother>(config);
    odom_smooth_ = n.create_publisher<nav_msgs::msg::Odometry>(
        n.get_parameter("topics.odom_smooth").as_string(), 10);
    smoother_diag_enabled_ = n.get_parameter("smoothing.diagnostics").as_bool();
    if (smoother_diag_enabled_) {
      smoother_diag_ = n.create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
          n.get_parameter("topics.smoother_diagnostics").as_string(), 10);
    }
  }
}

void OutputAdapter::resetSmoother()
{
  if (smoother_) {
    smoother_->reset();
  }
  last_smoother_diag_ns_ = 0;
  last_smoother_state_ = SmootherState::BYPASS;
}

void OutputAdapter::publishSmootherDiagnostic(const CorrectionSmootherOutput& output,
                                              const Estimate& e,
                                              const ImuSample& imu,
                                              const Eigen::Vector3d& pb)
{
  if (!smoother_diag_enabled_ || !smoother_diag_ || !smoother_) {
    return;
  }
  constexpr int64_t period_ns = 100000000LL;
  const bool state_changed = output.state != last_smoother_state_;
  const bool periodic = last_smoother_diag_ns_ == 0 ||
                        e.x.stamp_ns < last_smoother_diag_ns_ ||
                        e.x.stamp_ns - last_smoother_diag_ns_ >= period_ns;
  if (!state_changed && !periodic && !output.degraded) {
    return;
  }
  last_smoother_diag_ns_ = e.x.stamp_ns;
  last_smoother_state_ = output.state;
  const auto& cfg = smoother_->config();
  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = toStamp(e.x.stamp_ns);
  array.header.frame_id = "map";
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = "eskf_localizer/correction_smoother";
  status.hardware_id = "c1_output";
  status.level = output.degraded ? 2 : 0;
  status.message = smootherStateName(output.state);
  const auto put = [&](const char* key, const auto& value) {
    std::ostringstream text;
    text << std::setprecision(9) << value;
    diagnostic_msgs::msg::KeyValue kv;
    kv.key = key;
    kv.value = text.str();
    status.values.push_back(kv);
  };
  put("state", smootherStateName(output.state));
  put("degraded", output.degraded ? "true" : "false");
  put("degraded_reason", output.degraded_reason);
  put("active_regime", output.active_regime ? "true" : "false");
  put("reset_now", output.reset_now ? "true" : "false");
  put("reset_count", smoother_->resetCount());
  put("time_constant_s", cfg.time_constant_s);
  put("max_lateral_step_m", cfg.max_lateral_step_m);
  put("max_residual_m", cfg.max_residual_m);
  put("low_speed_max_mps", cfg.low_speed_max_mps);
  put("braking_decel_mps2", cfg.braking_decel_mps2);
  put("braking_max_speed_mps", cfg.braking_max_speed_mps);
  put("release_speed_margin_mps", cfg.release_speed_margin_mps);
  put("release_max_duration_s", cfg.release_max_duration_s);
  put("release_time_constant_s", cfg.release_time_constant_s);
  put("speed_mps", output.speed_mps);
  put("dt_s", output.dt_s);
  put("residual_norm_m", output.residual_norm_m);
  put("residual_lateral_m", output.residual_lateral_m);
  put("residual_longitudinal_m", output.residual_longitudinal_m);
  put("step_total_m", output.step_total_m);
  put("step_lateral_m", output.step_lateral_m);
  put("stamp_ns", e.x.stamp_ns);
  put("raw_x", pb.x());
  put("raw_y", pb.y());
  put("smooth_x", output.p_smooth_map.x());
  put("smooth_y", output.p_smooth_map.y());
  (void)imu;
  array.status.push_back(std::move(status));
  smoother_diag_->publish(array);
}

/**
 * @brief Publish map/base_link Odometry shifted from the IMU state reference point.
 * @param e Current IMU-origin estimate and 15-by-15 covariance.
 * @param imu Held sample used for angular lever-arm velocity compensation.
 */
void OutputAdapter::publishEstimate(const Estimate& e, const ImuSample& imu)
{
  publishOdometry(e, imu);
}

/** @brief Publish the internal seed stream without the formal-publication gate. */
void OutputAdapter::publishSeed(const Estimate& e, const ImuSample& imu)
{
  if (e.x.stamp_ns <= 0 || imu.stamp_ns != e.x.stamp_ns || !e.x.p.allFinite() ||
      !e.x.v.allFinite() || !e.P.allFinite()) {
    return;
  }
  publishOdometry(e, imu, seed_);
}

void OutputAdapter::publishMapOdom(int64_t stamp, const Eigen::Isometry3d& t)
{
  if (!map_odom_ || !publishing_enabled_.load()) return;
  geometry_msgs::msg::TransformStamped msg;
  msg.header.stamp=toStamp(stamp); msg.header.frame_id="map"; msg.child_frame_id="odom";
  Eigen::Quaterniond q(t.linear());
  msg.transform.translation.x=t.translation().x();
  msg.transform.translation.y=t.translation().y();
  msg.transform.translation.z=t.translation().z();
  msg.transform.rotation.x=q.x();msg.transform.rotation.y=q.y();
  msg.transform.rotation.z=q.z();msg.transform.rotation.w=q.w();
  map_odom_->publish(msg);
}

void OutputAdapter::publishLocal(const Estimate& local, const Estimate& control, const ImuSample& held)
{
  if (!publishing_enabled_.load() || !local_ || !control_) return;
  publishOdometry(local, held, local_, false, "odom");
  publishOdometry(control, held, control_, false, "map");
}

void OutputAdapter::publishD(const Estimate& state, const ImuSample& held)
{
  // Tracking a posterior does not provide a calibrated output covariance.
  if (publishing_enabled_.load() && shadow_d_) publishOdometry(state, held, shadow_d_, false);
}

void OutputAdapter::publishC20Shadow(const Estimate& b, const ImuSample& b_imu,
                                    const Estimate& c, const ImuSample& c_imu)
{
  if (publishing_enabled_.load() && shadow_b_ && shadow_c20_) {
    publishOdometry(b, b_imu, shadow_b_);
    publishOdometry(c, c_imu, shadow_c20_, false);
  }
}

void OutputAdapter::publishOdometry(
    const Estimate& e,
    const ImuSample& imu,
    const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr& target, bool covariance_available, const char* frame)
{
  nav_msgs::msg::Odometry m;
  m.header.stamp = toStamp(e.x.stamp_ns);
  m.header.frame_id = frame;
  m.child_frame_id = "base_link";

  // Shift the nominal position and velocity from the IMU origin to base_link.
  const Eigen::Vector3d pb = e.x.p - e.x.R * lever_;
  const Eigen::Vector3d w = imu.omega - e.x.bg;
  const Eigen::Vector3d vb = e.x.R.transpose() * e.x.v - w.cross(lever_);
  const Eigen::Quaterniond q(e.x.R);
  m.pose.pose.position.x = pb.x();
  m.pose.pose.position.y = pb.y();
  m.pose.pose.position.z = pb.z();
  m.pose.pose.orientation.x = q.x();
  m.pose.pose.orientation.y = q.y();
  m.pose.pose.orientation.z = q.z();
  m.pose.pose.orientation.w = q.w();
  geometry_msgs::msg::PoseStamped prediction;
  prediction.header = m.header;
  prediction.pose = m.pose.pose;

  // Odometry twist is represented in child-frame base_link axes.
  m.twist.twist.linear.x = vb.x();
  m.twist.twist.linear.y = vb.y();
  m.twist.twist.linear.z = vb.z();
  m.twist.twist.angular.x = w.x();
  m.twist.twist.angular.y = w.y();
  m.twist.twist.angular.z = w.z();
  Eigen::Matrix<double, 6, 15> J = Eigen::Matrix<double, 6, 15>::Zero();
  // Map position and attitude error into base_link pose covariance, including
  // the rotational contribution caused by the IMU-to-base lever arm.
  J.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity();
  J.block<3, 3>(0, 6) = e.x.R * skew(lever_);
  J.block<3, 3>(3, 6) = e.x.R;
  const Eigen::Matrix<double, 6, 6> pose_cov = J * e.P * J.transpose();
  for (int i = 0; i < 6; ++i) {
    for (int j = 0; j < 6; ++j) {
      m.pose.covariance[i * 6 + j] = pose_cov(i, j);
    }
  }

  // V maps the 15D state error to base-frame twist. N adds the fixed angular
  // measurement noise contribution at the displaced base reference point.
  Eigen::Matrix<double, 6, 15> V = Eigen::Matrix<double, 6, 15>::Zero();
  V.block<3, 3>(0, 3) = e.x.R.transpose();
  V.block<3, 3>(0, 6) = skew(e.x.R.transpose() * e.x.v);
  V.block<3, 3>(0, 9) = -skew(lever_);
  V.block<3, 3>(3, 9) = -Eigen::Matrix3d::Identity();
  Eigen::Matrix<double, 6, 3> N = Eigen::Matrix<double, 6, 3>::Zero();
  N.block<3, 3>(0, 0) = skew(lever_);
  N.block<3, 3>(3, 0) = Eigen::Matrix3d::Identity();
  const Eigen::Matrix<double, 6, 6> twist_cov =
      V * e.P * V.transpose() + kAngularRateVariance * N * N.transpose();
  for (int i = 0; i < 6; ++i) {
    for (int j = 0; j < 6; ++j) {
      m.twist.covariance[i * 6 + j] = twist_cov(i, j);
    }
  }
  if (!covariance_available) {
    m.pose.covariance.fill(std::numeric_limits<double>::quiet_NaN());
    m.twist.covariance.fill(std::numeric_limits<double>::quiet_NaN());
  }
  if (target) {
    target->publish(m);
    return;
  }
  // This prediction topic is an independent diagnostic/visualization stream;
  // formal localization and compatibility interfaces remain trigger-gated.
  prediction_pose_->publish(prediction);
  if (publishing_enabled_.load()) {
    odom_->publish(m);
    last_odometry_ns_ = e.x.stamp_ns;
    pose_->publish(prediction);
    geometry_msgs::msg::PoseWithCovarianceStamped pose_covariance;
    pose_covariance.header = m.header;
    pose_covariance.pose = m.pose;
    pose_cov_->publish(pose_covariance);

    geometry_msgs::msg::TwistWithCovarianceStamped twist_covariance;
    twist_covariance.header = m.header;
    twist_covariance.header.frame_id = m.child_frame_id;
    twist_covariance.twist = m.twist;
    filtered_twist_cov_->publish(twist_covariance);
    geometry_msgs::msg::TwistStamped twist;
    twist.header = twist_covariance.header;
    twist.twist = m.twist.twist;
    filtered_twist_->publish(twist);
    if (smoother_ && odom_smooth_) {
      CorrectionSmootherInput input;
      input.stamp_ns = e.x.stamp_ns;
      input.p_raw_map = pb.head<2>();
      input.v_map = (e.x.R * vb).head<2>();
      input.yaw_rad = std::atan2(e.x.R(1, 0), e.x.R(0, 0));
      const auto smoothed = smoother_->update(input);
      nav_msgs::msg::Odometry smooth_message = m;
      smooth_message.pose.pose.position.x = smoothed.p_smooth_map.x();
      smooth_message.pose.pose.position.y = smoothed.p_smooth_map.y();
      odom_smooth_->publish(smooth_message);
      publishSmootherDiagnostic(smoothed, e, imu, pb);
    }
  }
}

/**
 * @brief Publish selected specific force and, when available, vehicle motion.
 * @param imu Selected source sample; its sensor Header timestamp is preserved.
 * @param vxy Optional Kistler/Wheel velocity in base_link axes, metres per second.
 * @param variance Selected per-axis observation variances in square metres per second.
 */
void OutputAdapter::publishRawMotion(const ImuSample& imu,
                                     const Eigen::Vector2d* vxy,
                                     const Eigen::Vector2d& variance)
{
  if (!publishing_enabled_.load()) {
    return;
  }
  geometry_msgs::msg::Vector3Stamped a;
  a.header.stamp = toStamp(imu.stamp_ns);
  a.header.frame_id = "imu_enu";
  a.vector.x = imu.force.x();
  a.vector.y = imu.force.y();
  a.vector.z = imu.force.z();
  acc_->publish(a);
  if (!vxy) {
    return;
  }
  geometry_msgs::msg::TwistWithCovarianceStamped t;
  t.header.stamp = toStamp(imu.stamp_ns);
  t.header.frame_id = "base_link";
  t.twist.twist.linear.x = vxy->x();
  t.twist.twist.linear.y = vxy->y();
  t.twist.twist.angular.x = imu.omega.x();
  t.twist.twist.angular.y = imu.omega.y();
  t.twist.twist.angular.z = imu.omega.z();
  t.twist.covariance[0] = variance.x();
  t.twist.covariance[7] = variance.y();
  t.twist.covariance[14] = 0.01;
  t.twist.covariance[21] = kAngularRateVariance;
  t.twist.covariance[28] = kAngularRateVariance;
  t.twist.covariance[35] = kAngularRateVariance;
  twist_->publish(t);
}
} // namespace eskf_localizer
