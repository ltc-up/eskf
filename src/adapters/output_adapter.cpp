#include "eskf_localizer/adapters/output_adapter.hpp"

#include <limits>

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
  candidate_ = n.create_publisher<nav_msgs::msg::Odometry>(
      n.get_parameter("topics.output_candidate").as_string(), 10);
  const std::array<const char*, 11> comparison_topics{"topics.output_candidate_b0",
                                                      "topics.output_candidate_b10",
                                                      "topics.output_candidate_c20_0",
                                                      "topics.output_candidate_c20_10",
                                                      "topics.output_candidate_c50_0",
                                                      "topics.output_candidate_c50_10",
                                                      "topics.output_candidate_c100_0",
                                                      "topics.output_candidate_c100_10",
                                                      "topics.output_candidate_c200_0",
                                                      "topics.output_candidate_c200_10",
                                                      "topics.output_candidate_d_joint_0"};
  for (size_t i = 0; i < comparison_topics.size(); ++i) {
    comparison_candidates_[i] = n.create_publisher<nav_msgs::msg::Odometry>(
        n.get_parameter(comparison_topics[i]).as_string(), 10);
  }
  prediction_pose_ = n.create_publisher<geometry_msgs::msg::PoseStamped>(
      n.get_parameter("topics.pose_prediction").as_string(), rclcpp::QoS(200).best_effort());
  twist_ = n.create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
      n.get_parameter("topics.twist_compat").as_string(), 10);
  acc_ = n.create_publisher<geometry_msgs::msg::Vector3Stamped>(
      n.get_parameter("topics.acc_compat").as_string(), 10);
}

/**
 * @brief Publish map/base_link Odometry shifted from the IMU state reference point.
 * @param e Current IMU-origin estimate and 15-by-15 covariance.
 * @param imu Held sample used for angular lever-arm velocity compensation.
 */
void OutputAdapter::publishEstimate(const Estimate& e, const ImuSample& imu)
{
  publishOdometry(e, imu, false, true);
}

/** @brief Publish the internal seed stream without the formal-publication gate. */
void OutputAdapter::publishSeed(const Estimate& e, const ImuSample& imu)
{
  if (e.x.stamp_ns <= 0 || imu.stamp_ns != e.x.stamp_ns || !e.x.p.allFinite() ||
      !e.x.v.allFinite() || !e.P.allFinite()) {
    return;
  }
  publishOdometry(e, imu, false, true, seed_);
}

void OutputAdapter::publishCandidate(const Estimate& e,
                                     const ImuSample& imu,
                                     bool covariance_available)
{
  if (publishing_enabled_.load()) {
    publishOdometry(e, imu, true, covariance_available);
  }
}

void OutputAdapter::publishComparisonCandidate(size_t stream,
                                               const Estimate& e,
                                               const ImuSample& imu,
                                               bool covariance_available)
{
  if (publishing_enabled_.load() && stream < comparison_candidates_.size()) {
    publishOdometry(e, imu, true, covariance_available, comparison_candidates_[stream]);
  }
}

void OutputAdapter::publishOdometry(
    const Estimate& e,
    const ImuSample& imu,
    bool candidate,
    bool covariance_available,
    const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr& target)
{
  nav_msgs::msg::Odometry m;
  m.header.stamp = toStamp(e.x.stamp_ns);
  m.header.frame_id = "map";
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
    // The observer's covariance has not been modeled. NaN explicitly prevents
    // treating the posterior covariance as calibrated output uncertainty.
    m.pose.covariance.fill(std::numeric_limits<double>::quiet_NaN());
    m.twist.covariance.fill(std::numeric_limits<double>::quiet_NaN());
  }
  if (candidate || target) {
    (target ? target : candidate_)->publish(m);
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
  }
}

/**
 * @brief Publish selected specific force and, when available, vehicle motion.
 * @param imu Selected source sample; its sensor Header timestamp is preserved.
 * @param vxy Optional Kistler/Wheel velocity in base_link axes, metres per second.
 * @param variance Shared selected-velocity variance in square metres per second.
 */
void OutputAdapter::publishRawMotion(const ImuSample& imu,
                                     const Eigen::Vector2d* vxy,
                                     double variance)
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
  t.twist.covariance[0] = variance;
  t.twist.covariance[7] = variance;
  t.twist.covariance[14] = 0.01;
  t.twist.covariance[21] = kAngularRateVariance;
  t.twist.covariance[28] = kAngularRateVariance;
  t.twist.covariance[35] = kAngularRateVariance;
  twist_->publish(t);
}
} // namespace eskf_localizer
