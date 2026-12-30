#include "eskf_localizer/ros/eskf_node.hpp"
#include "eskf_localizer/adapters/message_utils.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <string>

#include "eskf_localizer/adapters/position_adapters.hpp"
#include "eskf_localizer/adapters/imu_adapter.hpp"
#include "eskf_localizer/manager/imu_input_manager.hpp"
#include "eskf_localizer/adapters/velocity_adapter.hpp"

using namespace eskf_localizer;

TEST(Adapters, GnssEnuAndNedUncertainty)
{
  GnssAdapter adapter(24.4710399, 54.605548, 0.);
  vectornav_msgs::msg::GpsGroup m;
  m.header.stamp.sec = 10;
  m.group_fields = m.GPSGROUP_POSLLA | m.GPSGROUP_POSU;
  m.fix = 8;
  m.poslla.x = 24.4710399;
  m.poslla.y = 54.605548;
  m.poslla.z = std::numeric_limits<double>::quiet_NaN();
  m.posu.x = 2.;
  m.posu.y = 3.;
  m.posu.z = std::numeric_limits<double>::quiet_NaN();
  auto z = adapter.convert(m);
  EXPECT_TRUE(z.fix_valid);
  EXPECT_NEAR(z.position_map.norm(), 0., 1e-8);
  EXPECT_DOUBLE_EQ(z.covariance(0, 0), 9.);
  EXPECT_DOUBLE_EQ(z.covariance(1, 1), 4.);
  m.fix = 3;
  EXPECT_FALSE(adapter.convert(m).fix_valid);
  m.fix = 8;
  m.poslla.y += 0.0001;
  EXPECT_GT(adapter.convert(m).position_map.x(), 9.);
  m.posu.x = -1.;
  EXPECT_FALSE(adapter.convert(m).fix_valid);
}

TEST(Adapters, ImuAndVelocityFrames)
{
  ImuAdapter imu(Eigen::AngleAxisd(3.141592653589793, Eigen::Vector3d::UnitZ()).toRotationMatrix());
  sensor_msgs::msg::Imu m;
  m.header.stamp.sec = 1;
  m.angular_velocity.x = 2.;
  m.linear_acceleration.y = 3.;
  auto s = imu.bosch(m);
  EXPECT_NEAR(s.omega.x(), -2., 1e-12);
  EXPECT_NEAR(s.force.y(), -3., 1e-12);
  VelocityAdapter velocity;
  eav25_bsu_msgs::msg::Kistler k;
  k.header.stamp.sec = 2;
  k.velocity_raw.x = 3.;
  EXPECT_TRUE(velocity.optical(k, true).status_good);
  EXPECT_FALSE(velocity.optical(k, false).status_good);
  eav26_bsu_msgs::msg::WheelSpeed w;
  w.header.stamp.sec = 2;
  w.rl_rad_s = 10.;
  w.rr_rad_s = 10.;
  EXPECT_NEAR(velocity.wheel(w, 0.).speed_m_s, 3.0672, 1e-12);

  w.fl_rad_s = 4.;
  w.fr_rad_s = 6.;
  const auto native = velocity.wheel(w, 0.);
  EXPECT_NEAR(native.raw_median_mps, 8. * kWheelRadiusM, 1e-12);
  EXPECT_NEAR(native.raw_max_mps, 10. * kWheelRadiusM, 1e-12);

}

TEST(Adapters, KistlerWheelArbitrationNeedsRecentAcceptedSample)
{
  VelocityAdapter adapter;
  eav25_bsu_msgs::msg::Kistler sample;
  sample.header.stamp.sec = 2;
  sample.header.frame_id = "kistler";
  sample.velocity_raw.x = 8.0;
  sample.velocity_raw.y = 1.0;
  sample.resultant_velocity_raw.x = 8.0;
  adapter.setStatus(2000000000LL, 0);
  EXPECT_FALSE(adapter.opticalUsableAt(2000000000LL));
  EXPECT_TRUE(adapter.checkedOptical(sample, 8.0).measurement.status_good);
  EXPECT_TRUE(adapter.opticalUsableAt(2000000000LL));
  adapter.setStatus(1990000000LL, 1); // delayed fault cannot supersede newer status
  EXPECT_TRUE(adapter.opticalUsableAt(2000000000LL));
  adapter.setStatus(2100000000LL, 1);
  EXPECT_FALSE(adapter.opticalUsableAt(2100000000LL));
  adapter.setStatus(2200000000LL, 0);
  EXPECT_FALSE(adapter.opticalUsableAt(2200000000LL));
  sample.header.stamp.nanosec = 200000000;
  EXPECT_TRUE(adapter.checkedOptical(sample, 8.0).measurement.status_good);
  EXPECT_TRUE(adapter.opticalUsableAt(2200000000LL));
  EXPECT_FALSE(adapter.opticalUsableAt(2350000000LL));
}

TEST(Adapters, LidarRejectedSentinel)
{
  LidarPoseAdapter adapter;
  geometry_msgs::msg::PoseWithCovarianceStamped m;
  m.header.frame_id = "map";
  m.header.stamp.sec = 1;
  m.pose.pose.orientation.w = 1.;
  for (int i = 0; i < 6; ++i) {
    m.pose.covariance[i * 7] = .25;
  }
  LidarPoseMeasurement out;
  std::string reason;
  m.pose.covariance[0] = 100.;
  EXPECT_FALSE(adapter.convert(m, out, reason));
  EXPECT_NE(reason.find("COVARIANCE_DIAGONAL_INVALID index=0"), std::string::npos);
  m.pose.covariance[0] = .25;
  EXPECT_TRUE(adapter.convert(m, out, reason));
  EXPECT_EQ(reason, "VALID");
  EXPECT_EQ(out.stamp_ns, 1000000000LL);
  m.header.frame_id = "odom";
  EXPECT_FALSE(adapter.convert(m, out, reason));
  m.header.frame_id = "map";
  m.header.stamp.sec = 0;
  EXPECT_FALSE(adapter.convert(m, out, reason));
  m.header.stamp.sec = 1;
  m.pose.pose.orientation.w = 0.;
  EXPECT_FALSE(adapter.convert(m, out, reason));
  m.pose.pose.orientation.w = 1.;
  m.pose.covariance[1] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(adapter.convert(m, out, reason));
}

TEST(Adapters, LidarWholeFrameSentinelAndFinitePosition)
{
  LidarPoseAdapter adapter;
  geometry_msgs::msg::PoseWithCovarianceStamped m;
  m.header.frame_id = "map";
  m.header.stamp.sec = 1;
  m.pose.pose.orientation.w = 1.;
  for (int i = 0; i < 6; ++i) {
    m.pose.covariance[i * 7] = .25;
  }
  LidarPoseMeasurement out;
  std::string reason;
  ASSERT_TRUE(adapter.convert(m, out, reason));
  EXPECT_EQ(reason, "VALID");

  // Any invalid attitude covariance invalidates the whole frame.
  m.pose.covariance[3 * 7] = 50.;
  EXPECT_FALSE(adapter.convert(m, out, reason));
  EXPECT_NE(reason.find("COVARIANCE_DIAGONAL_INVALID index=3"), std::string::npos);
  m.pose.covariance[3 * 7] = .25;
  m.pose.covariance[5 * 7] = 50.;
  EXPECT_FALSE(adapter.convert(m, out, reason));
  EXPECT_NE(reason.find("COVARIANCE_DIAGONAL_INVALID index=5"), std::string::npos);
  m.pose.covariance[5 * 7] = .25;
  m.pose.pose.position.x = INFINITY;
  EXPECT_FALSE(adapter.convert(m, out, reason));
  m.pose.pose.position.x = 0.;
  ASSERT_TRUE(adapter.convert(m, out, reason));
}

TEST(Adapters, ImuPrimaryBackupRecoveryAndMissingSources)
{
  ImuInputManager::Config config;
  config.vectornav_fallback = true;
  config.calibration_min_pairs = 10;
  ImuInputManager manager(config);
  const int64_t start = 1000000000LL;
  for (int i = 0; i <= 50; ++i) {
    ImuSample bosch;
    bosch.stamp_ns = start + static_cast<int64_t>(i) * 5000000LL;
    bosch.omega.x() = 0.1;
    bosch.force.z() = 9.8;
    auto selected = manager.ingestBosch(bosch);
    ASSERT_EQ(selected.samples.size(), 1U);
    EXPECT_EQ(selected.source, ImuSource::BOSCH);
    manager.confirmCommitted(selected.samples.back().stamp_ns);
    if (i % 2 == 0) {
      ImuSample vectornav = bosch;
      vectornav.omega.x() += 0.02;
      vectornav.force.z() += 0.1;
      EXPECT_TRUE(manager.ingestVectorNav(vectornav).samples.empty());
    }
  }
  EXPECT_GE(manager.calibrationPairs(), 10);
  for (int i = 26; i <= 31; ++i) {
    ImuSample vectornav;
    vectornav.stamp_ns = start + static_cast<int64_t>(i) * 10000000LL;
    vectornav.omega.x() = 0.12;
    vectornav.force.z() = 9.9;
    auto selected = manager.ingestVectorNav(vectornav);
    if (i < 31) {
      EXPECT_TRUE(selected.samples.empty());
    } else {
      EXPECT_TRUE(selected.switched);
      ASSERT_EQ(selected.samples.size(), 6U);
      EXPECT_EQ(selected.source, ImuSource::VECTORNAV);
      EXPECT_NEAR(selected.samples.back().omega.x(), 0.1, 1e-9);
      EXPECT_NEAR(selected.samples.back().force.z(), 9.8, 1e-9);
      for (const auto& sample : selected.samples) {
        manager.confirmCommitted(sample.stamp_ns);
      }
    }
  }
  ImuSample recovered;
  recovered.stamp_ns = start + 315000000LL;
  recovered.omega.x() = 0.1;
  recovered.force.z() = 9.8;
  auto selected = manager.ingestBosch(recovered);
  EXPECT_TRUE(selected.switched);
  EXPECT_EQ(selected.source, ImuSource::BOSCH);
  EXPECT_EQ(selected.samples.size(), 1U);
  EXPECT_TRUE(manager.ingestBosch(recovered).samples.empty());
  EXPECT_TRUE(manager.bothUnavailable(start + 400000000LL));
}

TEST(Adapters, BoschGapRequiresBridgeAndRecoversAfterVectorNavHandoff)
{
  ImuInputManager::Config config;
  config.vectornav_fallback = true;
  config.calibration_min_pairs = 10;
  ImuInputManager manager(config);
  const int64_t start = 1000000000LL;

  for (int i = 0; i <= 40; ++i) {
    ImuSample bosch;
    bosch.stamp_ns = start + static_cast<int64_t>(i) * 5000000LL;
    bosch.force.z() = 9.8;
    ASSERT_EQ(manager.ingestBosch(bosch).samples.size(), 1U);
    manager.confirmCommitted(bosch.stamp_ns);

    if (i % 2 == 0) {
      ImuSample vectornav = bosch;
      EXPECT_TRUE(manager.ingestVectorNav(vectornav).samples.empty());
    }
  }

  ImuSample gap_sample;
  gap_sample.stamp_ns = start + 260000000LL;
  gap_sample.force.z() = 9.8;
  EXPECT_EQ(manager.ingestBosch(gap_sample).reason, "BOSCH_SAMPLE_GAP");

  ImuSample bridge;
  bridge.stamp_ns = start + 210000000LL;
  bridge.force.z() = 9.8;
  auto handoff = manager.ingestVectorNav(bridge);
  EXPECT_TRUE(handoff.switched);
  ASSERT_EQ(handoff.samples.size(), 1U);
  EXPECT_EQ(handoff.samples.front().stamp_ns, bridge.stamp_ns);
  manager.confirmCommitted(bridge.stamp_ns);

  ImuSample next_bridge = bridge;
  next_bridge.stamp_ns += 10000000LL;
  ASSERT_EQ(manager.ingestVectorNav(next_bridge).samples.size(), 1U);
  manager.confirmCommitted(next_bridge.stamp_ns);

  ImuSample recovered = gap_sample;
  recovered.stamp_ns = start + 265000000LL;
  auto resumed = manager.ingestBosch(recovered);
  EXPECT_TRUE(resumed.switched);
  ASSERT_EQ(resumed.samples.size(), 1U);
  EXPECT_EQ(resumed.samples.front().stamp_ns, recovered.stamp_ns);
}

TEST(Adapters, BoschGapWithoutBackupWaitsForBridge)
{
  ImuInputManager manager;
  const int64_t start = 1000000000LL;
  ImuSample bosch;
  bosch.stamp_ns = start;
  bosch.force.z() = 9.8;
  ASSERT_EQ(manager.ingestBosch(bosch).samples.size(), 1U);
  manager.confirmCommitted(bosch.stamp_ns);

  bosch.stamp_ns = start + 60000000LL;
  EXPECT_EQ(manager.ingestBosch(bosch).reason, "BOSCH_SAMPLE_GAP");
  bosch.stamp_ns += 5000000LL;
  EXPECT_EQ(manager.ingestBosch(bosch).reason, "BOSCH_WAITING_FOR_BRIDGE");
  EXPECT_EQ(manager.lastOutputStamp(), start);
}

TEST(Adapters, RecoverySampleRequiresFreshRealHeaderAndFiniteData)
{
  ImuInputManager manager;
  ImuSample sample;
  sample.stamp_ns = 2000000000LL;
  sample.omega.z() = 0.01;
  sample.force.z() = 9.80665;
  ASSERT_EQ(manager.ingestBosch(sample).samples.size(), 1U);
  EXPECT_FALSE(manager.freshRecoverySample(sample.stamp_ns + 100000001LL, 100000000LL));
  ASSERT_TRUE(manager.freshRecoverySample(sample.stamp_ns + 50000000LL, 100000000LL));
  EXPECT_EQ(manager.freshRecoverySample(sample.stamp_ns + 50000000LL, 100000000LL)->stamp_ns,
            sample.stamp_ns);
  EXPECT_FALSE(manager.freshRecoverySample(sample.stamp_ns - 1LL, 100000000LL));

  ImuSample invalid = sample;
  invalid.stamp_ns += 10000000LL;
  invalid.force.x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(manager.ingestBosch(invalid).reason, "BOSCH_INVALID");
  EXPECT_EQ(manager.freshRecoverySample(sample.stamp_ns + 20000000LL, 100000000LL)->stamp_ns,
            sample.stamp_ns);
}

TEST(Adapters, BoschShortGapUsesBoundedHoldWithoutFallback)
{
  ImuInputManager manager;
  ImuSample sample;
  sample.stamp_ns = 1000000000LL;
  sample.force.z() = 9.80665;
  ASSERT_EQ(manager.ingestBosch(sample).samples.size(), 1U);
  manager.confirmCommitted(sample.stamp_ns);

  sample.stamp_ns += 40000000LL;
  const auto recovered = manager.ingestBosch(sample);
  ASSERT_EQ(recovered.samples.size(), 1U);
  EXPECT_EQ(recovered.samples.front().stamp_ns, sample.stamp_ns);
  EXPECT_EQ(recovered.reason, "BOSCH_CONTINUE");
  EXPECT_EQ(manager.lastOutputStamp(), 1000000000LL);
  manager.confirmCommitted(sample.stamp_ns);
  EXPECT_EQ(manager.lastOutputStamp(), sample.stamp_ns);
}

TEST(Adapters, ImuFirPassThroughAndCausalTimestamp)
{
  ImuInputManager passthrough;
  ImuSample first;
  first.stamp_ns = 1000000000LL;
  first.omega.x() = 1.0;
  first.force.z() = 9.8;
  auto output = passthrough.ingestBosch(first);
  ASSERT_EQ(output.samples.size(), 1U);
  EXPECT_EQ(output.samples[0].stamp_ns, first.stamp_ns);
  EXPECT_DOUBLE_EQ(output.samples[0].omega.x(), 1.0);

  ImuInputManager::Config config;
  config.bosch_fir = {0.5, 0.5};
  ImuInputManager filtered(config);
  ASSERT_EQ(filtered.ingestBosch(first).samples.size(), 1U);
  ImuSample second = first;
  second.stamp_ns += 5000000LL;
  second.omega.x() = 3.0;
  output = filtered.ingestBosch(second);
  ASSERT_EQ(output.samples.size(), 1U);
  EXPECT_EQ(output.samples[0].stamp_ns, second.stamp_ns);
  EXPECT_DOUBLE_EQ(output.samples[0].omega.x(), 2.0);
  EXPECT_TRUE(filtered.ingestBosch(first).samples.empty());
}

TEST(Adapters, KistlerStatusZeroFaultAndDuplicateSample)
{
  VelocityAdapter adapter;
  eav25_bsu_msgs::msg::Kistler sample;
  sample.header.stamp.sec = 10;
  sample.velocity_raw.x = 8.0;
  sample.velocity_raw.y = 0.2;
  sample.resultant_velocity_raw.x = 0.0;
  sample.header.frame_id = "wrong_frame";
  EXPECT_EQ(adapter.checkedOptical(sample, 8.0).reason, "FRAME_INVALID");
  sample.header.frame_id = "kistler";
  adapter.setStatus(10000000000LL, 1);
  EXPECT_EQ(adapter.checkedOptical(sample, 8.0).reason, "STATUS_INVALID");
  sample.header.stamp.nanosec = 10000000;
  adapter.setStatus(10010000000LL, 0);
  EXPECT_EQ(adapter.checkedOptical(sample, 8.0).reason, "ZERO_RESULTANT_WHEEL_MISMATCH");
  sample.header.stamp.nanosec = 20000000;
  sample.resultant_velocity_raw.x = 8.0;
  auto valid = adapter.checkedOptical(sample, 8.0);
  EXPECT_TRUE(valid.measurement.status_good);
  EXPECT_EQ(valid.measurement.stamp_ns, 10020000000LL);
  EXPECT_EQ(adapter.checkedOptical(sample, 8.0).reason, "DUPLICATE_OR_OUT_OF_ORDER");
}


namespace eskf_localizer {

TEST(MessageTime, MalformedTimeCannotAliasManualZero)
{
  builtin_interfaces::msg::Time stamp;
  EXPECT_EQ(stampNs(stamp), 0);
  stamp.nanosec = 1000000000;
  EXPECT_LT(stampNs(stamp), 0);
  stamp.sec = -1;
  EXPECT_LT(stampNs(stamp), 0);
}

class InputQueueTest : public ::testing::Test
{
protected:
  void publishMapPose(EskfNode& node)
  {
    auto& filter = *node.estimator_;
    ImuSample u;
    u.force.z() = 9.80665;
    u.stamp_ns = 2000000000;
    filter.processSelectedImu(u);
    ASSERT_TRUE(filter.acceptInitialPose(Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity(), 0));
    ASSERT_TRUE(filter.initializeIfReady());
    using Pose = geometry_msgs::msg::PoseWithCovarianceStamped;
    auto frontend = std::make_shared<rclcpp::Node>("independent_matcher");
    auto writer = frontend->create_publisher<Pose>("/test/map_match", 10);
    Pose pose;
    pose.header.frame_id = "map";
    pose.header.stamp.sec = 2;
    pose.header.stamp.nanosec = 1000000;
    pose.pose.pose.orientation.w = 1.;
    for (int i = 0; i < 6; ++i) pose.pose.covariance[7 * i] = .25;
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node.get_node_base_interface());
    for (int i = 0; i < 200 && !filter.fusion().lidar_stamp_ns; ++i) {
      if (writer->get_subscription_count()) writer->publish(pose);
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    EXPECT_EQ(filter.fusion().lidar_stamp_ns, 2001000000);
  }

  void checkRewind(EskfNode& node)
  {
    ASSERT_NE(node.restart_reason_, nullptr);
    const auto epoch = node.input_epoch_.load();
    node.enqueueImu(ImuSample{}, true, epoch);
    node.enqueueInput(epoch, [] {}, false, "LIDAR");
    node.enqueueInput(epoch, [] {}, false, nullptr, true);
    bool lost = false;
    bool failed = false;
    auto sub = node.create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        "diagnostics", 10, [&](diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg) {
          for (const auto& item : msg->status) {
            if (item.name == "eskf_localizer/state" && item.level == item.ERROR &&
                item.message.find("LOST") != std::string::npos) lost = true;
            if (item.name == "eskf_localizer/sensor_health" && item.level == item.ERROR &&
                item.message == node.restart_reason_) failed = true;
          }
        });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node.get_node_base_interface());
    for (int i = 0; i < 100 && !(lost && failed); ++i) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_TRUE(lost);
    EXPECT_TRUE(failed);
    EXPECT_FALSE(node.activation_requested_);
    EXPECT_FALSE(node.active_);
    EXPECT_TRUE(node.imu_queue_.empty());
    std::string reason;
    EXPECT_FALSE(node.resetToPose(geometry_msgs::msg::PoseWithCovarianceStamped(), true, reason));
    EXPECT_EQ(reason, "CLOCK_REWIND_RESTART_REQUIRED");
  }

  void checkOptionalGnss(EskfNode& node)
  {
    auto& filter = *node.estimator_;
    ImuSample imu;
    imu.force.z() = 9.80665;
    for (int64_t t = 1000000000LL; t <= 1100000000LL; t += 5000000LL) {
      imu.stamp_ns = t;
      filter.processSelectedImu(imu);
    }
    ASSERT_TRUE(filter.acceptInitialPose(
        Eigen::Vector3d(-3.2, 0., 0.), Eigen::Matrix3d::Identity(), 0));
    ASSERT_TRUE(filter.initializeIfReady());
    imu.stamp_ns += 5000000LL;
    filter.processSelectedImu(imu);
    auto fix = std::make_shared<vectornav_msgs::msg::GpsGroup>();
    fix->header.stamp.sec = 1;
    fix->header.stamp.nanosec = 171000000;
    fix->group_fields = fix->GPSGROUP_POSLLA | fix->GPSGROUP_POSU;
    fix->fix = 8;
    fix->poslla.x = 24.4710399;
    fix->poslla.y = 54.605548;
    fix->posu.x = fix->posu.y = 0.1;
    node.planner_received_ns_ = node.now().nanoseconds();
    node.planner_s_ = 1000.;
    node.planner_traj_ = 4.;
    auto status = [&]() {
      return filter.status(imu.stamp_ns, std::chrono::steady_clock::now(),
                           true, 0, false, node.planner_traj_, node.planner_s_);
    };
    auto unchanged = [&]() {
      const auto before = filter.current();
      auto health = status();
      const auto lidar = filter.fusion().lidar_stamp_ns;
      node.onGnss(fix);
      EXPECT_EQ(filter.current().x.stamp_ns, before.x.stamp_ns);
      EXPECT_EQ(filter.current().x.p, before.x.p);
      EXPECT_EQ(filter.current().x.R, before.x.R);
      EXPECT_EQ(filter.current().x.v, before.x.v);
      EXPECT_EQ(filter.current().P, before.P);
      EXPECT_EQ(status().state, health.state);
      EXPECT_EQ(filter.fusion().lidar_stamp_ns, lidar);
      EXPECT_EQ(status().sources["GNSS"].events.last_good_ns, health.sources["GNSS"].events.last_good_ns);
    };
    unchanged(); // OFF
    ASSERT_TRUE(node.set_parameter(rclcpp::Parameter("use_gnss", 2)).successful);
    node.event_received_ = std::chrono::steady_clock::now();
    node.planner_traj_ = 3.;
    unchanged();
    node.planner_traj_ = 4.;
    fix->poslla.y += 0.001;
    unchanged(); // horizontal outlier
    fix->poslla.y = 54.605548;
    node.onGnss(fix);
    EXPECT_EQ(status().sources["GNSS"].events.last_good_ns, 1103000000LL);
    unchanged(); // duplicate
    node.planner_s_ = 2641.;
    imu.stamp_ns += 5000000LL;
    filter.processSelectedImu(imu);
    fix->header.stamp.nanosec += 5000000;
    unchanged();
    node.planner_s_ = 2640.;
    node.onGnss(fix);
    EXPECT_EQ(status().sources["GNSS"].events.last_good_ns, 1108000000LL);
    EXPECT_EQ(filter.recoveryPositionStamp(1110000000, 1100000000, 4., 2640.), 1108000000);
    EXPECT_EQ(filter.recoveryPositionStamp(1110000000, 1100000000, 4., 2641.), 0);
    const auto before = filter.current();
    ASSERT_TRUE(node.set_parameter(rclcpp::Parameter("use_gnss", 0)).successful);
    ASSERT_TRUE(node.set_parameter(rclcpp::Parameter("use_gnss", 2)).successful);
    fix->header.stamp.nanosec += 5000000;
    unchanged(); // queued before the mode change
    EXPECT_EQ(status().sources["GNSS"].events.last_good_ns, 0);
    EXPECT_EQ(filter.current().P, before.P);
  }

  void exercise(EskfNode& node)
  {
    EXPECT_FALSE(std::isfinite(node.plannerTrajectory(100)));
    node.planner_received_ns_ = 100;
    node.planner_traj_ = 4.;
    EXPECT_EQ(node.plannerTrajectory(500000100), 4.);
    EXPECT_FALSE(std::isfinite(node.plannerTrajectory(500000101)));
    EXPECT_FALSE(std::isfinite(node.plannerTrajectory(99)));
    EXPECT_TRUE(node.formal_100hz_);
    EXPECT_FALSE(node.has_parameter("lidar.pose_observation"));
    EXPECT_FALSE(node.has_parameter("lidar.mode"));
    EXPECT_FALSE(node.has_parameter("kistler.reliability_first_low_speed"));
    EXPECT_THROW(node.set_parameter(rclcpp::Parameter("lidar.pose_observation", std::string("xyz_yaw"))),
                 rclcpp::exceptions::ParameterNotDeclaredException);
    EXPECT_EQ(node.get_parameter("topics.pose_prediction").as_string(), "/localization/eskf/prediction");
    EXPECT_FALSE(node.has_parameter("output.mode"));
    EXPECT_FALSE(node.has_parameter("lidar.position_variance_m2"));
    EXPECT_FALSE(node.has_parameter("lidar.attitude_stddev_deg"));
    EXPECT_FALSE(node.has_parameter("research.event_trace_path"));
    EXPECT_FALSE(node.has_parameter("topics.output_candidate"));
    const auto result_startup = node.set_parameter(rclcpp::Parameter("output.formal_100hz", false));
    EXPECT_FALSE(result_startup.successful);
    EXPECT_TRUE(node.get_parameter("output.formal_100hz").as_bool());
    const auto epoch = node.input_epoch_.load();
    int called = 0;
    auto callback = [&called] { ++called; };
    for (size_t i = 0; i < 2048; ++i) {
      node.enqueueInput(epoch, callback, true, nullptr);
    }
    EXPECT_EQ(node.imu_queue_dropped_window_, 2u);
    for (int i = 0; i < 3; ++i) {
      node.enqueueInput(epoch, callback, false, nullptr, true);
    }
    EXPECT_EQ(node.imu_queue_.size(), 2048u);
    EXPECT_EQ(node.input_queue_dropped_window_, 3u);
    // A receive callback can finish conversion after the epoch changed.
    ++node.input_epoch_;
    node.enqueueInput(epoch, callback, true, nullptr);
    EXPECT_EQ(node.input_queue_dropped_window_, 4u);
    while (!node.imu_queue_.empty()) {
      node.processQueuedInputs();
    }
    EXPECT_EQ(called, 0);
    node.enqueueInput(epoch + 1, callback, true, nullptr);
    node.processQueuedInputs();
    EXPECT_EQ(called, 1);
    const auto result = node.set_parameters_atomically(
        {rclcpp::Parameter("use_wheel_fallback", false), rclcpp::Parameter("use_gnss", 3)});
    EXPECT_FALSE(result.successful);
    EXPECT_TRUE(node.estimator_->modes().use_wheel_fallback);
    EXPECT_EQ(node.estimator_->modes().use_gnss, 0);

    node.last_compute_ros_ns_ = node.now().nanoseconds() + 1000000000LL;
    node.active_ = node.activation_requested_ = true;
    node.processQueuedInputs();
    EXPECT_FALSE(node.active_);
    EXPECT_FALSE(node.activation_requested_);
    EXPECT_EQ(node.input_epoch_.load(), epoch + 2);
  }

  void checkLidarObservationParameter(EskfNode& node)
  {
    auto& filter = *node.estimator_;
    const auto R0 = so3Exp(Eigen::Vector3d(.13, -.21, .42));
    ImuSample imu;
    imu.force.z() = 9.80665;
    for (int64_t t = 1000000000LL; t <= 1100000000LL; t += 5000000LL) {
      imu.stamp_ns = t;
      filter.processSelectedImu(imu);
    }
    ASSERT_TRUE(filter.acceptInitialPose(Eigen::Vector3d::Zero(), R0, 0));
    ASSERT_TRUE(filter.initializeIfReady());
    ASSERT_TRUE(filter.initialized());
    const auto prior = filter.current();
    ASSERT_GT(prior.x.stamp_ns, 0);
    geometry_msgs::msg::PoseWithCovarianceStamped m;
    m.header.frame_id = "map";
    const int64_t stamp = prior.x.stamp_ns + 1000000LL;
    m.header.stamp.sec = static_cast<int32_t>(stamp / 1000000000LL);
    m.header.stamp.nanosec = static_cast<uint32_t>(stamp % 1000000000LL);
    for (int i = 0; i < 6; ++i) {
      m.pose.covariance[i * 7] = i < 3 ? .25 : .01;
    }
    const Eigen::Vector3d p_base = prior.x.p - prior.x.R * node.imu_in_base_;
    m.pose.pose.position.x = p_base.x();
    m.pose.pose.position.y = p_base.y();
    m.pose.pose.position.z = p_base.z();
    const Eigen::Quaterniond q(prior.x.R * so3Exp(Eigen::Vector3d(.2, 0., .01)));
    m.pose.pose.orientation.x = q.x();
    m.pose.pose.orientation.y = q.y();
    m.pose.pose.orientation.z = q.z();
    m.pose.pose.orientation.w = q.w();
    LidarPoseMeasurement z;
    std::string reason;
    ASSERT_TRUE(node.lidar_adapter_.convert(m, z, reason)) << reason;
    EXPECT_EQ(z.stamp_ns, stamp);
    node.onLidar(std::make_shared<geometry_msgs::msg::PoseWithCovarianceStamped>(m));
    EXPECT_EQ(filter.fusion().lidar_stamp_ns, 0);
  }

  void checkLidarParameterRejections()
  {
    const auto expect_rejected = [](const rclcpp::NodeOptions& options) {
      EXPECT_THROW(EskfNode node(options), std::invalid_argument);
    };
    rclcpp::NodeOptions subspace;
    subspace.append_parameter_override("lidar.pose_observation", std::string("xyz_yaw"));
    subspace.append_parameter_override("lidar.enable_subspace", true);
    expect_rejected(subspace);
    rclcpp::NodeOptions adaptive;
    adaptive.append_parameter_override("lidar.pose_observation", std::string("xyz_yaw"));
    adaptive.append_parameter_override("lidar.mode", std::string("quality_adaptive"));
    expect_rejected(adaptive);
    rclcpp::NodeOptions robust;
    robust.append_parameter_override("lidar.pose_observation", std::string("xyz_yaw"));
    robust.append_parameter_override("lidar.robust_update_mode", std::string("bounded_xy_inflation"));
    expect_rejected(robust);
    rclcpp::NodeOptions stationary_isolation;
    stationary_isolation.append_parameter_override("lidar.pose_observation",
                                                   std::string("xyz_yaw"));
    stationary_isolation.append_parameter_override("stationary.enabled", true);
    stationary_isolation.append_parameter_override("stationary.lidar_isolation", true);
    expect_rejected(stationary_isolation);
    rclcpp::NodeOptions unknown;
    unknown.append_parameter_override("lidar.pose_observation", std::string("xyz"));
    expect_rejected(unknown);
  }
};

TEST_F(InputQueueTest, SingleIndependentMapFrontendWithoutSeed)
{
  rclcpp::init(0, nullptr);
  {
    rclcpp::NodeOptions options;
    options.append_parameter_override("topics.lidar_pose", std::string("/test/map_match"));
    EskfNode node(options);
    publishMapPose(node);
  }
  rclcpp::shutdown();
}

TEST_F(InputQueueTest, GnssIsolationDelayAndReentry)
{
  rclcpp::init(0, nullptr);
  {
    rclcpp::NodeOptions options;
    options.append_parameter_override("gnss.header_delay_ms", 68.0);
    options.append_parameter_override("gnss.auto_region.enabled", true);
    options.append_parameter_override("gnss.auto_region.trajectory_id", 4.);
    options.append_parameter_override("gnss.auto_region.minimum_station_m", 680.);
    options.append_parameter_override("gnss.auto_region.maximum_station_m", 2640.);
    EskfNode node(options);
    checkOptionalGnss(node);
  }
  rclcpp::shutdown();
}

TEST_F(InputQueueTest, ReservedCapacityEpochIsolationAndAtomicModeFailure)
{
  rclcpp::init(0, nullptr);
  {
    EskfNode node;
    exercise(node);
    checkRewind(node);
  }
  rclcpp::shutdown();
}

TEST_F(InputQueueTest, FixedLidarMigrationAndRetiredResearchModes)
{
  rclcpp::init(0, nullptr);
  {
    rclcpp::NodeOptions options;
    options.append_parameter_override("lidar.pose_observation", std::string("xyz_yaw"));
    EXPECT_THROW(EskfNode{options}, std::invalid_argument);
  }
  {
    EskfNode node;
    EXPECT_FALSE(node.has_parameter("lidar.pose_observation"));
    checkLidarObservationParameter(node);
  }
  {
    rclcpp::NodeOptions legacy;
    legacy.append_parameter_override("lidar.mode", std::string("legacy_fixed"));
    legacy.append_parameter_override("lidar.pose_observation", std::string("xyz_rpy"));
    legacy.append_parameter_override("kistler.reliability_first_low_speed", false);
    EskfNode node(legacy);
    EXPECT_EQ(node.get_parameter("lidar.pose_observation").as_string(), "xyz_rpy");
    EXPECT_FALSE(node.set_parameter(rclcpp::Parameter("lidar.pose_observation", std::string("xyz_yaw"))).successful);
  }
  {
    rclcpp::NodeOptions retired;
    retired.append_parameter_override("kistler.reliability_first_low_speed", true);
    EXPECT_THROW(EskfNode{retired}, std::invalid_argument);
    rclcpp::NodeOptions old_wheel;
    old_wheel.append_parameter_override("use_legacy_wheel_twist", true);
    EXPECT_THROW(EskfNode{old_wheel}, std::invalid_argument);
  }
  checkLidarParameterRejections();
  rclcpp::shutdown();
}

TEST(OutputAdapter, FormalMessagesUseOneBaseSnapshotAndDoNotGateSeed)
{
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  rclcpp::NodeOptions options;
  options.context(context).use_intra_process_comms(true);
  auto node = std::make_shared<rclcpp::Node>("formal_output_test", options);
  const std::pair<const char*, const char*> topics[]{
      {"odom", "/localization/pose_twist_fusion_filter/kinematic_state"},
      {"seed_odom", "/localization/eskf/seed_odom"},
      {"pose", "/pose"},
      {"pose_with_covariance", "/localization/pose_with_covariance"},
      {"filtered_twist", "/twist"},
      {"filtered_twist_with_covariance", "/twist_with_covariance"},
      {"pose_prediction", "/test_prediction"},
      {"twist_compat", "/test_raw_twist"},
      {"acc_compat", "/test_raw_acc"},
  };
  for (const auto& [key, topic] : topics) {
    node->declare_parameter(std::string("topics.") + key, std::string(topic));
  }
  OutputAdapter output(*node, Eigen::Vector3d(2., 0., 0.));
  nav_msgs::msg::Odometry::ConstSharedPtr odom;
  nav_msgs::msg::Odometry::ConstSharedPtr seed;
  geometry_msgs::msg::PoseStamped::ConstSharedPtr pose;
  geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr cov;
  geometry_msgs::msg::TwistStamped::ConstSharedPtr twist;
  geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr twist_cov;
  auto odom_sub = node->create_subscription<nav_msgs::msg::Odometry>(
      "/localization/pose_twist_fusion_filter/kinematic_state", 10,
      [&odom](nav_msgs::msg::Odometry::ConstSharedPtr msg) { odom = msg; });
  auto seed_sub = node->create_subscription<nav_msgs::msg::Odometry>(
      "/localization/eskf/seed_odom", 10,
      [&seed](nav_msgs::msg::Odometry::ConstSharedPtr msg) { seed = msg; });
  auto pose_sub = node->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/pose", 1, [&pose](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) { pose = msg; });
  auto cov_sub = node->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/localization/pose_with_covariance", 1,
      [&cov](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) { cov = msg; });
  auto twist_sub = node->create_subscription<geometry_msgs::msg::TwistStamped>(
      "/twist", 1, [&twist](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) { twist = msg; });
  auto twist_cov_sub = node->create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
      "/twist_with_covariance", 1,
      [&twist_cov](geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr msg) {
        twist_cov = msg;
      });

  rclcpp::ExecutorOptions executor_options;
  executor_options.context = context;
  rclcpp::executors::SingleThreadedExecutor executor(executor_options);
  executor.add_node(node);
  Estimate estimate;
  estimate.x.stamp_ns = 1234567890;
  estimate.x.p.x() = 5.;
  ImuSample imu;
  imu.stamp_ns = estimate.x.stamp_ns;
  output.publishEstimate(estimate, imu);
  output.publishSeed(estimate, imu);
  executor.spin_some();
  ASSERT_TRUE(seed);
  ASSERT_FALSE(odom || pose || cov || twist || twist_cov);

  output.setPublishingEnabled(true);
  output.publishEstimate(estimate, imu);
  executor.spin_some();
  ASSERT_TRUE(odom && pose && cov && twist && twist_cov);
  EXPECT_EQ(pose->header, odom->header);
  EXPECT_EQ(cov->header, odom->header);
  EXPECT_EQ(twist->header, twist_cov->header);
  EXPECT_EQ(twist->header.stamp, odom->header.stamp);
  EXPECT_EQ(twist->header.frame_id, odom->child_frame_id);
  EXPECT_EQ(pose->pose, odom->pose.pose);
  EXPECT_EQ(cov->pose, odom->pose);
  EXPECT_EQ(output.basePose(estimate), odom->pose);
  EXPECT_EQ(twist->twist, odom->twist.twist);
  EXPECT_EQ(twist_cov->twist, odom->twist);
  EXPECT_DOUBLE_EQ(cov->pose.pose.position.x, 3.);
  EXPECT_DOUBLE_EQ(cov->pose.covariance[7], 5.);  // 1 m² + lever² × 1 rad².
}

} // namespace eskf_localizer


// FA69: the 30 ms candidate reserves time for a real backup sample before the
// existing 50 ms output deadline. No sample is fabricated on a missing stream.
TEST(Adapters, ImuDeadlineCandidateFaultMatrix)
{
  constexpr int64_t ms = 1000000LL;
  constexpr int64_t t0 = 1000000000LL;
  for (bool calibrated : {false, true}) {
    for (bool backup_present : {false, true}) {
      ImuInputManager::Config c;
      c.vectornav_fallback = true;
      c.bosch_timeout_ns = 30 * ms;
      c.calibration_min_pairs = calibrated ? 5 : 1000;
      ImuInputManager m(c);
      auto b = [&](int64_t t) { ImuSample s; s.stamp_ns=t; s.force.z()=9.8; return s; };
      auto commit = [&](const ImuSelection& r) {
        for (const auto& s : r.samples) {
          EXPECT_GT(s.stamp_ns, m.lastOutputStamp());
          m.confirmCommitted(s.stamp_ns);
        }
      };
      for (int i=0;i<=40;++i) {
        commit(m.ingestBosch(b(t0 + i*5*ms)));
        if (i%2==0) { EXPECT_TRUE(m.ingestVectorNav(b(t0+i*5*ms)).samples.empty()); }
      }
      const auto last = t0+200*ms;
      ASSERT_EQ(m.lastOutputStamp(), last);
      // Short primary delay does not force a switch.
      if (backup_present) { EXPECT_TRUE(m.ingestVectorNav(b(last+10*ms)).samples.empty()); }
      commit(m.ingestBosch(b(last+15*ms)));
      EXPECT_EQ(m.source(), ImuSource::BOSCH);
      auto invalid=b(last+20*ms); invalid.omega.x()=std::numeric_limits<double>::quiet_NaN();
      EXPECT_TRUE(m.ingestVectorNav(invalid).samples.empty());
      auto duplicate=b(last+15*ms);
      EXPECT_TRUE(m.ingestBosch(duplicate).samples.empty());
      if (backup_present) {
        for (int i=2;i<=5;++i) {
          auto r=m.ingestVectorNav(b(last+i*10*ms));
          if (i<5 || !calibrated) EXPECT_TRUE(r.samples.empty());
          else { ASSERT_TRUE(r.switched); EXPECT_EQ(r.source, ImuSource::VECTORNAV); ASSERT_FALSE(r.samples.empty()); }
          commit(r);
        }
      }
      if (backup_present && calibrated) {
        EXPECT_EQ(m.lastOutputStamp(),last+50*ms);
        EXPECT_FALSE(m.bothUnavailable(last+50*ms));
        EXPECT_TRUE(m.ingestBosch(b(last+45*ms)).samples.empty());
        auto recovered=m.ingestBosch(b(last+55*ms));
        EXPECT_TRUE(recovered.switched);commit(recovered);
        EXPECT_TRUE(m.ingestVectorNav(b(last+60*ms)).samples.empty());
        EXPECT_EQ(m.source(),ImuSource::BOSCH);
        // A second outage is independently bridged by fresh backup data.
        for (int i=7;i<=9;++i) commit(m.ingestVectorNav(b(last+i*10*ms)));
        EXPECT_EQ(m.source(),ImuSource::VECTORNAV);
      } else {
        EXPECT_EQ(m.lastOutputStamp(),last+15*ms);
        EXPECT_TRUE(m.bothUnavailable(last+60*ms));
      }
      EXPECT_TRUE(m.bothUnavailable(last+200*ms));
    }
  }
}

TEST(Adapters, ImuFutureHeaderCannotRefreshHealth)
{
  ImuInputManager m;
  ImuSample s; s.stamp_ns=2000000000LL; s.force.z()=9.8;
  EXPECT_FALSE(m.ingestBosch(s).samples.empty());
  EXPECT_TRUE(m.bothUnavailable(s.stamp_ns-1));
  EXPECT_FALSE(m.bothUnavailable(s.stamp_ns));
}


#include "research/d_pair_gate.hpp"
namespace {
struct PairFixture {
  using Gate=eskf_localizer::DPairGate;
  Gate::O::SharedPtr raw=std::make_shared<Gate::O>();
  Gate::O::SharedPtr d=std::make_shared<Gate::O>();
  Gate::H::SharedPtr health=std::make_shared<Gate::H>();
  Gate::Clock::time_point wall=Gate::Clock::now();
  int64_t t=1000000000LL;
  PairFixture(){
    raw->header.stamp.sec=1;raw->header.frame_id="map";raw->child_frame_id="base_link";
    raw->pose.pose.orientation.w=1.;*d=*raw;d->pose.pose.position.y=.1;
    d->pose.covariance.fill(std::numeric_limits<double>::quiet_NaN());
    d->twist.covariance.fill(std::numeric_limits<double>::quiet_NaN());
    health->header.stamp=raw->header.stamp;
    auto& st=health->status.emplace_back();st.name="rear_tracker";st.hardware_id="research";
    st.level=st.OK;st.message="VALID";
    for(auto kv:{std::pair{"valid","1"},std::pair{"status","0"},std::pair{"covariance_available","0"},
         std::pair{"correction_x_m","0"},std::pair{"correction_y_m","0.1"},std::pair{"residual_m","0.1"}}){
      auto& k=st.values.emplace_back();k.key=kv.first;k.value=kv.second;
    }
  }
};
}
TEST(DPairGate, AllOrdersAndDuplicateDoNotRenewUnknownCovariance)
{
  for (const auto order : {std::array{0,1,2},std::array{2,0,1},std::array{1,2,0}}) {
    PairFixture f;PairFixture::Gate g;
    for(size_t i=0;i<order.size();++i){
      auto r=g.put(order[i]==0?f.raw:nullptr,order[i]==1?f.d:nullptr,order[i]==2?f.health:nullptr,f.t,f.wall);
      EXPECT_EQ(bool(r),i==2);
      if(r) { EXPECT_EQ(r->sample,f.d);EXPECT_TRUE(std::isnan(r->sample->pose.covariance[0])); }
    }
    ASSERT_TRUE(g.valid());
    EXPECT_FALSE(g.put({},f.d,{},f.t+40000000,f.wall+std::chrono::milliseconds(40)));
    g.tick(f.t+51000000,f.wall+std::chrono::milliseconds(51));EXPECT_FALSE(g.valid());
  }
}
TEST(DPairGate, RequiresSameHeaderAndFreshThreeParts)
{
  PairFixture f;PairFixture::Gate g;
  EXPECT_FALSE(g.put(f.raw,{},{},f.t,f.wall));
  f.d->header.stamp.nanosec=1;
  EXPECT_FALSE(g.put({},f.d,{},f.t,f.wall));
  EXPECT_FALSE(g.put({},{},f.health,f.t,f.wall));EXPECT_FALSE(g.valid());
  g.tick(f.t,f.wall+std::chrono::milliseconds(51));EXPECT_EQ(g.pending(),0u);
  f.d->header.stamp.nanosec=0;
  EXPECT_FALSE(g.put({},f.d,{},f.t,f.wall+std::chrono::milliseconds(52)));
  EXPECT_FALSE(g.put(f.raw,{},{},f.t,f.wall+std::chrono::milliseconds(52)));
  EXPECT_FALSE(g.put({},{},f.health,f.t,f.wall+std::chrono::milliseconds(52)));
  EXPECT_EQ(g.pending(),0u);EXPECT_FALSE(g.valid());
}
TEST(DPairGate, RejectsInventedCovarianceAndMalformedHealth)
{
  for(int c=0;c<3;++c){
    PairFixture f;PairFixture::Gate g;
    if(c==0)f.d->pose.covariance=f.raw->pose.covariance;
    if(c==1)f.raw->pose.covariance[0]=-1;
    if(c==2)f.health->status[0].values[1].value="0oops";
    g.put(f.raw,{},{},f.t,f.wall);g.put({},f.d,{},f.t,f.wall);
    EXPECT_FALSE(g.put({},{},f.health,f.t,f.wall));EXPECT_FALSE(g.valid());
  }
}
TEST(DPairGate, HealthRevokesAndClockRewindResets)
{
  PairFixture f;PairFixture::Gate g;
  g.put(f.raw,{},{},f.t,f.wall);g.put({},f.d,{},f.t,f.wall);
  ASSERT_TRUE(g.put({},{},f.health,f.t,f.wall));
  f.health->status[0].message="INACTIVE";
  EXPECT_FALSE(g.put({},{},f.health,f.t,f.wall));EXPECT_FALSE(g.valid());
  f.health->status[0].message="VALID";
  g.tick(f.t-100000000,f.wall);EXPECT_EQ(g.stamp(),0);
  g.put(f.raw,{},{},f.t,f.wall);g.put({},f.d,{},f.t,f.wall);
  EXPECT_TRUE(g.put({},{},f.health,f.t,f.wall));
}

TEST(DPairGate, CompleteFutureTripleWaitsForPhysicalTimeWithoutReplacingPriorPair)
{
  PairFixture f;PairFixture::Gate g;
  auto ahead=f.t-3000000;
  EXPECT_FALSE(g.put(f.raw,{},{},ahead,f.wall));
  EXPECT_FALSE(g.put({},f.d,{},ahead,f.wall));
  EXPECT_FALSE(g.put({},{},f.health,ahead,f.wall));
  EXPECT_FALSE(g.valid());EXPECT_EQ(g.pending(),1u);
  EXPECT_FALSE(g.takeReady(f.t-1,f.wall+std::chrono::milliseconds(2)));
  auto ready=g.takeReady(f.t,f.wall+std::chrono::milliseconds(3));ASSERT_TRUE(ready);
  EXPECT_EQ(ready->sample->header,f.raw->header);EXPECT_TRUE(g.valid());
  EXPECT_FALSE(g.takeReady(f.t,f.wall+std::chrono::milliseconds(4)));
  PairFixture next;next.raw->header.stamp.nanosec=10000000;next.d->header.stamp=next.raw->header.stamp;next.health->header.stamp=next.raw->header.stamp;
  EXPECT_FALSE(g.put(next.raw,{},{},f.t+7000000,f.wall+std::chrono::milliseconds(7)));
  EXPECT_FALSE(g.put({},next.d,{},f.t+7000000,f.wall+std::chrono::milliseconds(7)));
  EXPECT_FALSE(g.put({},{},next.health,f.t+7000000,f.wall+std::chrono::milliseconds(7)));
  EXPECT_EQ(g.stamp(),f.t);EXPECT_TRUE(g.valid());
  EXPECT_TRUE(g.takeReady(f.t+10000000,f.wall+std::chrono::milliseconds(10)));
  EXPECT_EQ(g.stamp(),f.t+10000000);
}

TEST(DPairGate, FuturePartialExpiryDoesNotRetireOtherHeadersOrMaskRevocation)
{
  using namespace std::chrono_literals;
  for (bool revoke : {false, true}) {
    PairFixture f, future;
    PairFixture::Gate gate;
    future.raw->header.stamp.nanosec = 10000000;
    gate.put(future.raw, {}, {}, f.t, f.wall);
    gate.put(f.raw, {}, {}, f.t, f.wall + 40ms);
    gate.put({}, f.d, {}, f.t, f.wall + 41ms);
    if (revoke) {
      ASSERT_TRUE(gate.put({}, {}, f.health, f.t, f.wall + 42ms));
      f.health->status[0].message = "INACTIVE";
      gate.put({}, {}, f.health, f.t, f.wall + 51ms);
      EXPECT_FALSE(gate.valid());
    } else {
      EXPECT_TRUE(gate.put({}, {}, f.health, f.t, f.wall + 51ms));
      EXPECT_EQ(gate.firstReceipt(), f.wall + 40ms);
    }
    gate.put(future.raw, {}, {}, f.t, f.wall + 52ms);
    EXPECT_EQ(gate.pending(), 0u);
  }
}

TEST(DPairGate, RejectsAsymmetricAndIndefiniteRawPoseAndTwist)
{
  for (bool pose : {false, true}) {
    for (bool symmetric : {false, true}) {
      PairFixture f;
      PairFixture::Gate gate;
      auto& c = pose ? f.raw->pose.covariance : f.raw->twist.covariance;
      for (int j = 0; j < 6; ++j) c[7*j] = 1.;
      // Every two-axis principal minor is positive, but the 3x3 block is indefinite.
      c[1] = c[2] = c[8] = -.75;
      if (symmetric) c[6] = c[12] = c[13] = -.75;
      gate.put(f.raw, {}, {}, f.t, f.wall);
      gate.put({}, f.d, {}, f.t, f.wall);
      EXPECT_FALSE(gate.put({}, {}, f.health, f.t, f.wall));
      EXPECT_FALSE(gate.valid());
    }
  }
}
TEST(Adapters, DualGapCannotBeHealedByFreshButUnreachableSamples)
{
  constexpr int64_t ms = 1000000;
  for (int gap : {49, 50, 51, 80, 1000}) {
    ImuInputManager::Config config;
    config.calibration_min_pairs = 2;
    config.vectornav_fallback = true;
    ImuInputManager manager(config);
    ImuSample u;
    u.force.z() = 9.81;
    for (int i = 0; i < 10; ++i) {
      u.stamp_ns = (1000 + i * 5) * ms;
      manager.ingestBosch(u);
      manager.confirmCommitted(u.stamp_ns);
      manager.ingestVectorNav(u);
    }
    const auto committed = manager.lastOutputStamp();
    u.stamp_ns += gap * ms;
    const auto primary = manager.ingestBosch(u);
    if (gap <= 50) {
      ASSERT_EQ(primary.samples.size(), 1u);
      continue;
    }
    EXPECT_TRUE(primary.samples.empty());
    for (int i = 0; i < 5; ++i) {
      EXPECT_TRUE(manager.ingestVectorNav(u).samples.empty());
      EXPECT_TRUE(manager.freshRecoverySample(u.stamp_ns, 50 * ms));
      EXPECT_TRUE(manager.bothUnavailable(u.stamp_ns));
      EXPECT_EQ(manager.lastOutputStamp(), committed);
      u.stamp_ns += 5 * ms;
      EXPECT_TRUE(manager.ingestBosch(u).samples.empty());
    }
  }
}

TEST(Adapters, MissingBackupWaitsOnlyWhileBoschCanStillBeBridged)
{
  constexpr int64_t ms = 1000000;
  ImuInputManager::Config config;
  config.vectornav_fallback = true;
  config.calibration_min_pairs = 1;
  for (bool backup : {false, true}) {
    ImuInputManager m(config);
    ImuSample u;
    u.force.z() = 9.81;
    u.stamp_ns = 1000 * ms;
    if (backup) m.ingestVectorNav(u);
    ASSERT_EQ(m.ingestBosch(u).samples.size(), 1u);
    m.confirmCommitted(u.stamp_ns);
    EXPECT_TRUE(m.bothUnavailable(5000 * ms));
    EXPECT_FALSE(m.bridgeLost()); // silence alone cannot advance Header time
    u.stamp_ns = 1080 * ms;
    EXPECT_TRUE(m.ingestBosch(u).samples.empty());
    EXPECT_FALSE(m.bridgeLost());
    if (backup) {
      u.stamp_ns = 1040 * ms;
      ASSERT_EQ(m.ingestVectorNav(u).samples.size(), 1u);
      m.confirmCommitted(u.stamp_ns);
      u.stamp_ns = 1085 * ms;
      EXPECT_EQ(m.ingestBosch(u).samples.size(), 1u);
      EXPECT_FALSE(m.bridgeLost());
    } else {
      u.stamp_ns = 1500 * ms;
      EXPECT_TRUE(m.ingestBosch(u).samples.empty());
      EXPECT_FALSE(m.bridgeLost());
      u.stamp_ns += ms;
      EXPECT_TRUE(m.ingestBosch(u).samples.empty());
      EXPECT_TRUE(m.bridgeLost());
      EXPECT_EQ(m.lastOutputStamp(), 1000 * ms);
    }
  }
}
