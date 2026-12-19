#include "eskf_localizer/ros/eskf_node.hpp"
#include "eskf_localizer/adapters/message_utils.hpp"

#include <gtest/gtest.h>
#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sys/resource.h>
#include <sys/stat.h>

#include "eskf_localizer/ros/trace_file.hpp"

#include <limits>
#include <string>

#include "eskf_localizer/adapters/gnss_adapter.hpp"
#include "eskf_localizer/adapters/imu_adapter.hpp"
#include "eskf_localizer/manager/imu_input_manager.hpp"
#include "eskf_localizer/adapters/lidar_pose_adapter.hpp"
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

  geometry_msgs::msg::TwistWithCovarianceStamped legacy;
  legacy.header.stamp.sec = 3;
  legacy.header.frame_id = "base_link";
  legacy.twist.twist.linear.x = 4.25;
  legacy.twist.covariance[0] = 0.01;
  const auto direct = velocity.legacyTwist(legacy);
  EXPECT_TRUE(direct.valid);
  EXPECT_DOUBLE_EQ(direct.speed_m_s, 4.25);
  EXPECT_DOUBLE_EQ(direct.variance, 0.01);
  EXPECT_EQ(direct.stamp_ns, 3000000000LL);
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

namespace {

class TraceFileTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char pattern[] = "/tmp/eskf-trace-XXXXXX";
    ASSERT_NE(::mkdtemp(pattern), nullptr);
    dir = pattern;
  }

  void TearDown() override
  {
    if (!dir.empty()) {
      std::filesystem::remove_all(dir);
    }
  }

  std::filesystem::path dir;
};

TEST_F(TraceFileTest, RejectsAliasesAndPreservesContents)
{
  const auto path = dir / "events";
  TraceFile first;
  first.open(path.string());
  first << "original\n";
  first.checkHeader();
  struct stat info{};
  ASSERT_EQ(::stat(path.c_str(), &info), 0);
  EXPECT_EQ(info.st_mode & 0077, 0u);
  std::filesystem::create_symlink(path, dir / "soft");
  std::filesystem::create_hard_link(path, dir / "hard");
  std::filesystem::create_symlink(dir / "absent", dir / "dangling");
  for (const auto& alias : {path,
                            dir / "." / "events",
                            dir / "hard",
                            dir / "soft",
                            dir / "dangling",
                            dir / "missing" / "events",
                            dir}) {
    TraceFile second;
    EXPECT_THROW(second.open(alias.string()), std::system_error);
  }
  EXPECT_FALSE(std::filesystem::exists(dir / "absent"));
  EXPECT_TRUE(first.close());
  std::ifstream input(path);
  std::string line;
  std::getline(input, line);
  EXPECT_EQ(line, "original");
}

TEST_F(TraceFileTest, RejectsUnwritableDirectory)
{
  if (::geteuid() == 0) {
    GTEST_SKIP() << "root bypasses directory permissions";
  }
  ASSERT_EQ(::chmod(dir.c_str(), 0500), 0);
  TraceFile file;
  EXPECT_THROW(file.open((dir / "events").string()), std::system_error);
  EXPECT_EQ(::chmod(dir.c_str(), 0700), 0);
}

TEST_F(TraceFileTest, ReportsBufferedWriteFailure)
{
  // Restrict the child only. A short write followed by EFBIG models a full disk.
  ASSERT_EXIT(
      {
        std::signal(SIGXFSZ, SIG_IGN);
        struct rlimit limit{};
        limit.rlim_cur = limit.rlim_max = 4096;
        if (::setrlimit(RLIMIT_FSIZE, &limit) != 0) {
          std::_Exit(2);
        }
        TraceFile file;
        file.open((dir / "events").string());
        file << std::string(8192, 'x');
        std::_Exit(file.close() ? 1 : 0);
      },
      ::testing::ExitedWithCode(0),
      "Trace write failed");
}

} // namespace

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
  void exercise(EskfNode& node)
  {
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
        {rclcpp::Parameter("use_legacy_wheel_twist", true), rclcpp::Parameter("use_gnss", 3)});
    EXPECT_FALSE(result.successful);
    EXPECT_FALSE(node.use_legacy_wheel_twist_.load());
    EXPECT_EQ(node.estimator_->modes().use_gnss, 0);
  }
};

TEST_F(InputQueueTest, ReservedCapacityEpochIsolationAndAtomicModeFailure)
{
  rclcpp::init(0, nullptr);
  {
    EskfNode node;
    exercise(node);
  }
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
      {"output_candidate", "/test_candidate"},
  };
  for (const auto& [key, topic] : topics) {
    node->declare_parameter(std::string("topics.") + key, std::string(topic));
  }
  for (const std::string suffix : {"b0", "b10", "c20_0", "c20_10", "c50_0", "c50_10",
                                   "c100_0", "c100_10", "c200_0", "c200_10", "d_joint_0"}) {
    node->declare_parameter("topics.output_candidate_" + suffix, "/test_candidate_" + suffix);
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
  EXPECT_EQ(twist->twist, odom->twist.twist);
  EXPECT_EQ(twist_cov->twist, odom->twist);
  EXPECT_DOUBLE_EQ(cov->pose.pose.position.x, 3.);
  EXPECT_DOUBLE_EQ(cov->pose.covariance[7], 5.);  // 1 m² + lever² × 1 rad².
}

} // namespace eskf_localizer
