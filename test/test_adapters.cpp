#include <gtest/gtest.h>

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
  adapter.setStatus(1990000000LL, 1);  // delayed fault cannot supersede newer status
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

TEST(Adapters, LidarSentinelSubstitutionPolicy)
{
  geometry_msgs::msg::PoseWithCovarianceStamped m;
  m.header.frame_id = "map";
  m.header.stamp.sec = 2;
  m.pose.pose.orientation.w = 1.;
  for (int i = 0; i < 6; ++i) m.pose.covariance[i * 7] = .25;
  LidarPoseMeasurement z;
  std::string reason;

  LidarPoseAdapter reject;  // default policy rejects the sentinel
  m.pose.covariance[0] = 100.;
  EXPECT_FALSE(reject.convert(m, z, reason));

  LidarPoseAdapter substitute(LidarPoseAdapter::SentinelPolicy::SubstituteCalibratedR);
  ASSERT_TRUE(substitute.convert(m, z, reason));
  EXPECT_EQ(reason, "VALID_SENTINEL_SUBSTITUTED");
  EXPECT_TRUE(z.covariance_sentinel);
  EXPECT_DOUBLE_EQ(z.p_base.squaredNorm(), 0.);

  // Angle-block sentinel is substituted the same way.
  m.pose.covariance[0] = .25;
  m.pose.covariance[3 * 7] = 50.;
  ASSERT_TRUE(substitute.convert(m, z, reason));
  EXPECT_TRUE(z.covariance_sentinel);

  // Non-finite and non-positive diagonals are still rejected.
  m.pose.covariance[3 * 7] = 0.;
  EXPECT_FALSE(substitute.convert(m, z, reason));
  m.pose.covariance[3 * 7] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(substitute.convert(m, z, reason));

  // The Reject policy never flags a substitution on valid covariance.
  m.pose.covariance[3 * 7] = .25;
  ASSERT_TRUE(reject.convert(m, z, reason));
  EXPECT_FALSE(z.covariance_sentinel);
  EXPECT_EQ(reason, "VALID");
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

TEST(Adapters, AtomicLidarPreservesHeaderAndExplicitMissingQuality)
{
  LidarPoseAdapter adapter;
  eskf_localizer::msg::LidarMatch m;
  m.pose.header.frame_id="map"; m.pose.header.stamp.sec=7;
  m.pose.header.stamp.nanosec=123; m.pose.pose.pose.orientation.w=1.;
  for (int i=0;i<6;++i) m.pose.pose.covariance[i*7]=.25;
  m.pose.pose.covariance[1]=.02;
  m.backend="cuda_ndt"; m.observation_id=42; m.matcher_valid=true;
  m.converged=true; m.fitness=0.; // flag false: this zero is NOT a good score
  LidarPoseMeasurement z; std::string reason;
  ASSERT_TRUE(adapter.convert(m,z,reason));
  EXPECT_EQ(z.stamp_ns,7000000123LL); EXPECT_EQ(z.observation_id,42u);
  EXPECT_FALSE(z.fitness.has_value()); EXPECT_TRUE(z.matcher_valid.value());
  ASSERT_TRUE(z.input_covariance.has_value()); EXPECT_DOUBLE_EQ((*z.input_covariance)(0,1),.02);
  m.backend="gicp_mse"; m.fitness_available=true; m.fitness=2.;
  ASSERT_TRUE(adapter.convert(m,z,reason)); EXPECT_EQ(z.backend,"gicp_mse"); EXPECT_DOUBLE_EQ(*z.fitness,2.);
  m.fitness_available=false; ASSERT_TRUE(adapter.convert(m,z,reason)); EXPECT_FALSE(z.fitness.has_value());
}

TEST(Adapters, AtomicInvalidMatchReachesModernLifecycleButLegacyStillRejects)
{
  LidarPoseAdapter adapter; eskf_localizer::msg::LidarMatch m;
  m.pose.header.frame_id="map"; m.pose.header.stamp.sec=1;
  m.pose.pose.pose.orientation.w=1.; m.matcher_valid=false;
  for(int i=0;i<6;++i) m.pose.pose.covariance[i*7]=i<3 ? 100. : 50.;
  LidarPoseMeasurement z; std::string reason;
  EXPECT_FALSE(adapter.convert(m,z,reason));
  ASSERT_TRUE(adapter.convert(m,z,reason,true));
  ASSERT_TRUE(z.matcher_valid.has_value()); EXPECT_FALSE(*z.matcher_valid);
}
