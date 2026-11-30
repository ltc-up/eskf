#include <gtest/gtest.h>
#include <cmath>

#include "eskf_localizer/periodic_fusion_candidate.hpp"

using namespace eskf_localizer;

namespace {
PeriodicFusionCandidate makeCandidate(int64_t start)
{
  Estimate initial;
  initial.x.stamp_ns = start;
  initial.P *= 0.1;
  ImuSample held;
  held.stamp_ns = start;
  ImuNoise noise;
  return PeriodicFusionCandidate(initial, held, noise,
                                 Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                                 Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity());
}

PeriodicFusionCandidate makeCandidate(int64_t start,
    PeriodicFusionCandidate::Config config, const Eigen::Vector3d& lever = Eigen::Vector3d::Zero())
{
  Estimate initial;
  initial.x.stamp_ns = start;
  initial.P *= 0.1;
  ImuSample held;
  held.stamp_ns = start;
  held.omega.z() = 0.5;
  ImuNoise noise;
  return PeriodicFusionCandidate(initial, held, noise, lever,
                                 Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                                 Eigen::Matrix3d::Identity(), config);
}

void advance(PeriodicFusionCandidate& candidate, int64_t stamp_ns)
{
  ImuSample imu;
  imu.stamp_ns = stamp_ns;
  imu.omega.z() = 0.5;
  imu.force.z() = 9.80665;
  ASSERT_TRUE(candidate.ingestImu(imu).accepted);
}
} // namespace

TEST(PeriodicCandidate, RequiresRealImuFrontierAndMonotonicTick)
{
  auto candidate = makeCandidate(1000000000);
  EXPECT_FALSE(candidate.tick(1010000000).advanced);
  EXPECT_FALSE(candidate.tick(1020000000).advanced);
  ImuSample imu;
  imu.stamp_ns = 1010000000;
  imu.force = Eigen::Vector3d(0, 0, 9.81);
  ASSERT_TRUE(candidate.ingestImu(imu).accepted);
  EXPECT_TRUE(candidate.tick(1010000000).advanced);
  EXPECT_FALSE(candidate.tick(1010000000).advanced);
  EXPECT_FALSE(candidate.tick(1020000000).advanced);
}

TEST(PeriodicCandidate, UsesEpochAlignedTicksAfterUnalignedInitialization)
{
  Estimate initial;
  initial.x.stamp_ns = 1005000000LL;
  ImuSample held;
  held.stamp_ns = initial.x.stamp_ns;
  ImuNoise noise;
  PeriodicFusionCandidate::Config config;
  config.tick_phase_ns = 0;
  PeriodicFusionCandidate candidate(initial, held, noise, Eigen::Vector3d::Zero(),
      Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity(),
      config);
  ImuSample imu;
  imu.stamp_ns = 1010000000LL;
  imu.force.z() = -noise.gravity_map_m_s2.z();
  ASSERT_TRUE(candidate.ingestImu(imu).accepted);
  EXPECT_FALSE(candidate.tick(1000000000LL).advanced);
  EXPECT_TRUE(candidate.tick(1010000000LL).advanced);
}

TEST(PeriodicCandidate, RawHeaderVelocityFusesOnceAndReportsFrozenHistoryRefusal)
{
  Estimate initial;
  initial.x.stamp_ns = 1000000000LL;
  initial.P *= 0.1;
  ImuSample held;
  held.stamp_ns = initial.x.stamp_ns;
  ImuNoise noise;
  PeriodicFusionCandidate::Config config;
  config.velocity_mode =
      PeriodicFusionCandidate::Config::VelocityMode::RawHeaderSingleUse;
  config.robust_mode = SensorEvent::RobustMode::None;
  PeriodicFusionCandidate candidate(initial, held, noise, Eigen::Vector3d::Zero(),
      Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity(),
      config);

  ImuSample imu;
  imu.stamp_ns = initial.x.stamp_ns + 10000000LL;
  imu.force.z() = -noise.gravity_map_m_s2.z();
  ASSERT_TRUE(candidate.ingestImu(imu).accepted);
  OpticalVelocityMeasurement timely;
  timely.stamp_ns = initial.x.stamp_ns + 5000000LL;
  timely.xy.setZero();
  timely.variance = 0.1;
  timely.status_good = true;
  timely.use_x = true;
  timely.use_y = true;
  const auto fused = candidate.ingestOpticalHeader(timely);
  ASSERT_TRUE(fused.accepted) << fused.reason;
  ASSERT_TRUE(fused.update.accepted) << fused.update.reason;
  EXPECT_EQ(fused.update.innovation.size(), 2);
  EXPECT_EQ(fused.update.raw_innovation.size(), 0);
  EXPECT_NEAR(fused.update.measurement_covariance(0, 0), timely.variance, 1e-12);

  ASSERT_TRUE(candidate.tick(imu.stamp_ns).advanced);
  WheelVelocityMeasurement wheel;
  wheel.stamp_ns = initial.x.stamp_ns + 15000000LL;
  wheel.speed_m_s = 0.;
  wheel.variance = 0.1;
  wheel.valid = true;
  const auto wheel_fused = candidate.ingestWheelHeader(wheel);
  ASSERT_TRUE(wheel_fused.accepted) << wheel_fused.reason;
  ASSERT_TRUE(wheel_fused.update.accepted) << wheel_fused.update.reason;
  EXPECT_NEAR(wheel_fused.update.measurement_covariance(0, 0), 0.35, 1e-12);

  OpticalVelocityMeasurement late = timely;
  late.stamp_ns = initial.x.stamp_ns + 8000000LL;
  const auto refused = candidate.ingestOpticalHeader(late);
  EXPECT_FALSE(refused.accepted);
  EXPECT_EQ(refused.reason, "VIRTUAL_HISTORY_REBUILD_REQUIRED");
  const auto duplicate = candidate.ingestOpticalHeader(late);
  EXPECT_FALSE(duplicate.accepted);
  EXPECT_EQ(duplicate.reason, "KISTLER_VX_STANDBY_OR_DUPLICATE");
}

TEST(PeriodicCandidate, KeepsPhysicalIdentityOnVirtualPose)
{
  auto candidate = makeCandidate(1000000000);
  LidarPoseMeasurement lidar;
  lidar.stamp_ns = 1000000001;
  ASSERT_TRUE(candidate.cacheLidar(lidar, {0.25, 0.25, 0.25, 0.001, 0.001, 0.001}));
  EXPECT_FALSE(candidate.cacheLidar(lidar, {0.25, 0.25, 0.25, 0.001, 0.001, 0.001}));
  ImuSample imu;
  imu.stamp_ns = 1010000000;
  imu.force = Eigen::Vector3d(0, 0, 9.81);
  ASSERT_TRUE(candidate.ingestImu(imu).accepted);
  const auto result = candidate.tick(1010000000);
  EXPECT_TRUE(result.advanced);
  EXPECT_EQ(result.newest_lidar_origin_ns, lidar.stamp_ns);
  EXPECT_LE(result.accepted_updates, result.virtual_submissions);
  EXPECT_EQ(result.output_stamp_ns, imu.stamp_ns);
}

TEST(PeriodicCandidate, BoundedRepeatedInformationContractsLessThanReferenceRepeat)
{
  constexpr int64_t start = 1000000000;
  PeriodicFusionCandidate::Config reference_config;
  reference_config.reuse_mode = PeriodicFusionCandidate::Config::ReuseMode::FarReferenceRepeated;
  reference_config.robust_mode = SensorEvent::RobustMode::None;
  auto reference = makeCandidate(start, reference_config);
  auto bounded_config = reference_config;
  bounded_config.reuse_mode = PeriodicFusionCandidate::Config::ReuseMode::BoundedInformation;
  auto bounded = makeCandidate(start, bounded_config);
  LidarPoseMeasurement lidar;
  lidar.stamp_ns = start + 1;
  lidar.p_base.x() = 1.0;
  const std::array<double, 6> variance{0.25, 0.25, 0.25, 0.001, 0.001, 0.001};
  ASSERT_TRUE(reference.cacheLidar(lidar, variance));
  ASSERT_TRUE(bounded.cacheLidar(lidar, variance));
  for (int n = 1; n <= 2; ++n) {
    const int64_t stamp = start + n * 10000000LL;
    advance(reference, stamp);
    advance(bounded, stamp);
    ASSERT_EQ(reference.tick(stamp).accepted_updates, 1U);
    ASSERT_EQ(bounded.tick(stamp).accepted_updates, 1U);
  }
  EXPECT_LT(reference.current().P(0, 0), bounded.current().P(0, 0));
  EXPECT_GT(reference.current().x.p.x(), bounded.current().x.p.x());
}

TEST(PeriodicCandidate, DirectionalPositionBoundUsesBodyAxes)
{
  Estimate initial;
  initial.x.stamp_ns = 1000000000;
  initial.x.R = so3Exp(Eigen::Vector3d(0., 0., M_PI / 2.));
  initial.P *= 0.1;
  ImuSample held;
  held.stamp_ns = initial.x.stamp_ns;
  ImuNoise noise;
  DelayedReplay replay(initial, held, noise, Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                       Eigen::Matrix3d::Identity());
  LidarPoseMeasurement pose;
  pose.stamp_ns = initial.x.stamp_ns + 10000000;
  pose.R_base = initial.x.R;
  // With 90-degree heading, map +x is body lateral, whose squared bound is 1.
  pose.p_base.x() = 1.5;
  SensorEvent event{pose.stamp_ns, 1, pose};
  event.robust_mode = SensorEvent::RobustMode::FarReference;
  event.robust_bound_diagonal = {5., 1., 4., 0.3, 0.3, 0.3};
  const auto result = replay.ingest(event);
  ASSERT_TRUE(result.update.accepted);
  EXPECT_GT(result.update.robust_distance, 1.);
  // The innovation includes the propagated 10 ms state and a floating point
  // SO(3) rotation, so the clipped component is equal to one only to normal
  // double-precision propagation tolerance.
  EXPECT_NEAR(result.update.innovation[0], 1.0, 2e-8);
}

TEST(PeriodicCandidate, RawNisRejectsAnOutlierBeforeRobustScaling)
{
  Estimate initial;
  initial.x.stamp_ns = 1000000000;
  initial.P *= 0.01;
  ImuSample held;
  held.stamp_ns = initial.x.stamp_ns;
  ImuNoise noise;
  DelayedReplay replay(initial, held, noise, Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                       Eigen::Matrix3d::Identity());
  LidarPoseMeasurement pose;
  pose.stamp_ns = initial.x.stamp_ns + 10000000;
  pose.p_base.x() = 4.0; // passes the existing 5 m physical gate
  SensorEvent event{pose.stamp_ns, 1, pose};
  event.robust_mode = SensorEvent::RobustMode::RawGateConservative;
  event.robust_bound_diagonal = {5., 1., 4., 0.3, 0.3, 0.3};
  const auto result = replay.ingest(event);
  ASSERT_TRUE(result.accepted); // the event advances time, but no update
  EXPECT_EQ(result.update.reason, "NIS_GATE");
  EXPECT_FALSE(result.update.accepted);
  EXPECT_GT(result.update.raw_nis, result.update.nis_limit);
  EXPECT_NEAR(replay.current().x.p.x(), 0., 1e-6);
}

TEST(PeriodicCandidate, NonzeroLeverUsesOutputAdapterReferenceAndBodyTwist)
{
  constexpr int64_t start = 1000000000;
  const Eigen::Vector3d lever(1.465, 0.172, 0.0403);
  auto candidate = makeCandidate(start, PeriodicFusionCandidate::Config{}, lever);
  advance(candidate, start + 10000000);
  const auto result = candidate.tick(start + 10000000);
  ASSERT_TRUE(result.advanced);
  const auto& x = result.posterior.x;
  EXPECT_LT((result.p_base_map - (x.p - x.R * lever)).norm(), 1e-12);
  EXPECT_LT((result.v_base_body -
      (x.R.transpose() * x.v - result.omega_body.cross(lever))).norm(), 1e-12);
  EXPECT_TRUE(result.pose_covariance_base.allFinite());
  EXPECT_TRUE(result.twist_covariance_base.allFinite());
}

TEST(PeriodicCandidate, LateInputCannotReplayFrozenVirtualObservation)
{
  constexpr int64_t start = 1000000000;
  auto candidate = makeCandidate(start);
  advance(candidate, start + 10000000);
  ASSERT_TRUE(candidate.tick(start + 10000000).advanced);
  ImuSample late;
  late.stamp_ns = start + 5000000;
  const auto result = candidate.ingestImu(late);
  EXPECT_FALSE(result.accepted);
  EXPECT_EQ(result.reason, "VIRTUAL_HISTORY_REBUILD_REQUIRED");
}

TEST(PeriodicCandidate, DefaultEventStillMatchesDirectProductionUpdate)
{
  Estimate initial;
  initial.x.stamp_ns = 1000000000;
  initial.P *= 0.1;
  ImuSample held;
  held.stamp_ns = initial.x.stamp_ns;
  held.force.z() = 9.80665;
  ImuNoise noise;
  DelayedReplay replay(initial, held, noise, Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                       Eigen::Matrix3d::Identity());
  LidarPoseMeasurement pose;
  pose.stamp_ns = initial.x.stamp_ns + 10000000;
  pose.p_base.x() = 0.5;
  const auto replay_result = replay.ingest({pose.stamp_ns, 1, pose});
  ASSERT_TRUE(replay_result.update.accepted);
  Estimate direct = initial;
  ASSERT_TRUE(propagate(direct, held, 0.01, noise));
  direct.x.stamp_ns = pose.stamp_ns;
  LidarPoseObservation model(Eigen::Vector3d::Zero());
  ASSERT_TRUE(model.physicalGate(direct.x, pose));
  ASSERT_TRUE(josephUpdate(direct, model.linearize(direct.x, pose)).accepted);
  EXPECT_LT((replay.current().x.p - direct.x.p).norm(), 1e-12);
  EXPECT_LT((replay.current().P - direct.P).norm(), 1e-12);
}

TEST(PeriodicCandidate, InvalidPoseClearsCacheAndRecoveryUsesFreshPhysicalPose)
{
  constexpr int64_t start = 1000000000;
  PeriodicFusionCandidate::Config config;
  config.reuse_mode = PeriodicFusionCandidate::Config::ReuseMode::SingleUse;
  config.robust_mode = SensorEvent::RobustMode::None;
  auto candidate = makeCandidate(start, config);
  LidarPoseMeasurement pose;
  pose.stamp_ns = start + 1;
  pose.p_base.x() = 0.5;
  const std::array<double, 6> variance{0.25, 0.25, 0.25, 0.001, 0.001, 0.001};
  ASSERT_TRUE(candidate.cacheLidar(pose, variance));
  advance(candidate, start + 10000000);
  ASSERT_EQ(candidate.tick(start + 10000000).accepted_updates, 1U);
  const double p_first = candidate.current().x.p.x();
  advance(candidate, start + 20000000);
  EXPECT_EQ(candidate.tick(start + 20000000).accepted_updates, 0U);
  pose.stamp_ns = start + 20000001;
  EXPECT_FALSE(candidate.cacheLidar(pose, {0., 0.25, 0.25, 0.001, 0.001, 0.001}));
  advance(candidate, start + 30000000);
  EXPECT_EQ(candidate.tick(start + 30000000).accepted_updates, 0U);
  EXPECT_FALSE(candidate.cacheLidar(pose, variance)); // invalid Header cannot be replayed as valid
  pose.stamp_ns = start + 30000001;
  pose.p_base.x() = 0.8;
  ASSERT_TRUE(candidate.cacheLidar(pose, variance));
  advance(candidate, start + 40000000);
  EXPECT_EQ(candidate.tick(start + 40000000).accepted_updates, 1U);
  EXPECT_GT(candidate.current().x.p.x(), p_first);
}

TEST(PeriodicCandidate, NewerWheelCannotBeReplacedByDelayedKistlerVx)
{
  constexpr int64_t start = 1000000000;
  auto candidate = makeCandidate(start);
  WheelVelocityMeasurement wheel;
  wheel.stamp_ns = start + 1000000;
  wheel.valid = true;
  wheel.speed_m_s = 1.;
  ASSERT_TRUE(candidate.cacheWheel(wheel));
  OpticalVelocityMeasurement optical;
  optical.stamp_ns = start + 500000;
  optical.status_good = true;
  optical.xy.x() = 1.;
  optical.use_y = false;
  EXPECT_FALSE(candidate.cacheOptical(optical));
  advance(candidate, start + 10000000);
  const auto tick = candidate.tick(start + 10000000);
  ASSERT_TRUE(tick.advanced);
  ASSERT_EQ(tick.accepted_updates, 1U);
  EXPECT_GT(tick.posterior.x.v.x(), 0.);
}

TEST(PeriodicCandidate, TurningCompensationAtNonzeroLeverPreservesNominalMotion)
{
  constexpr int64_t start = 1000000000;
  const Eigen::Vector3d lever(1.465, 0.172, 0.0403);
  PeriodicFusionCandidate::Config config;
  config.reuse_mode = PeriodicFusionCandidate::Config::ReuseMode::SingleUse;
  config.robust_mode = SensorEvent::RobustMode::None;
  auto baseline = makeCandidate(start, config, lever);
  auto candidate = makeCandidate(start, config, lever);
  LidarPoseMeasurement lidar;
  lidar.stamp_ns = start + 1;
  lidar.p_base = -lever;
  ASSERT_TRUE(candidate.cacheLidar(lidar, {0.25, 0.25, 0.25, 0.001, 0.001, 0.001}));
  advance(baseline, start + 10000000);
  advance(candidate, start + 10000000);
  const auto reference = baseline.tick(start + 10000000);
  const auto compensated = candidate.tick(start + 10000000);
  ASSERT_TRUE(reference.advanced);
  ASSERT_EQ(compensated.accepted_updates, 1U);
  EXPECT_LT((compensated.posterior.x.p - reference.posterior.x.p).norm(), 1e-7);
  EXPECT_LT((compensated.posterior.x.R - reference.posterior.x.R).norm(), 1e-7);
  EXPECT_LT(compensated.posterior.P(0, 0), reference.posterior.P(0, 0));
}

TEST(PeriodicCandidate, CurrentNdtVarianceChangesCurrentTickCovariance)
{
  constexpr int64_t start = 1000000000;
  PeriodicFusionCandidate::Config config;
  config.reuse_mode = PeriodicFusionCandidate::Config::ReuseMode::SingleUse;
  config.robust_mode = SensorEvent::RobustMode::None;
  auto low_r = makeCandidate(start, config);
  auto high_r = makeCandidate(start, config);
  LidarPoseMeasurement lidar;
  lidar.stamp_ns = start + 1;
  lidar.p_base.x() = 0.5;
  ASSERT_TRUE(low_r.cacheLidar(lidar, {0.25, 0.25, 0.25, 0.001, 0.001, 0.001}));
  ASSERT_TRUE(high_r.cacheLidar(lidar, {4., 4., 4., 0.01, 0.01, 0.01}));
  advance(low_r, start + 10000000);
  advance(high_r, start + 10000000);
  ASSERT_EQ(low_r.tick(start + 10000000).accepted_updates, 1U);
  ASSERT_EQ(high_r.tick(start + 10000000).accepted_updates, 1U);
  EXPECT_LT(low_r.current().P(0, 0), high_r.current().P(0, 0));
  EXPECT_GT(low_r.current().x.p.x(), high_r.current().x.p.x());
}

TEST(PeriodicCandidate, PhysicalHeaderSurvivesInvalidationAndResetsOnlyAtNewEpoch)
{
  constexpr int64_t start = 1000000000;
  auto candidate = makeCandidate(start);
  LidarPoseMeasurement lidar;
  lidar.stamp_ns = start + 1;
  lidar.p_base.x() = 0.5;
  const std::array<double, 6> variance{0.25, 0.25, 0.25, 0.001, 0.001, 0.001};
  ASSERT_TRUE(candidate.cacheLidar(lidar, variance));
  advance(candidate, start + 10000000);
  const auto first = candidate.tick(start + 10000000);
  ASSERT_EQ(first.accepted_updates, 1U);
  candidate.invalidateLidar();
  EXPECT_FALSE(candidate.cacheLidar(lidar, variance));
  advance(candidate, start + 20000000);
  EXPECT_EQ(candidate.tick(start + 20000000).accepted_updates, 0U);
  lidar.stamp_ns = start + 20000001;
  ASSERT_TRUE(candidate.cacheLidar(lidar, variance));
  advance(candidate, start + 30000000);
  EXPECT_EQ(candidate.tick(start + 30000000).accepted_updates, 1U);
  Estimate initial;
  initial.x.stamp_ns = start;
  initial.P *= 0.1;
  ImuSample held;
  held.stamp_ns = start;
  candidate.reset(initial, held);
  lidar.stamp_ns = start + 1;
  EXPECT_TRUE(candidate.cacheLidar(lidar, variance));
  EXPECT_EQ(candidate.tick(start + 10000000).epoch, 0U); // no real IMU frontier yet
}

TEST(PeriodicCandidate, RawNisUsesPhysicalGateRNotRepeatedUpdateR)
{
  constexpr int64_t start = 1000000000;
  auto bounded = makeCandidate(start);
  PeriodicFusionCandidate::Config config;
  config.reuse_mode = PeriodicFusionCandidate::Config::ReuseMode::FarReferenceRepeated;
  auto reference = makeCandidate(start, config);
  LidarPoseMeasurement lidar;
  lidar.stamp_ns = start + 1;
  lidar.p_base.x() = 0.5;
  const std::array<double, 6> variance{0.25, 0.25, 0.25, 0.001, 0.001, 0.001};
  ASSERT_TRUE(bounded.cacheLidar(lidar, variance));
  ASSERT_TRUE(reference.cacheLidar(lidar, variance));
  advance(bounded, start + 10000000);
  advance(reference, start + 10000000);
  const auto b = bounded.tick(start + 10000000);
  const auto r = reference.tick(start + 10000000);
  ASSERT_EQ(b.accepted_updates, 1U);
  ASSERT_EQ(r.accepted_updates, 1U);
  ASSERT_EQ(b.updates.size(), 1U);
  ASSERT_EQ(r.updates.size(), 1U);
  EXPECT_NEAR(b.updates[0].update.raw_nis, r.updates[0].update.raw_nis, 1e-10);
  EXPECT_GT(b.updates[0].update.measurement_covariance(0, 0),
            b.updates[0].update.gate_measurement_covariance(0, 0));
  EXPECT_NEAR(b.updates[0].update.gate_measurement_covariance(0, 0),
              r.updates[0].update.gate_measurement_covariance(0, 0), 1e-10);
  EXPECT_GT(b.posterior.P(0, 0), r.posterior.P(0, 0));
}

TEST(PeriodicCandidate, SplitKistlerAxesHaveSeparatePhysicalIdentities)
{
  constexpr int64_t start = 1000000000;
  auto candidate = makeCandidate(start);
  OpticalVelocityMeasurement x;
  x.stamp_ns = start + 1;
  x.status_good = true;
  x.xy.x() = 1.;
  x.use_y = false;
  OpticalVelocityMeasurement y = x;
  y.xy.y() = 0.2;
  y.use_x = false;
  y.use_y = true;
  ASSERT_TRUE(candidate.cacheOptical(x));
  ASSERT_TRUE(candidate.cacheOptical(y));
  advance(candidate, start + 10000000);
  EXPECT_EQ(candidate.tick(start + 10000000).accepted_updates, 2U);
  candidate.invalidateOptical();
  EXPECT_FALSE(candidate.cacheOptical(x));
  EXPECT_FALSE(candidate.cacheOptical(y));
  WheelVelocityMeasurement wheel;
  wheel.valid = true;
  wheel.speed_m_s = 1.;
  wheel.stamp_ns = start + 10000001;
  EXPECT_TRUE(candidate.cacheWheel(wheel));
  y.stamp_ns = wheel.stamp_ns;
  EXPECT_TRUE(candidate.cacheOptical(y));
  x.stamp_ns = wheel.stamp_ns;
  EXPECT_FALSE(candidate.cacheOptical(x));
}

TEST(PeriodicCandidate, LidarAndVelocityCanUseIndependentReusePolicies)
{
  constexpr int64_t start = 1000000000;
  PeriodicFusionCandidate::Config config;
  config.reuse_mode = PeriodicFusionCandidate::Config::ReuseMode::FarReferenceRepeated;
  config.velocity_reuse_mode = PeriodicFusionCandidate::Config::ReuseMode::SingleUse;
  config.robust_mode = SensorEvent::RobustMode::None;
  auto candidate = makeCandidate(start, config);
  LidarPoseMeasurement lidar;
  lidar.stamp_ns = start + 1;
  lidar.p_base.x() = 0.5;
  ASSERT_TRUE(candidate.cacheLidar(lidar, {0.25, 0.25, 0.25, 0.001, 0.001, 0.001}));
  WheelVelocityMeasurement wheel;
  wheel.stamp_ns = start + 1;
  wheel.valid = true;
  wheel.speed_m_s = 1.;
  ASSERT_TRUE(candidate.cacheWheel(wheel));
  advance(candidate, start + 10000000);
  ASSERT_EQ(candidate.tick(start + 10000000).accepted_updates, 2U);
  advance(candidate, start + 20000000);
  EXPECT_EQ(candidate.tick(start + 20000000).accepted_updates, 1U);
}

TEST(PeriodicCandidate, BoundedSharesKeepPhysicalInformationBudget)
{
  constexpr int64_t start = 1000000000;
  PeriodicFusionCandidate::Config config;
  config.robust_mode = SensorEvent::RobustMode::RawGateConservative;
  auto candidate = makeCandidate(start, config);
  config.reuse_mode = PeriodicFusionCandidate::Config::ReuseMode::FarReferenceRepeated;
  auto reference = makeCandidate(start, config);
  LidarPoseMeasurement lidar;
  lidar.stamp_ns = start + 1;
  lidar.p_base.x() = 0.2;
  ASSERT_TRUE(candidate.cacheLidar(lidar, {0.25, 0.25, 0.25, 0.001, 0.001, 0.001}));
  ASSERT_TRUE(reference.cacheLidar(lidar, {0.25, 0.25, 0.25, 0.001, 0.001, 0.001}));
  for (int share = 1; share <= 3; ++share) {
    const int64_t stamp = start + share * 10000000LL;
    advance(candidate, stamp);
    advance(reference, stamp);
    const auto result = candidate.tick(stamp);
    const auto repeated = reference.tick(stamp);
    ASSERT_EQ(result.accepted_updates, 1U);
    ASSERT_EQ(repeated.accepted_updates, 1U);
    ASSERT_EQ(result.updates.size(), 1U);
    const auto& update = result.updates[0].update;
    const double ratio = update.measurement_covariance(0, 0) /
                         repeated.updates[0].update.measurement_covariance(0, 0);
    EXPECT_NEAR(ratio, share * (share + 1), 1e-10);
    EXPECT_NEAR(update.gate_measurement_covariance(0, 0), 0.25, 1e-10);
    EXPECT_EQ(result.physical_usage[0].accepted_shares, static_cast<uint32_t>(share));
    EXPECT_NEAR(result.physical_usage[0].nominal_precision_used,
                static_cast<double>(share) / (share + 1), 1e-10);
    EXPECT_TRUE(result.posterior.P.allFinite());
  }
  candidate.invalidateLidar();
  EXPECT_FALSE(candidate.cacheLidar(lidar, {0.25, 0.25, 0.25, 0.001, 0.001, 0.001}));
}

TEST(PeriodicCandidate, WheelIdentitySurvivesCacheLossAndSourceRecovery)
{
  constexpr int64_t start = 1000000000;
  auto candidate = makeCandidate(start);
  WheelVelocityMeasurement wheel;
  wheel.stamp_ns = start + 1;
  wheel.valid = true;
  wheel.speed_m_s = 1.;
  ASSERT_TRUE(candidate.cacheWheel(wheel));
  advance(candidate, start + 10000000);
  ASSERT_EQ(candidate.tick(start + 10000000).accepted_updates, 1U);
  candidate.invalidateWheel();
  EXPECT_FALSE(candidate.cacheWheel(wheel));
  wheel.stamp_ns = start + 10000001;
  wheel.valid = false;
  EXPECT_FALSE(candidate.cacheWheel(wheel));
  wheel.valid = true;
  EXPECT_FALSE(candidate.cacheWheel(wheel));
  wheel.stamp_ns = start + 20000001;
  EXPECT_TRUE(candidate.cacheWheel(wheel));
  advance(candidate, start + 20000000);
  EXPECT_EQ(candidate.tick(start + 20000000).accepted_updates, 0U);
  advance(candidate, start + 30000000);
  EXPECT_EQ(candidate.tick(start + 30000000).accepted_updates, 1U);
}

TEST(PeriodicCandidate, RejectedPhysicalPoseIsNotRetriedOnLaterTicks)
{
  constexpr int64_t start = 1000000000;
  auto candidate = makeCandidate(start);
  LidarPoseMeasurement lidar;
  lidar.stamp_ns = start + 1;
  lidar.p_base.x() = 4.5; // passes 5 m physical gate, fails raw NIS
  const std::array<double, 6> variance{0.25, 0.25, 0.25, 0.001, 0.001, 0.001};
  ASSERT_TRUE(candidate.cacheLidar(lidar, variance));
  advance(candidate, start + 10000000);
  const auto first = candidate.tick(start + 10000000);
  ASSERT_EQ(first.updates.size(), 1U);
  EXPECT_FALSE(first.updates[0].update.accepted);
  EXPECT_EQ(first.updates[0].update.reason, "NIS_GATE");
  EXPECT_EQ(first.physical_usage[0].accepted_shares, 0U);
  advance(candidate, start + 20000000);
  const auto second = candidate.tick(start + 20000000);
  EXPECT_TRUE(second.updates.empty());
  EXPECT_FALSE(candidate.cacheLidar(lidar, variance));
}
