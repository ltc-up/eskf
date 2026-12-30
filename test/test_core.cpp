#include <limits>

#include <gtest/gtest.h>

#include "eskf_localizer/kalman_filter/eskf_state.hpp"
#include "eskf_localizer/estimation/delayed_replay.hpp"
#include "eskf_localizer/manager/initialization_manager.hpp"
#include "eskf_localizer/manager/state_machine.hpp"
#include "eskf_localizer/manager/velocity_input_manager.hpp"
#include "eskf_localizer/manager/sensor_mode_manager.hpp"
#include "eskf_localizer/estimation/state_estimator.hpp"

using namespace eskf_localizer;

TEST(OpticalVelocity, IndependentAxisVariancePreservesAxisOnYOnlyEvent)
{
  OpticalVelocityObservation model(Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity());
  EskfState x;
  OpticalVelocityMeasurement z;
  z.status_good = true;
  z.variance = .26;
  z.variance_x = .13;
  z.variance_y = .52;
  auto both = model.linearize(x, Eigen::Vector3d::Zero(), z);
  ASSERT_EQ(both.R.rows(), 2);
  EXPECT_DOUBLE_EQ(both.R(0, 0), .13);
  EXPECT_DOUBLE_EQ(both.R(1, 1), .52);
  z.use_x = false;
  auto lateral = model.linearize(x, Eigen::Vector3d::Zero(), z);
  ASSERT_EQ(lateral.R.rows(), 1);
  EXPECT_DOUBLE_EQ(lateral.R(0, 0), .52);
}

TEST(OpticalVelocity, FullRightErrorJacobianMatchesFiniteDifference)
{
  const Eigen::Vector3d lever(1.692, 0.172, 0.144);
  const Eigen::Matrix3d R_imu_kistler = so3Exp(Eigen::Vector3d(0.03, -0.02, 0.04));
  OpticalVelocityObservation model(lever, R_imu_kistler);
  const Eigen::Matrix<double, 2, 3> A = R_imu_kistler.transpose().topRows<2>();

  struct Case
  {
    Eigen::Vector3d v, bg, omega;
    Eigen::Matrix3d R;
  };

  const std::vector<Case> cases{
      {Eigen::Vector3d::Zero(),
       Eigen::Vector3d::Zero(),
       Eigen::Vector3d::Zero(),
       Eigen::Matrix3d::Identity()},
      {Eigen::Vector3d(48., 0.2, 0.),
       Eigen::Vector3d(0.001, -0.002, 0.0007),
       Eigen::Vector3d(0.02, -0.01, 0.03),
       so3Exp(Eigen::Vector3d(0.01, -0.03, 0.4))},
      {Eigen::Vector3d(32., 3.5, -0.3),
       Eigen::Vector3d(-0.002, 0.001, -0.001),
       Eigen::Vector3d(-0.04, 0.02, -0.6),
       so3Exp(Eigen::Vector3d(-0.08, 0.12, -0.7))},
      {Eigen::Vector3d(21., -2.1, 0.1),
       Eigen::Vector3d(0.003, -0.001, 0.002),
       Eigen::Vector3d(0.03, -0.02, 0.8),
       so3Exp(Eigen::Vector3d(0.22, 0.17, 1.2))},
  };
  double maximum_error = 0.0;
  for (const auto& c : cases) {
    EskfState x;
    x.v = c.v;
    x.R = c.R;
    x.bg = c.bg;
    OpticalVelocityMeasurement z;
    z.status_good = true;
    z.variance = 0.26;
    z.xy = Eigen::Vector2d(45., -1.5);
    for (const auto& axes :
         {std::pair{true, false}, std::pair{false, true}, std::pair{true, true}}) {
      z.use_x = axes.first;
      z.use_y = axes.second;
      const auto analytic = model.linearize(x, c.omega, z);
      ASSERT_EQ(analytic.H.rows(), static_cast<int>(axes.first) + static_cast<int>(axes.second));
      for (int column = 0; column < 15; ++column) {
        const std::array<double, 3> epsilons = column < 3 ? std::array<double, 3>{1e-3, 1e-4, 1e-5}
                                                          : std::array<double, 3>{1e-4, 1e-5, 1e-6};
        for (const double epsilon : epsilons) {
          Vector15 delta = Vector15::Zero();
          delta[column] = epsilon;
          EskfState plus = x, minus = x;
          inject(plus, delta);
          inject(minus, -delta);
          const Eigen::Vector2d h_plus =
              A * (plus.R.transpose() * plus.v + (c.omega - plus.bg).cross(lever));
          const Eigen::Vector2d h_minus =
              A * (minus.R.transpose() * minus.v + (c.omega - minus.bg).cross(lever));
          int row = 0;
          for (int axis = 0; axis < 2; ++axis) {
            if ((axis == 0 && !axes.first) || (axis == 1 && !axes.second)) {
              continue;
            }
            const double numerical = (h_plus[axis] - h_minus[axis]) / (2.0 * epsilon);
            maximum_error = std::max(maximum_error, std::abs(numerical - analytic.H(row, column)));
            ++row;
          }
        }
      }
    }
  }
  RecordProperty("maximum_absolute_error", maximum_error);
  EXPECT_LT(maximum_error, 1e-6) << "maximum finite-difference error=" << maximum_error;
}

TEST(Core, FrozenPythonPropagation)
{
  Estimate e;
  e.P = Matrix15::Identity() * 0.1;
  e.x.stamp_ns = 1000000000LL;
  e.x.p = Eigen::Vector3d(1, 2, 3);
  e.x.v = Eigen::Vector3d(4, -1, .5);
  e.x.bg = Eigen::Vector3d(.01, -.02, .03);
  e.x.ba = Eigen::Vector3d(.1, .2, -.1);
  ImuSample s;
  s.omega = Eigen::Vector3d(.2, -.1, .05);
  s.force = Eigen::Vector3d(.3, .4, 9.9);
  ASSERT_TRUE(propagate(e, s, .01, ImuNoise{}));
  EXPECT_NEAR(e.x.p.x(), 1.04000979902104, 1e-11);
  EXPECT_NEAR(e.x.v.y(), -.99809480327555, 1e-11);
  EXPECT_NEAR(e.P(3, 3), .1011104415524, 1e-11);
  EXPECT_NEAR(e.P(6, 6), .10001024999942, 1e-11);
  EXPECT_TRUE(validCovariance(e.P));
}

TEST(Initialization, ExplicitPoseReplacementStartsFreshNominalState)
{
  InitializationManager manager;
  ImuSample imu;
  imu.stamp_ns = 3000000000LL;
  imu.force = Eigen::Vector3d(0.0, 0.0, 9.80665);
  manager.setImu(imu);
  manager.setPose(Eigen::Vector3d(1.0, 2.0, 3.0), Eigen::Matrix3d::Identity(), 2900000000LL);
  ASSERT_TRUE(manager.ready());
  const Estimate first =
      manager.initial(Eigen::Vector3d(0.5, 0.0, 0.0), imu.stamp_ns, Eigen::Vector3d::Zero());
  EXPECT_NEAR(first.x.p.x(), 1.5, 1e-12);
  EXPECT_EQ(first.x.stamp_ns, imu.stamp_ns);

  Eigen::Matrix3d rotated = so3Exp(Eigen::Vector3d(0.0, 0.0, 0.4));
  manager.setPose(Eigen::Vector3d(8.0, -3.0, 1.0), rotated, 3100000000LL);
  const Estimate relocated =
      manager.initial(Eigen::Vector3d(0.5, 0.0, 0.0), 3100000000LL, Eigen::Vector3d::Zero());
  EXPECT_NEAR(relocated.x.p.x(), 8.0 + (rotated * Eigen::Vector3d(0.5, 0.0, 0.0)).x(), 1e-12);
  EXPECT_NEAR((relocated.x.R - rotated).norm(), 0.0, 1e-12);
  EXPECT_EQ(relocated.x.stamp_ns, 3100000000LL);
  EXPECT_TRUE(validCovariance(relocated.P));
  EXPECT_TRUE(relocated.x.bg.isZero(0.0));
  EXPECT_TRUE(relocated.x.ba.isZero(0.0));
}

TEST(Initialization, ZeroHeaderPoseStartsAtCurrentImuTime)
{
  InitializationManager manager;
  ImuSample imu;
  imu.stamp_ns = 3000000000LL;
  manager.setImu(imu);
  manager.setPose(Eigen::Vector3d(4.0, 5.0, 0.0), Eigen::Matrix3d::Identity(), 0);
  const auto timing = manager.resolveTiming({});
  ASSERT_TRUE(timing.decided);
  EXPECT_TRUE(timing.current);
  EXPECT_FALSE(timing.reject);
  EXPECT_EQ(timing.state_stamp_ns, imu.stamp_ns);
  const Estimate e = manager.initial(
      Eigen::Vector3d(1.0, 0.0, 0.0), timing.state_stamp_ns, Eigen::Vector3d::Zero());
  EXPECT_EQ(e.x.stamp_ns, imu.stamp_ns);
  EXPECT_NEAR(e.x.p.x(), 5.0, 1e-12);
}

TEST(Initialization, KistlerSeedPreferredOverNearerWheelSample)
{
  StateEstimator estimator(ImuInputManager::Config{},
                           ImuNoise{},
                           Eigen::Vector3d::Zero(),
                           Eigen::Vector3d::Zero(),
                           Eigen::Vector3d::Zero(),
                           Eigen::Matrix3d::Identity());
  ImuSample imu;
  imu.stamp_ns = 2000000000LL;
  imu.force = Eigen::Vector3d(0.0, 0.0, 9.80665);
  estimator.processSelectedImu(imu);

  OpticalVelocityMeasurement kistler;
  kistler.stamp_ns = 1950000000LL;
  kistler.xy = Eigen::Vector2d(15.0, 0.0);
  kistler.status_good = true;
  estimator.processOptical(kistler);

  WheelVelocityMeasurement wheel;
  wheel.stamp_ns = 1999000000LL; // Closer to the IMU time than the Kistler sample.
  wheel.speed_m_s = 13.0;
  wheel.valid = true;
  estimator.processWheel(wheel);

  ASSERT_TRUE(estimator.acceptInitialPose(Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity(), 0));
  ASSERT_TRUE(estimator.initializeIfReady());
  const auto report = estimator.initializationReport();
  EXPECT_EQ(report.seed_source, "kistler");
  EXPECT_NEAR(report.seed_vx, 15.0, 1e-9);
}

namespace {
void initStationaryEstimator(StateEstimator& estimator)
{
  ImuSample imu;
  imu.stamp_ns = 2000000000LL;
  imu.force = Eigen::Vector3d(0.0, 0.0, 9.80665);
  estimator.processSelectedImu(imu);
  OpticalVelocityMeasurement seed;
  seed.stamp_ns = 1950000000LL;
  seed.xy = Eigen::Vector2d::Zero();
  seed.status_good = true;
  estimator.processOptical(seed);
  EXPECT_TRUE(estimator.acceptInitialPose(Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity(), 0));
  EXPECT_TRUE(estimator.initializeIfReady());
}

LidarPoseMeasurement poseAt(int64_t stamp_ns, double x)
{
  LidarPoseMeasurement z;
  z.stamp_ns = stamp_ns;
  z.p_base = Eigen::Vector3d(x, 0.0, 0.0);
  z.R_base = Eigen::Matrix3d::Identity();
  return z;
}
} // namespace

TEST(Replay, RevisionRepairsLidarHealthAndFusionCache)
{
  StateEstimator estimator(ImuInputManager::Config{},
                           ImuNoise{},
                           Eigen::Vector3d::Zero(),
                           Eigen::Vector3d::Zero(),
                           Eigen::Vector3d::Zero(),
                           Eigen::Matrix3d::Identity());
  initStationaryEstimator(estimator);
  constexpr int64_t kEarlier = 2010000000LL;
  constexpr int64_t kLater = 2020000000LL;
  const auto later = poseAt(kLater, -1.0);
  const auto first = estimator.submit({kLater, 100, later}, "LIDAR");
  ASSERT_TRUE(first.accepted);
  ASSERT_EQ(first.completed.size(), 1u);
  ASSERT_TRUE(first.completed[0].fused);
  EXPECT_EQ(estimator.fusion().lidar_stamp_ns, kLater);
  const auto before =
      estimator.status(kLater, std::chrono::steady_clock::now(), false, 0, false, 0.0, 0.0);
  ASSERT_EQ(before.sources.at("LIDAR").events.accepted, 1u);
  ASSERT_EQ(before.sources.at("LIDAR").events.rejected, 0u);

  // A late earlier pose moves the filter so the already-reported later pose
  // now fails the physical gate; health and the fusion cache must follow.
  const auto earlier = poseAt(kEarlier, 4.9);
  const auto inserted = estimator.submit({kEarlier, 101, earlier}, "LIDAR");
  ASSERT_TRUE(inserted.accepted);
  ASSERT_EQ(inserted.completed.size(), 1u);
  ASSERT_TRUE(inserted.completed[0].fused);
  EXPECT_EQ(estimator.fusion().lidar_stamp_ns, kEarlier);
  EXPECT_NEAR(estimator.fusion().lidar_covariance.x(), 0.25, 1e-12);
  const auto after =
      estimator.status(kLater, std::chrono::steady_clock::now(), false, 0, false, 0.0, 0.0);
  EXPECT_EQ(after.sources.at("LIDAR").events.accepted, 1u);
  EXPECT_EQ(after.sources.at("LIDAR").events.rejected, 1u);
  EXPECT_EQ(after.sources.at("LIDAR").events.last_good_ns, kEarlier);
}

TEST(Replay, RevisionRestoresEarlierRejectedLidarObservation)
{
  StateEstimator estimator(ImuInputManager::Config{},
                           ImuNoise{},
                           Eigen::Vector3d::Zero(),
                           Eigen::Vector3d::Zero(),
                           Eigen::Vector3d::Zero(),
                           Eigen::Matrix3d::Identity());
  initStationaryEstimator(estimator);
  constexpr int64_t kEarlier = 2010000000LL;
  constexpr int64_t kLater = 2020000000LL;
  const auto later = poseAt(kLater, 5.9);
  const auto first = estimator.submit({kLater, 200, later}, "LIDAR");
  ASSERT_TRUE(first.accepted);
  ASSERT_EQ(first.completed.size(), 1u);
  ASSERT_FALSE(first.completed[0].fused);
  EXPECT_EQ(estimator.fusion().lidar_stamp_ns, 0);

  // The inserted pose shifts the filter enough for the later pose to pass both
  // gates; the retroactive acceptance must appear in cache and health counts.
  const auto earlier = poseAt(kEarlier, 4.9);
  const auto inserted = estimator.submit({kEarlier, 201, earlier}, "LIDAR");
  ASSERT_TRUE(inserted.accepted);
  ASSERT_EQ(inserted.completed.size(), 1u);
  ASSERT_TRUE(inserted.completed[0].fused);
  EXPECT_EQ(estimator.fusion().lidar_stamp_ns, kLater);
  EXPECT_TRUE(std::isfinite(estimator.fusion().lidar_nis));
  EXPECT_NEAR(estimator.fusion().lidar_covariance.x(), 0.25, 1e-12);
  const auto after =
      estimator.status(kLater, std::chrono::steady_clock::now(), false, 0, false, 0.0, 0.0);
  EXPECT_EQ(after.sources.at("LIDAR").events.accepted, 2u);
  EXPECT_EQ(after.sources.at("LIDAR").events.rejected, 0u);
  EXPECT_EQ(after.sources.at("LIDAR").events.last_good_ns, kLater);
}

TEST(Replay, VelocityAxisHealthAndActivationFollowRevisedDecision)
{
  constexpr int64_t earlier = 2010000000LL;
  constexpr int64_t later = 2020000000LL;
  const auto zero = Eigen::Vector3d::Zero();
  for (bool wheel : {false, true}) {
    for (bool restore : {false, true}) {
      SCOPED_TRACE(::testing::Message() << "wheel=" << wheel << " restore=" << restore);
      StateEstimator estimator({}, {}, zero, zero, zero, Eigen::Matrix3d::Identity());
      initStationaryEstimator(estimator);
      ImuSample imu;
      imu.stamp_ns = later;
      imu.force.z() = 9.80665;
      const auto selection = estimator.selectImuSource(imu, true);
      ASSERT_EQ(selection.samples.size(), 1u);
      const auto now = StateEstimator::SteadyClock::now();
      ASSERT_TRUE(estimator.processSelectedImu(selection.samples.front(), now).processed);

      // A delayed pose shifts predicted vx across the 5 m/s physical residual gate.
      const double speed = restore ? 5.05 : 4.95;
      WheelVelocityMeasurement w;
      w.stamp_ns = later;
      w.speed_m_s = speed;
      w.valid = true;
      OpticalVelocityMeasurement k;
      k.stamp_ns = later;
      k.xy.x() = speed;
      k.status_good = true;
      w.received = k.received = now - std::chrono::seconds(2);
      k.variance_y = .54;
      const auto first = wheel ? estimator.submit({later, 100, w}, "WHEEL")
                               : estimator.submit({later, 100, k}, "KISTLER");
      ASSERT_EQ(first.completed.size(), 1u);
      ASSERT_EQ(first.completed.front().fused, !restore);
      const auto pose = poseAt(earlier, restore ? 4.9 : -4.9);
      const auto inserted = estimator.submit({earlier, 101, pose}, "LIDAR");
      ASSERT_EQ(inserted.completed.size(), 1u);
      ASSERT_TRUE(inserted.completed.front().fused);
      const auto after = estimator.status(later, now, false, 0, false, 0.0, 0.0);
      const auto check = [&](const char* source) {
        const auto& health = after.sources.at(source).events;
        EXPECT_EQ(health.accepted, restore ? 1u : 0u);
        EXPECT_EQ(health.rejected, restore ? 0u : 1u);
        EXPECT_EQ(health.last_good_ns, restore ? later : 0);
      };
      check(wheel ? "WHEEL" : "KISTLER");
      check(wheel ? "WHEEL_VX" : "KISTLER_VX");
      if (!wheel) {
        check("KISTLER_VY");
      }
      EXPECT_EQ(estimator.fusion().have_velocity, restore);
      if (restore) {
        EXPECT_EQ(estimator.fusion().velocity_receive, k.received);
        if (!wheel) {
          EXPECT_DOUBLE_EQ(estimator.rawMotion(later).variance.y(), .54);
        }
      }
      EXPECT_EQ(estimator.fusion().have_lateral, !wheel && restore);
      EXPECT_EQ(estimator.fusion().velocity_stamp_ns, restore ? later : 0);
      EXPECT_EQ(estimator.fusion().lateral_stamp_ns, !wheel && restore ? later : 0);
      const auto activation = estimator.activationDecision(later, now, false, 0, false, 0.0, 0.0);
      EXPECT_EQ(activation.velocity_fresh, restore);
      EXPECT_EQ(activation.allowed, restore);
    }
  }
}

TEST(Initialization, HistoricalPoseRepropagatesFromBufferedImu)
{
  InitializationManager manager;
  ImuSample latest;
  latest.stamp_ns = 3000000000LL;
  manager.setImu(latest);
  manager.setPose(Eigen::Vector3d(1.0, 2.0, 3.0), Eigen::Matrix3d::Identity(), 1500000000LL);
  std::vector<ImuSample> history;
  for (int64_t t = 1000000000LL; t <= 2500000000LL; t += 5000000LL) {
    ImuSample s;
    s.stamp_ns = t;
    history.push_back(s);
  }
  const auto timing = manager.resolveTiming(history);
  ASSERT_TRUE(timing.decided);
  EXPECT_TRUE(timing.repropagate);
  EXPECT_FALSE(timing.current);
  EXPECT_FALSE(timing.reject);
  EXPECT_EQ(timing.state_stamp_ns, 1500000000LL);
  ASSERT_LT(timing.first_replay_index, history.size());
  EXPECT_GT(history[timing.first_replay_index].stamp_ns, 1500000000LL);
  EXPECT_LE(history[timing.first_replay_index - 1].stamp_ns, 1500000000LL);
}

TEST(Initialization, HistoricalPoseInitializesEstimatorThroughBufferedImuReplay)
{
  StateEstimator estimator(ImuInputManager::Config{},
                           ImuNoise{},
                           Eigen::Vector3d::Zero(),
                           Eigen::Vector3d::Zero(),
                           Eigen::Vector3d::Zero(),
                           Eigen::Matrix3d::Identity());
  constexpr int64_t kPoseNs = 1500000000LL;
  std::vector<ImuSample> history;
  for (int64_t t = 1000000000LL; t <= 2500000000LL; t += 5000000LL) {
    ImuSample s;
    s.stamp_ns = t;
    s.force = Eigen::Vector3d(0.0, 0.0, 9.80665);
    history.push_back(s);
    estimator.processSelectedImu(s);
  }

  OpticalVelocityMeasurement kistler;
  kistler.stamp_ns = kPoseNs;
  kistler.xy = Eigen::Vector2d(12.0, 0.0);
  kistler.status_good = true;
  estimator.processOptical(kistler);

  ASSERT_TRUE(estimator.acceptInitialPose(
      Eigen::Vector3d(10.0, 20.0, 0.0), Eigen::Matrix3d::Identity(), kPoseNs));
  std::string rejection;
  ASSERT_TRUE(estimator.initializeIfReady(&rejection)) << rejection;
  const auto report = estimator.initializationReport();
  EXPECT_TRUE(report.accepted);
  EXPECT_TRUE(report.repropagated);
  EXPECT_EQ(report.seed_source, "kistler");
  EXPECT_NEAR(report.seed_vx, 12.0, 1e-9);
  EXPECT_EQ(report.pose_stamp_ns, kPoseNs);
  // The pose Header time is the replay checkpoint; the buffered suffix carries
  // the committed state up to the newest IMU before initialization returns.
  EXPECT_EQ(report.state_stamp_ns, history.back().stamp_ns);
  EXPECT_EQ(estimator.current().x.stamp_ns, history.back().stamp_ns);
  EXPECT_TRUE(estimator.current().P.allFinite());
  EXPECT_TRUE(validCovariance(estimator.current().P));
  EXPECT_NEAR(estimator.current().x.p.x(), 22.0, 0.5);
  EXPECT_NEAR(estimator.current().x.p.y(), 20.0, 0.5);
  EXPECT_NEAR(estimator.current().x.v.x(), 12.0, 0.5);
}

TEST(Initialization, HistoricalPoseRejectedOnImuHistoryHoleAndCleared)
{
  StateEstimator estimator(ImuInputManager::Config{},
                           ImuNoise{},
                           Eigen::Vector3d::Zero(),
                           Eigen::Vector3d::Zero(),
                           Eigen::Vector3d::Zero(),
                           Eigen::Matrix3d::Identity());
  for (int64_t t = 1000000000LL; t <= 1500000000LL; t += 5000000LL) {
    ImuSample s;
    s.stamp_ns = t;
    s.force = Eigen::Vector3d(0.0, 0.0, 9.80665);
    estimator.processSelectedImu(s);
  }
  for (int64_t t = 1900000000LL; t <= 2500000000LL; t += 5000000LL) {
    ImuSample s;
    s.stamp_ns = t;
    s.force = Eigen::Vector3d(0.0, 0.0, 9.80665);
    estimator.processSelectedImu(s);
  }
  OpticalVelocityMeasurement kistler;
  kistler.stamp_ns = 1500000000LL;
  kistler.xy = Eigen::Vector2d(12.0, 0.0);
  kistler.status_good = true;
  estimator.processOptical(kistler);

  ASSERT_TRUE(estimator.acceptInitialPose(
      Eigen::Vector3d(10.0, 20.0, 0.0), Eigen::Matrix3d::Identity(), 1500000000LL));
  std::string rejection;
  EXPECT_FALSE(estimator.initializeIfReady(&rejection));
  EXPECT_EQ(rejection, "INITIALIZATION_IMU_HISTORY_GAP");
  EXPECT_EQ(estimator.initializationReport().rejection, rejection);
  // The rejected pose is dropped, so a later current pose can still initialize.
  ASSERT_TRUE(
      estimator.acceptInitialPose(Eigen::Vector3d(1.0, 2.0, 0.0), Eigen::Matrix3d::Identity(), 0));
  ASSERT_TRUE(estimator.initializeIfReady(&rejection)) << rejection;
  EXPECT_EQ(estimator.current().x.stamp_ns, 2500000000LL);
  EXPECT_NEAR(estimator.current().x.p.x(), 1.0, 1e-9);
}

TEST(Initialization, NativeWheelCanSeedBeforeKistlerIsAvailable)
{
  StateEstimator estimator(ImuInputManager::Config{},
                           ImuNoise{},
                           Eigen::Vector3d::Zero(),
                           Eigen::Vector3d::Zero(),
                           Eigen::Vector3d::Zero(),
                           Eigen::Matrix3d::Identity());
  for (int64_t t = 1000000000LL; t <= 2000000000LL; t += 5000000LL) {
    ImuSample imu;
    imu.stamp_ns = t;
    imu.force = Eigen::Vector3d(0.0, 0.0, 9.80665);
    estimator.processSelectedImu(imu);
  }
  const auto received = std::chrono::steady_clock::now();
  WheelVelocityMeasurement wheel;
  wheel.stamp_ns = 2000000000LL;
  wheel.speed_m_s = 2.0;
  wheel.variance = 0.04;
  wheel.valid = true;
  wheel.received = received;
  estimator.processWheel(wheel);

  ASSERT_TRUE(estimator.acceptInitialPose(
      Eigen::Vector3d(10.0, 20.0, 0.0), Eigen::Matrix3d::Identity(), wheel.stamp_ns));
  std::string rejection;
  ASSERT_TRUE(estimator.initializeIfReady(&rejection)) << rejection;
  EXPECT_EQ(estimator.initializationReport().seed_source, "wheel");
  EXPECT_NEAR(estimator.initializationReport().seed_vx, 2.0, 1e-9);
}

TEST(Initialization, BoundedAlignmentOnlyWithinLimit)
{
  InitializationManager manager;
  ImuSample latest;
  latest.stamp_ns = 3000000000LL;
  manager.setImu(latest);
  manager.setPose(Eigen::Vector3d(1.0, 2.0, 3.0),
                  Eigen::Matrix3d::Identity(),
                  2800000000LL); // 200 ms older than the IMU, no readable history.
  const auto aligned = manager.resolveTiming({});
  ASSERT_TRUE(aligned.decided);
  EXPECT_TRUE(aligned.aligned);
  EXPECT_FALSE(aligned.repropagate);
  EXPECT_EQ(aligned.state_stamp_ns, latest.stamp_ns);
  EXPECT_EQ(aligned.pose_age_ns, 200000000LL);
  const Eigen::Vector3d offset =
      Eigen::Vector3d(2.0, 0.0, 0.0) * (static_cast<double>(aligned.pose_age_ns) * 1e-9);
  const Estimate e = manager.initial(
      Eigen::Vector3d::Zero(), aligned.state_stamp_ns, Eigen::Vector3d(2.0, 0.0, 0.0), offset);
  EXPECT_NEAR(e.x.p.x(), 1.4, 1e-9);

  manager.setPose(Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity(), 1000000000LL);
  const auto rejected = manager.resolveTiming({});
  EXPECT_TRUE(rejected.reject);
  EXPECT_EQ(rejected.reason, "INITIALIZATION_HISTORY_INSUFFICIENT");
}

TEST(Initialization, FuturePoseIsRejectedNotRetimed)
{
  InitializationManager manager;
  ImuSample latest;
  latest.stamp_ns = 3000000000LL;
  manager.setImu(latest);
  manager.setPose(Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity(), 3100000000LL);
  const auto timing = manager.resolveTiming({});
  ASSERT_TRUE(timing.decided);
  EXPECT_TRUE(timing.reject);
  EXPECT_EQ(timing.reason, "INITIALIZATION_POSE_IN_FUTURE");
}

TEST(Health, ResetClearsFreshnessButKeepsLifetimeCounters)
{
  StateMachine health;
  health.record("LIDAR", true, 1000000000LL, "ACCEPT");
  health.record("LIDAR", false, 1010000000LL, "NIS_GATE");
  ASSERT_EQ(health.state(1010000000LL, true), TrackingState::TRACKING);
  health.resetFreshness();
  EXPECT_EQ(health.state(1020000000LL, true), TrackingState::INITIALIZED);
  const auto& lidar = health.sources().at("LIDAR");
  EXPECT_EQ(lidar.accepted, 1U);
  EXPECT_EQ(lidar.rejected, 1U);
  EXPECT_EQ(lidar.last_good_ns, 0LL);
}

TEST(StateMachine, SeparatesPositionImuAndCommittedVelocityHealth)
{
  StateMachine machine;
  StateMachine::TrackingInputs input;
  input.now_ns = 5000000000LL;
  input.initialized = true;
  input.active = true;
  input.committed_imu_ns = input.now_ns;
  machine.record("LIDAR", true, input.now_ns, "ACCEPT");
  machine.record("WHEEL_VX", true, input.now_ns, "ACCEPT");
  EXPECT_EQ(machine.trackingState(input), TrackingState::TRACKING);
  input.both_imu_unavailable = true;
  EXPECT_EQ(machine.trackingState(input), TrackingState::DEGRADED);
  input.both_imu_unavailable = false;
  input.now_ns += 3100000000LL;
  EXPECT_EQ(machine.trackingState(input), TrackingState::LOST);
  machine.record("LIDAR", true, input.now_ns, "ACCEPT");
  machine.record("WHEEL_VX", true, input.now_ns, "ACCEPT");
  input.committed_imu_ns = input.now_ns;
  EXPECT_EQ(machine.trackingState(input), TrackingState::TRACKING);
}

TEST(StateMachine, VelocityOutageDoesNotGateTrackingState)
{
  StateMachine machine;
  constexpr int64_t now = 7000000000LL;
  const auto steady_now = std::chrono::steady_clock::now();
  machine.record("LIDAR", true, now, "ACCEPT");
  EXPECT_EQ(machine.state(now, true, false, false), TrackingState::INITIALIZED);

  StateMachine::TrackingInputs input;
  input.now_ns = now;
  input.initialized = true;
  input.active = true;
  input.committed_imu_ns = now;
  // Missing velocity is an activation-health input, never a reason to stop
  // internal propagation or to declare the filter LOST.
  EXPECT_EQ(machine.trackingState(input), TrackingState::TRACKING);

  StateMachine::StatusInputs status;
  status.tracking = input;
  status.steady_now = steady_now;
  status.activation_requested = true;
  status.activation_wait_reason = "velocity=stale_or_missing";
  const auto snapshot = machine.status(status);
  EXPECT_EQ(snapshot.activation, "REQUESTED_WAITING");
  EXPECT_EQ(snapshot.activation_wait_reason, "velocity=stale_or_missing");
}

TEST(StateMachine, ActivationWaitsForVelocityAndAcceptsWheelFallback)
{
  StateMachine machine;
  const auto steady = std::chrono::steady_clock::now();
  constexpr int64_t now = 5000000000LL;
  machine.record("LIDAR", true, now, "ACCEPT");
  StateMachine::ActivationInputs input;
  input.now_ns = now;
  input.state = TrackingState::INITIALIZED;
  input.initialized = true;
  input.have_imu = true;
  input.imu_values_finite = true;
  input.selected_imu_ns = now;
  input.selected_imu_receive = steady;
  input.filter_valid = true;
  input.use_kistler = true;
  input.use_wheel = true;

  // Kistler never produced a fused vx: activation must wait, repeatedly.
  for (int i = 0; i < 3; ++i) {
    const auto decision = machine.activation(input, steady);
    EXPECT_FALSE(decision.allowed);
    EXPECT_TRUE(decision.imu_fresh);
    EXPECT_FALSE(decision.velocity_fresh);
  }
  // Wheel takes over the missing Kistler vx.
  machine.record("WHEEL_VX", true, now, "ACCEPT");
  for (int i = 0; i < 3; ++i) {
    EXPECT_TRUE(machine.activation(input, steady).allowed);
  }
  // Disabling the wheel removes the only velocity source again.
  input.use_wheel = false;
  EXPECT_FALSE(machine.activation(input, steady).allowed);
}

TEST(StateMachine, PausedSimClockKeepsHeaderFreshAndResumesOnAdvance)
{
  StateMachine machine;
  const auto t0 = std::chrono::steady_clock::now();
  EXPECT_FALSE(machine.observeClock(5000000000LL, true, t0));
  EXPECT_TRUE(machine.observeClock(5000000000LL, true, t0 + std::chrono::milliseconds(300)));
  StateMachine::ActivationInputs input;
  input.now_ns = 5000000000LL;
  input.state = TrackingState::INITIALIZED;
  input.initialized = true;
  input.have_imu = true;
  input.imu_values_finite = true;
  input.selected_imu_ns = input.now_ns;
  input.selected_imu_receive = t0 - std::chrono::seconds(1); // Wall receive is stale.
  input.filter_valid = true;
  input.simulation_clock_paused = true;
  machine.record("WHEEL_VX", true, input.now_ns, "ACCEPT");
  EXPECT_TRUE(machine.activation(input, t0 + std::chrono::milliseconds(300)).allowed);
  EXPECT_FALSE(machine.observeClock(5500000000LL, true, t0 + std::chrono::milliseconds(400)));
  input.simulation_clock_paused = false;
  EXPECT_FALSE(machine.activation(input, t0 + std::chrono::milliseconds(400)).allowed);
}

TEST(StateMachine, WarnSeverityAndNativeWheelReceiveChannelAreConsistent)
{
  StateMachine machine;
  const auto steady_now = std::chrono::steady_clock::now();
  machine.record("LIDAR", true, 5000000000LL, "ACCEPT");
  machine.recordReceived("LIDAR", steady_now);
  StateMachine::StatusInputs input;
  input.tracking.now_ns = 7000000000LL;
  input.tracking.initialized = true;
  input.tracking.committed_imu_ns = input.tracking.now_ns;
  input.steady_now = steady_now;
  auto snapshot = machine.status(input);
  EXPECT_EQ(snapshot.sources.at("LIDAR").status, "WARN");
  EXPECT_EQ(snapshot.sources.at("LIDAR").level, 1U);
  EXPECT_EQ(snapshot.sources.at("LIDAR").ros_level, 2U);

  input.wheel_enabled = true;
  machine.record("WHEEL_VX", true, input.tracking.now_ns, "ACCEPT");
  machine.expectSource("WHEEL");
  machine.recordReceived("WHEEL", steady_now);
  snapshot = machine.status(input);
  EXPECT_EQ(snapshot.vx_source, "Wheel");
  EXPECT_EQ(snapshot.sources.at("WHEEL").status, "ACTIVE");
  EXPECT_EQ(snapshot.receives.at("WHEEL").status, "RX");
}

TEST(VelocityInputManager, HighKistlerSuppressesWheelAndLowKistlerKeepsVy)
{
  VelocityInputManager manager;
  OpticalVelocityMeasurement optical;
  optical.stamp_ns = 1000000000LL;
  optical.xy = Eigen::Vector2d(2.0, 0.3);
  optical.use_x = true;
  optical.use_y = true;
  auto selected = manager.ingestOptical(optical);
  ASSERT_EQ(selected.events.size(), 1U);
  const auto& both = std::get<OpticalVelocityMeasurement>(selected.events.front());
  EXPECT_TRUE(both.use_x);
  EXPECT_TRUE(both.use_y);
  WheelVelocityMeasurement wheel;
  wheel.stamp_ns = optical.stamp_ns + 10000000LL;
  wheel.speed_m_s = 2.1;
  selected = manager.ingestWheel(wheel, optical.xy.x());
  EXPECT_TRUE(selected.wheel_suppressed_by_kistler);
  EXPECT_TRUE(selected.events.empty());

  optical.stamp_ns += 20000000LL;
  optical.xy.x() = 0.5;
  selected = manager.ingestOptical(optical);
  ASSERT_EQ(selected.events.size(), 1U);
  const auto& lateral = std::get<OpticalVelocityMeasurement>(selected.events.front());
  EXPECT_FALSE(lateral.use_x);
  EXPECT_TRUE(lateral.use_y);
  wheel.stamp_ns = optical.stamp_ns + 10000000LL;
  // The low-speed Kistler sample yields vx to the wheel, so no vx was fused.
  selected = manager.ingestWheel(wheel, std::nullopt);
  ASSERT_EQ(selected.events.size(), 1U);
  EXPECT_TRUE(std::holds_alternative<WheelVelocityMeasurement>(selected.events.front()));
  manager.confirmWheelX(wheel.stamp_ns);
  EXPECT_TRUE(manager.drain(wheel.stamp_ns + 100000000LL, true, true).events.empty());
}

TEST(VelocityInputManager, SelectedWheelPreventsDelayedDuplicateOpticalVx)
{
  VelocityInputManager manager;
  OpticalVelocityMeasurement optical;
  optical.xy = Eigen::Vector2d(0.5, 0.1);
  WheelVelocityMeasurement wheel;
  for (int i = 0; i < 250; ++i) {
    optical.stamp_ns = 1000000000LL + i * 4000000LL;
    auto selection = manager.ingestOptical(optical);
    ASSERT_EQ(selection.events.size(), 1u);
    EXPECT_FALSE(std::get<OpticalVelocityMeasurement>(selection.events.front()).use_x);
    if (i % 5 == 1) {
      wheel.stamp_ns = optical.stamp_ns;
      ASSERT_EQ(manager.ingestWheel(wheel, std::nullopt).events.size(), 1u);
      manager.confirmWheelX(wheel.stamp_ns);
    }
    EXPECT_TRUE(manager.drain(optical.stamp_ns, true, true).events.empty());
  }
  // Wheel outage still allows optical vx after the arbitration interval.
  optical.stamp_ns += 200000000LL;
  manager.ingestOptical(optical);
  auto fallback = manager.drain(optical.stamp_ns + 100000000LL, true, true);
  ASSERT_EQ(fallback.events.size(), 1u);
  EXPECT_TRUE(std::get<OpticalVelocityMeasurement>(fallback.events.front()).use_x);
}

TEST(VelocityInputManager, PendingWheelUsesSensorTimeAndResetClearsHistory)
{
  VelocityInputManager manager;
  OpticalVelocityMeasurement optical;
  optical.stamp_ns = 1000000000LL;
  optical.xy = Eigen::Vector2d(0.4, 0.1);
  manager.ingestOptical(optical);
  WheelVelocityMeasurement wheel;
  wheel.stamp_ns = optical.stamp_ns - 150000000LL;
  wheel.speed_m_s = 0.5;
  // A previous low-speed fix owns X. The later queued optical sample must
  // not affect this earlier wheel deadline.
  auto selected = manager.ingestWheel(wheel, .4);
  EXPECT_TRUE(selected.events.empty());
  EXPECT_TRUE(manager.drain(wheel.stamp_ns + 99000000LL, true, true).events.empty());
  selected = manager.drain(wheel.stamp_ns + 100000000LL, true, true);
  ASSERT_EQ(selected.events.size(), 1U);
  EXPECT_TRUE(std::holds_alternative<WheelVelocityMeasurement>(selected.events.front()));
  manager.reset();
  EXPECT_EQ(manager.lastWheelStamp(), 0LL);
  EXPECT_TRUE(manager.drain(wheel.stamp_ns + 200000000LL, true, true).events.empty());
}

TEST(VelocityInputManager, LowSpeedKistlerUsesWheelPriority)
{
  VelocityInputManager manager;
  OpticalVelocityMeasurement optical;
  optical.stamp_ns = 1000000000LL;
  optical.xy = Eigen::Vector2d(0.4, 0.1);
  const auto selected = manager.ingestOptical(optical);
  ASSERT_EQ(selected.events.size(), 1U);
  const auto& lateral = std::get<OpticalVelocityMeasurement>(selected.events.front());
  EXPECT_FALSE(lateral.use_x);
  EXPECT_TRUE(lateral.use_y);
  WheelVelocityMeasurement wheel;
  wheel.stamp_ns = optical.stamp_ns + 10000000LL;
  wheel.speed_m_s = 0.5;
  EXPECT_FALSE(manager.ingestWheel(wheel, std::nullopt).wheel_suppressed_by_kistler);
}

TEST(Measurements, GnssTimeVarianceFollowsAntennaVelocity)
{
  GnssPositionObservation model(Eigen::Vector3d(2., 0., 0.));
  GnssMeasurement z;
  z.fix_valid = true;
  z.covariance = Eigen::Matrix2d::Identity() * 0.01;
  EskfState x;
  x.v.x() = 10.;
  const Eigen::Vector3d omega(0., 0., 1.);
  EXPECT_EQ(model.linearize(x, z, omega).R, z.covariance);
  z.time_std_s = 0.01;
  const auto obs = model.linearize(x, z, omega);
  EXPECT_NEAR(obs.R(0, 0), 0.02, 1e-12);
  EXPECT_NEAR(obs.R(0, 1), 0.002, 1e-12);
  EXPECT_NEAR(obs.R(1, 1), 0.0104, 1e-12);
  EXPECT_DOUBLE_EQ(obs.nis_limit, 13.815511);
  x.v.setZero();
  x.bg = omega;
  EXPECT_EQ(model.linearize(x, z, omega).R, z.covariance);
  z.time_std_s = -1.;
  EXPECT_FALSE(model.valid(z));
}

TEST(Measurements, IndependentJacobians)
{
  EskfState x;
  x.R = so3Exp(Eigen::Vector3d(0, 0, .2));
  LidarPoseMeasurement l;
  l.p_base = -x.R * Eigen::Vector3d(1, 0, 0);
  l.R_base = x.R;
  LidarPoseObservation lidar(Eigen::Vector3d(1, 0, 0));
  auto a = lidar.linearize(x, l);
  EXPECT_NEAR(a.residual.norm(), 0., 1e-12);
  EXPECT_NEAR(a.H(1, 8), -std::cos(.2), 1e-12);
  GnssPositionObservation gnss(Eigen::Vector3d(1, 0, 0));
  GnssMeasurement g;
  g.fix_valid = true;
  g.position_map = x.R * Eigen::Vector3d(1, 0, 0);
  g.covariance = Eigen::Matrix2d::Identity();
  EXPECT_TRUE(gnss.valid(g));
  auto b = gnss.linearize(x, g);
  EXPECT_NEAR(b.residual.norm(), 0., 1e-12);
  EXPECT_EQ(b.H.rows(), 2);
  EXPECT_EQ(b.H.cols(), 15);
  EXPECT_DOUBLE_EQ(b.nis_limit, 13.815511);
  EXPECT_NEAR(b.H(1, 8), std::cos(.2), 1e-12);
  g.fix_valid = false;
  EXPECT_FALSE(gnss.valid(g));
  OpticalVelocityObservation optical(Eigen::Vector3d(1, 0, 0), Eigen::Matrix3d::Identity());
  OpticalVelocityMeasurement o;
  o.status_good = true;
  o.xy = Eigen::Vector2d(0, 1);
  auto c = optical.linearize(x, Eigen::Vector3d(0, 0, 1), o);
  EXPECT_EQ(c.H.rows(), 2);
  o.use_x = false;
  EXPECT_EQ(optical.linearize(x, Eigen::Vector3d(0, 0, 1), o).H.rows(), 1);
  WheelVelocityObservation wheel(Eigen::Vector3d(1, 0, 0));
  WheelVelocityMeasurement w;
  w.valid = true;
  EXPECT_TRUE(wheel.valid(x, Eigen::Vector3d::Zero(), w));
}

TEST(Replay, DelayedAndDuplicate)
{
  Estimate e;
  e.x.stamp_ns = 1000000000LL;
  e.P = initialCovariance();
  ImuSample held;
  held.stamp_ns = e.x.stamp_ns;
  held.force = Eigen::Vector3d(0, 0, 9.80665);
  DelayedReplay r(e,
                  held,
                  ImuNoise{},
                  Eigen::Vector3d::Zero(),
                  Eigen::Vector3d::Zero(),
                  Eigen::Vector3d::Zero(),
                  Eigen::Matrix3d::Identity());
  ImuSample a = held;
  a.stamp_ns = 1010000000LL;
  ImuSample b = held;
  b.stamp_ns = 1020000000LL;
  EXPECT_TRUE(r.ingest({a.stamp_ns, 1, a}).accepted);
  EXPECT_TRUE(r.ingest({b.stamp_ns, 2, b}).accepted);
  WheelVelocityMeasurement w;
  w.stamp_ns = 1015000000LL;
  w.valid = true;
  EXPECT_TRUE(r.ingest({w.stamp_ns, 3, w}).accepted);
  EXPECT_EQ(r.ingest({w.stamp_ns, 3, w}).reason, "DUPLICATE");
  EXPECT_EQ(r.ingest({w.stamp_ns, 99, w}).reason, "DUPLICATE_HEADER_STAMP");
  Estimate mid;
  EXPECT_TRUE(r.at(1015000000LL, mid));
  EXPECT_EQ(mid.x.stamp_ns, 1015000000LL);
  EXPECT_EQ(r.current().x.stamp_ns, 1020000000LL);
  DelayedReplay ordered(e,
                        held,
                        ImuNoise{},
                        Eigen::Vector3d::Zero(),
                        Eigen::Vector3d::Zero(),
                        Eigen::Vector3d::Zero(),
                        Eigen::Matrix3d::Identity());
  ASSERT_TRUE(ordered.ingest({a.stamp_ns, 1, a}).accepted);
  ASSERT_TRUE(ordered.ingest({w.stamp_ns, 3, w}).accepted);
  ASSERT_TRUE(ordered.ingest({b.stamp_ns, 2, b}).accepted);
  EXPECT_NEAR((r.current().x.p - ordered.current().x.p).norm(), 0., 1e-12);
  EXPECT_NEAR((r.current().P - ordered.current().P).norm(), 0., 1e-12);
  GnssMeasurement bad;
  bad.stamp_ns = 1016000000LL;
  bad.fix_valid = false;
  auto rejection = r.ingest({bad.stamp_ns, 4, bad});
  EXPECT_EQ(rejection.reason, "GNSS_UNAVAILABLE");
  EXPECT_FALSE(rejection.accepted);
  bad.fix_valid = true;
  bad.position_map = Eigen::Vector3d(1000., 0., 0.);
  bad.covariance = Eigen::Matrix2d::Identity() * 0.01;
  for (int64_t stamp : {1016000000LL, 1021000000LL}) {
    bad.stamp_ns = stamp;
    const auto gated = r.ingest({stamp, 5, bad});
    EXPECT_FALSE(gated.accepted);
    EXPECT_EQ(gated.reason, "GNSS:NIS_GATE");
    EXPECT_GT(gated.update.nis, gated.update.nis_limit);
    EXPECT_EQ(r.current().x.stamp_ns, ordered.current().x.stamp_ns);
    EXPECT_EQ(r.current().x.p, ordered.current().x.p);
    EXPECT_EQ(r.current().x.v, ordered.current().x.v);
    EXPECT_EQ(r.current().x.R, ordered.current().x.R);
    EXPECT_EQ(r.current().P, ordered.current().P);
  }
  bad.position_map = Eigen::Vector3d(0.02, 0., 0.);
  bad.stamp_ns = 1016000000LL;
  const auto recovered = r.ingest({bad.stamp_ns, 6, bad});
  ASSERT_TRUE(recovered.update.accepted);
  EXPECT_GT((r.current().x.p - ordered.current().x.p).norm(), 0.);
  EXPECT_GT((r.current().P - ordered.current().P).norm(), 0.);
  EXPECT_EQ(r.ingest({bad.stamp_ns, 7, bad}).reason, "DUPLICATE_HEADER_STAMP");
}

TEST(Replay, NdtOutlierIsRejectedAndNormalMatchCanRecover)
{
  Estimate estimate;
  estimate.x.stamp_ns = 1000000000LL;
  estimate.P = initialCovariance();
  ImuSample held;
  held.stamp_ns = estimate.x.stamp_ns;
  held.force = Eigen::Vector3d(0.0, 0.0, 9.80665);
  DelayedReplay replay(estimate,
                       held,
                       ImuNoise{},
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(),
                       Eigen::Matrix3d::Identity());
  for (int i = 1; i <= 10; ++i) {
    ImuSample imu = held;
    imu.stamp_ns = estimate.x.stamp_ns + i * 10000000LL;
    ASSERT_TRUE(replay.ingest({imu.stamp_ns, static_cast<uint64_t>(i), imu}).accepted);
  }
  LidarPoseMeasurement bad;
  bad.stamp_ns = 1050000000LL;
  bad.p_base = Eigen::Vector3d(100.0, -80.0, 30.0);
  for (uint64_t id = 100; id < 103; ++id) {
    const auto rejected = replay.ingest({bad.stamp_ns, id, bad});
    ASSERT_TRUE(rejected.accepted) << rejected.reason;
    EXPECT_FALSE(rejected.update.accepted);
    EXPECT_EQ(rejected.reason, "LIDAR_PHYSICAL_GATE");
    bad.stamp_ns += 10000000LL;
  }

  LidarPoseMeasurement good;
  good.stamp_ns = 1080000000LL;
  good.p_base = Eigen::Vector3d(0.08, -0.04, 0.01);
  const auto recovered = replay.ingest({good.stamp_ns, 103, good});
  EXPECT_TRUE(recovered.accepted) << recovered.reason;
  EXPECT_TRUE(recovered.update.accepted) << recovered.update.reason;
  EXPECT_TRUE(validCovariance(replay.current().P));
}

TEST(Replay, ObservationTraceSeparatesHeaderUpdateFromFrontierReplay)
{
  Estimate estimate;
  estimate.x.stamp_ns = 1000000000LL;
  estimate.P = initialCovariance();
  ImuSample held;
  held.stamp_ns = estimate.x.stamp_ns;
  held.force = Eigen::Vector3d(0.0, 0.0, 9.80665);
  DelayedReplay replay(estimate,
                       held,
                       ImuNoise{},
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(),
                       Eigen::Matrix3d::Identity());
  for (int i = 1; i <= 4; ++i) {
    ImuSample imu = held;
    imu.stamp_ns = estimate.x.stamp_ns + i * 10000000LL;
    ASSERT_TRUE(replay.ingest({imu.stamp_ns, static_cast<uint64_t>(i), imu}).accepted);
  }

  const Estimate frontier_before = replay.current();
  WheelVelocityMeasurement wheel;
  wheel.stamp_ns = 1025000000LL;
  wheel.valid = true;
  wheel.speed_m_s = 2.0;
  ObservationUpdateTrace trace;
  const auto result = replay.ingest({wheel.stamp_ns, 10, wheel}, &trace);
  ASSERT_TRUE(result.accepted) << result.reason;
  ASSERT_TRUE(result.update.accepted) << result.update.reason;
  ASSERT_TRUE(trace.available);
  EXPECT_EQ(trace.before.x.stamp_ns, wheel.stamp_ns);
  EXPECT_EQ(trace.after.x.stamp_ns, wheel.stamp_ns);
  EXPECT_GT((trace.after.x.v - trace.before.x.v).norm(), 1e-6);

  Estimate committed_at_header;
  ASSERT_TRUE(replay.atAfterEvents(wheel.stamp_ns, committed_at_header));
  EXPECT_NEAR((committed_at_header.x.p - trace.after.x.p).norm(), 0.0, 1e-12);
  EXPECT_NEAR((committed_at_header.x.v - trace.after.x.v).norm(), 0.0, 1e-12);
  EXPECT_NEAR((committed_at_header.P - trace.after.P).norm(), 0.0, 1e-12);

  const Estimate frontier_after = replay.current();
  EXPECT_EQ(frontier_after.x.stamp_ns, frontier_before.x.stamp_ns);
  // This is deliberately a different quantity: it includes the repropagated
  // suffix after the historical observation's exact Header-time update.
  EXPECT_GT((frontier_after.x.v - frontier_before.x.v).norm(), 1e-6);
  EXPECT_GT(
      (frontier_after.x.v - frontier_before.x.v - (trace.after.x.v - trace.before.x.v)).norm(),
      1e-8);
}

TEST(Replay, ExactTimestampQueryReturnsFinalSameHeaderPosterior)
{
  Estimate estimate;
  estimate.x.stamp_ns = 1000000000LL;
  estimate.P = initialCovariance();
  ImuSample held;
  held.stamp_ns = estimate.x.stamp_ns;
  held.force = Eigen::Vector3d(0.0, 0.0, 9.80665);
  DelayedReplay replay(estimate,
                       held,
                       ImuNoise{},
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(),
                       Eigen::Matrix3d::Identity());

  constexpr int64_t stamp = 1010000000LL;
  ImuSample imu = held;
  imu.stamp_ns = stamp;
  ASSERT_TRUE(replay.ingest({stamp, 1, imu}).accepted);

  GnssMeasurement gnss;
  gnss.stamp_ns = stamp;
  gnss.fix_valid = true;
  gnss.position_map = Eigen::Vector3d(1.0, 0.0, 0.0);
  gnss.covariance = Eigen::Matrix2d::Identity() * 0.25;
  ASSERT_TRUE(replay.ingest({stamp, 2, gnss}).accepted);

  WheelVelocityMeasurement wheel;
  wheel.stamp_ns = stamp;
  wheel.valid = true;
  wheel.speed_m_s = 2.0;
  ASSERT_TRUE(replay.ingest({stamp, 3, wheel}).accepted);

  Estimate at_stamp;
  ASSERT_TRUE(replay.at(stamp, at_stamp));
  EXPECT_NEAR((at_stamp.x.p - replay.current().x.p).norm(), 0.0, 1e-12);
  EXPECT_NEAR((at_stamp.x.v - replay.current().x.v).norm(), 0.0, 1e-12);
  EXPECT_NEAR((at_stamp.P - replay.current().P).norm(), 0.0, 1e-12);

  Estimate output_at_stamp;
  ImuSample held_at_stamp;
  ASSERT_TRUE(replay.atAfterEvents(stamp, output_at_stamp, &held_at_stamp));
  EXPECT_NEAR((output_at_stamp.x.p - replay.current().x.p).norm(), 0.0, 1e-12);
  EXPECT_NEAR((output_at_stamp.P - replay.current().P).norm(), 0.0, 1e-12);
  EXPECT_EQ(held_at_stamp.stamp_ns, stamp);
}

TEST(OutputSnapshot, FrontierKeepsHeldRateAndCovarianceThroughReplay)
{
  const auto zero = Eigen::Vector3d::Zero();
  const auto identity = Eigen::Matrix3d::Identity();
  const Eigen::Vector3d lever(1.2, 0.4, 0.1);
  StateEstimator estimator({}, {}, lever, zero, zero, identity);
  ASSERT_TRUE(estimator.acceptInitialPose(zero, identity, 0));
  ImuSample imu;
  imu.stamp_ns = 1000000000LL;
  imu.force.z() = 9.80665;
  ASSERT_TRUE(estimator.processSelectedImu(imu).initialized_now);

  WheelVelocityMeasurement wheel;
  wheel.valid = true;
  wheel.speed_m_s = 1.0;
  wheel.stamp_ns = imu.stamp_ns + 10000000LL;
  ASSERT_TRUE(estimator.submit({wheel.stamp_ns, estimator.nextEventId(), wheel}, "WHEEL").accepted);
  imu.stamp_ns += 5000000LL;
  imu.omega.z() = 0.25;
  ASSERT_TRUE(estimator.processSelectedImu(imu).processed);
  const auto ahead = estimator.outputSnapshot();
  EXPECT_EQ(ahead.estimate.x.stamp_ns, wheel.stamp_ns);
  EXPECT_EQ(ahead.held.stamp_ns, imu.stamp_ns);
  EXPECT_EQ(ahead.held.omega, imu.omega);
  EXPECT_FALSE(ahead.matchesImuHeader(imu.stamp_ns));
  EXPECT_FALSE(ahead.matchesImuHeader(wheel.stamp_ns));
  EXPECT_GT(ahead.estimate.x.v.x(), 0.0);
  EXPECT_EQ(ahead.estimate.P, estimator.current().P);

  // A subsequent same-Header IMU precedes the wheel update on replay. The
  // previously published posterior remains a distinct, immutable version.
  imu.stamp_ns = wheel.stamp_ns;
  imu.omega.z() = -0.25;
  ASSERT_TRUE(estimator.processSelectedImu(imu).processed);
  const auto aligned = estimator.outputSnapshot();
  ASSERT_TRUE(aligned.matchesImuHeader(imu.stamp_ns));
  EXPECT_EQ(aligned.held.omega, imu.omega);
  EXPECT_DOUBLE_EQ(ahead.held.omega.z(), 0.25);
  EXPECT_GT((aligned.estimate.x.v - ahead.estimate.x.v).norm(), 1e-6);
  Estimate posterior;
  ImuSample held;
  ASSERT_TRUE(estimator.outputAt(imu.stamp_ns, posterior, &held));
  EXPECT_EQ(aligned.estimate.P, posterior.P);
  EXPECT_EQ(aligned.estimate.x.v, posterior.x.v);
  EXPECT_EQ(aligned.held.omega, held.omega);
}

TEST(OutputSnapshot, ActivationAndRelocalizationUseTheirOwnCommittedEpoch)
{
  const auto zero = Eigen::Vector3d::Zero();
  const auto identity = Eigen::Matrix3d::Identity();
  StateEstimator estimator({}, {}, zero, zero, zero, identity);
  ASSERT_TRUE(estimator.acceptInitialPose(zero, identity, 0));
  ImuSample imu;
  imu.stamp_ns = 1000000000LL;
  imu.force.z() = 9.80665;
  imu.omega.z() = 0.01;
  const auto selection = estimator.selectImuSource(imu, true);
  ASSERT_EQ(selection.samples.size(), 1u);
  ASSERT_TRUE(estimator.processSelectedImu(selection.samples.front()).initialized_now);
  WheelVelocityMeasurement wheel;
  wheel.valid = true;
  wheel.stamp_ns = imu.stamp_ns + 5000000LL;
  ASSERT_TRUE(estimator.submit({wheel.stamp_ns, estimator.nextEventId(), wheel}, "WHEEL").accepted);
  const auto now = StateEstimator::SteadyClock::now();
  ASSERT_TRUE(estimator.activationDecision(wheel.stamp_ns, now, false, 0, false, 0, 0).allowed);
  const auto activation = estimator.outputSnapshot();
  EXPECT_EQ(activation.estimate.x.stamp_ns, wheel.stamp_ns);
  EXPECT_EQ(activation.held.stamp_ns, imu.stamp_ns);

  estimator.observeGlobalInitScan(imu.stamp_ns, {2., 0., 0.}, identity);
  StateEstimator::RelocalizationRequest request;
  request.p_base.x() = 2.0;
  request.pose_stamp_ns = request.now_ns = wheel.stamp_ns;
  request.steady_now = now;
  request.stationary_confirmed = true;
  std::string reason;
  request.stationary_confirmed = false;
  EXPECT_FALSE(estimator.relocalize(request, reason));
  request.stationary_confirmed = true;
  request.p_base.x() = 3.;
  EXPECT_FALSE(estimator.relocalize(request, reason));
  EXPECT_EQ(reason, "GLOBAL_INIT_POSE_MISMATCH");
  request.p_base.x() = 2.;
  ASSERT_TRUE(estimator.relocalize(request, reason)) << reason;
  EXPECT_FALSE(estimator.relocalize(request, reason));
  const auto reset = estimator.outputSnapshot();
  EXPECT_TRUE(reset.matchesImuHeader(imu.stamp_ns));
  EXPECT_EQ(reset.held.omega, imu.omega);
  EXPECT_EQ(reset.estimate.x.p, request.p_base);
  EXPECT_EQ(reset.estimate.P, initialCovariance());
}

TEST(Replay, HistoricalQueryDoesNotCommit)
{
  Estimate e;
  e.x.stamp_ns = 1000000000LL;
  e.P = initialCovariance();
  ImuSample held;
  held.stamp_ns = e.x.stamp_ns;
  held.force = Eigen::Vector3d(0, 0, 9.80665);
  DelayedReplay replay(e,
                       held,
                       ImuNoise{},
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d(1, 0, 0),
                       Eigen::Vector3d::Zero(),
                       Eigen::Matrix3d::Identity());
  for (int i = 1; i <= 3; ++i) {
    ImuSample imu = held;
    imu.stamp_ns = 1000000000LL + i * 10000000LL;
    ASSERT_TRUE(replay.ingest({imu.stamp_ns, static_cast<uint64_t>(i), imu}).accepted);
  }
  const auto before = replay.current();
  Estimate historical;
  ASSERT_TRUE(replay.at(1015000000LL, historical));
  EXPECT_EQ(historical.x.stamp_ns, 1015000000LL);
  EXPECT_LT(historical.x.stamp_ns, before.x.stamp_ns);
  EXPECT_TRUE(historical.P.allFinite());
  EXPECT_NEAR((replay.current().x.p - before.x.p).norm(), 0.0, 1e-12);
  EXPECT_NEAR((replay.current().P - before.P).norm(), 0.0, 1e-12);
  EXPECT_EQ(replay.current().x.stamp_ns, before.x.stamp_ns);
}

TEST(Replay, ResetStartsNewEventIdentityEpoch)
{
  Estimate estimate;
  estimate.x.stamp_ns = 2000000000LL;
  estimate.P = initialCovariance();
  ImuSample held;
  held.stamp_ns = estimate.x.stamp_ns;
  held.force = Eigen::Vector3d(0.0, 0.0, 9.80665);
  DelayedReplay replay(estimate,
                       held,
                       ImuNoise{},
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(),
                       Eigen::Matrix3d::Identity());
  ImuSample next = held;
  next.stamp_ns += 10000000LL;
  ASSERT_TRUE(replay.ingest({next.stamp_ns, 7, next}).accepted);
  EXPECT_EQ(replay.ingest({next.stamp_ns, 7, next}).reason, "DUPLICATE");

  estimate.x.p = Eigen::Vector3d(20.0, 4.0, 0.0);
  estimate.x.stamp_ns = 3000000000LL;
  held.stamp_ns = estimate.x.stamp_ns;
  replay.reset(estimate, held);
  next = held;
  next.stamp_ns += 10000000LL;
  EXPECT_TRUE(replay.ingest({next.stamp_ns, 7, next}).accepted);
  EXPECT_NEAR(replay.current().x.p.x(), 20.0, 1e-9);
}

TEST(Replay, LongImuGapIsDeferredWithoutCommittingPartialState)
{
  Estimate e;
  e.x.stamp_ns = 1000000000LL;
  e.P = initialCovariance();
  ImuSample held;
  held.stamp_ns = e.x.stamp_ns;
  held.force = Eigen::Vector3d(0, 0, 9.80665);
  DelayedReplay r(e,
                  held,
                  ImuNoise{},
                  Eigen::Vector3d::Zero(),
                  Eigen::Vector3d::Zero(),
                  Eigen::Vector3d::Zero(),
                  Eigen::Matrix3d::Identity());
  ImuSample late = held;
  late.stamp_ns = 1100000000LL;
  auto result = r.ingest({late.stamp_ns, 1, late});
  EXPECT_FALSE(result.accepted);
  EXPECT_EQ(result.reason, "DEFERRED_IMU_GAP");
  EXPECT_EQ(r.current().x.stamp_ns, e.x.stamp_ns);
  for (int i = 1; i <= 10; ++i) {
    ImuSample sample = held;
    sample.stamp_ns = 1000000000LL + i * 10000000LL;
    r.ingest({sample.stamp_ns, static_cast<uint64_t>(i + 1), sample});
  }
  EXPECT_EQ(r.current().x.stamp_ns, late.stamp_ns);
  EXPECT_EQ(r.ingest({late.stamp_ns, 1, late}).reason, "DUPLICATE_HEADER_STAMP");
}

TEST(Replay, ShortHeldImuGapIsSubdividedAndKeepsSensorTime)
{
  Estimate estimate;
  estimate.x.stamp_ns = 1000000000LL;
  estimate.P = initialCovariance();
  ImuSample held;
  held.stamp_ns = estimate.x.stamp_ns;
  held.force = Eigen::Vector3d(0.0, 0.0, 9.80665);
  DelayedReplay replay(estimate,
                       held,
                       ImuNoise{},
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(),
                       Eigen::Matrix3d::Identity());

  ImuSample after_gap = held;
  after_gap.stamp_ns += 40000000LL;
  const auto result = replay.ingest({after_gap.stamp_ns, 1, after_gap});
  EXPECT_TRUE(result.accepted);
  EXPECT_EQ(result.reason, "IN_ORDER");
  EXPECT_EQ(replay.current().x.stamp_ns, after_gap.stamp_ns);
  Estimate within_gap;
  EXPECT_TRUE(replay.at(1030000000LL, within_gap));
  EXPECT_EQ(within_gap.x.stamp_ns, 1030000000LL);
  EXPECT_NEAR(replay.current().x.p.norm(), 0.0, 1e-12);
  EXPECT_NEAR(replay.current().x.v.norm(), 0.0, 1e-12);
  EXPECT_TRUE(validCovariance(replay.current().P));
}

TEST(Replay, MeasurementsInsertedIntoDenseImuHistory)
{
  Estimate estimate;
  estimate.x.stamp_ns = 1000000000LL;
  estimate.P = initialCovariance();
  ImuSample held;
  held.stamp_ns = estimate.x.stamp_ns;
  held.force = Eigen::Vector3d(0, 0, 9.80665);
  DelayedReplay replay(estimate,
                       held,
                       ImuNoise{},
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(),
                       Eigen::Matrix3d::Identity());
  for (int i = 1; i <= 49; ++i) {
    ImuSample sample = held;
    sample.stamp_ns += static_cast<int64_t>(i) * 10000000LL;
    ASSERT_TRUE(replay.ingest({sample.stamp_ns, static_cast<uint64_t>(i), sample}).accepted);
  }
  OpticalVelocityMeasurement optical;
  optical.stamp_ns = 1210000000LL;
  optical.xy = Eigen::Vector2d(2.0, 0.2);
  optical.status_good = true;
  auto result = replay.ingest({optical.stamp_ns, 100, optical});
  EXPECT_TRUE(result.accepted) << result.reason;
  LidarPoseMeasurement lidar;
  lidar.stamp_ns = 1280000000LL;
  lidar.R_base = Eigen::Matrix3d::Identity();
  result = replay.ingest({lidar.stamp_ns, 101, lidar});
  EXPECT_TRUE(result.accepted) << result.reason;
  EXPECT_EQ(replay.current().x.stamp_ns, 1490000000LL);
}

TEST(Update, JosephAndResetPreservePositiveCovariance)
{
  Estimate e;
  e.P = initialCovariance();
  GnssPositionObservation model(Eigen::Vector3d::Zero());
  GnssMeasurement z;
  z.fix_valid = true;
  z.position_map = Eigen::Vector3d(1, 0, 0);
  z.covariance = Eigen::Matrix2d::Identity() * 0.25;
  const double prior = e.P(0, 0);
  const auto result = josephUpdate(e, model.linearize(e.x, z));
  EXPECT_TRUE(result.accepted) << result.reason;
  EXPECT_GT(e.x.p.x(), 0.);
  EXPECT_DOUBLE_EQ(e.x.p.z(), 0.);
  EXPECT_LT(e.P(0, 0), prior);
  EXPECT_TRUE(validCovariance(e.P));
  Vector15 d = Vector15::Zero();
  d[8] = 0.02;
  EXPECT_NEAR(resetJacobian(d)(6, 7), 0.01, 1e-5);
}

TEST(Update, KistlerUsesFullCrossCovariance)
{
  Estimate baseline;
  baseline.P = initialCovariance();
  LinearizedObservation o;
  o.source = "KISTLER";
  o.residual = Eigen::Vector2d(0.4, -0.2);
  o.H = Eigen::MatrixXd::Zero(2, 15);
  o.H(0, 3) = 1.0;
  o.H(1, 4) = 1.0;
  o.H(0, 6) = 0.3;
  o.H(1, 7) = -0.2;
  o.H(0, 11) = 0.1;
  o.H(1, 9) = -0.15;
  o.R = Eigen::Matrix2d::Identity() * 0.26;
  o.capture_update_matrices = true;
  const auto k0 = josephUpdate(baseline, o);
  ASSERT_TRUE(k0.accepted) << k0.reason;
  ASSERT_EQ(k0.kalman_gain.rows(), 15);
  EXPECT_GT(k0.kalman_gain.block(6, 0, 6, 2).norm(), 0.);
  EXPECT_TRUE((k0.kalman_gain * k0.innovation_covariance).isApprox(
      initialCovariance() * o.H.transpose(), 1e-12));
  EXPECT_TRUE(validCovariance(baseline.P));
}

TEST(Modes, AutoIsRoadSegmentAndHealth)
{
  SensorModeManager m;
  SensorModes s;
  s.use_gnss = 2;
  std::string why;
  ASSERT_TRUE(m.set(s, why));
  EXPECT_TRUE(m.gnssEnabled(4, 100, true)); // no implicit route in the core
  m.configureGnssAutoRegion(GnssAutoRegion{4., 680., 2640.});
  EXPECT_FALSE(m.gnssEnabled(4, 100, true));
  EXPECT_TRUE(m.gnssEnabled(4, 680., true));
  EXPECT_TRUE(m.gnssEnabled(4, 2640., true));
  EXPECT_FALSE(m.gnssEnabled(4, 2640.1, true));
  EXPECT_FALSE(m.gnssEnabled(5, 1000, true));
  EXPECT_FALSE(m.gnssEnabled(4, NAN, true));
  EXPECT_TRUE(m.gnssEnabled(4, 1000, true));
  EXPECT_FALSE(m.gnssEnabled(4, 1000, false));
  s.use_gnss = 1;
  ASSERT_TRUE(m.set(s, why));
  EXPECT_TRUE(m.gnssEnabled(4, 100, true)); // explicit ON ignores route
  EXPECT_FALSE(m.gnssEnabled(4, 100, false));
}

TEST(Modes, InvalidAutoRegionDoesNotReplaceCommittedPolicy)
{
  SensorModeManager m;
  SensorModes s;
  s.use_gnss = 2;
  std::string why;
  ASSERT_TRUE(m.set(s, why));
  m.configureGnssAutoRegion(GnssAutoRegion{7., 10., 20.});
  EXPECT_THROW(m.configureGnssAutoRegion(GnssAutoRegion{7., 20., 10.}), std::invalid_argument);
  EXPECT_FALSE(m.gnssEnabled(7., 25., true));
  m.configureGnssAutoRegion(std::nullopt);
  EXPECT_TRUE(m.gnssEnabled(7., 25., true));
}

TEST(Health, InitializedWithoutPositionStaysInitializedUntilFirstFix)
{
  StateMachine h;
  h.record("INITIALIZATION", true, 1000000000LL, "INITIALIZED");
  for (int64_t t = 1010000000LL; t <= 5000000000LL; t += 10000000LL) {
    h.record("IMU", true, t, "IN_ORDER");
  }
  EXPECT_EQ(h.state(5000000000LL, true), TrackingState::INITIALIZED);
  h.record("LIDAR", true, 1500000000LL, "LIDAR:ACCEPT");
  h.record("LIDAR", true, 1200000000LL, "LIDAR:ACCEPT");
  EXPECT_EQ(h.sources().at("LIDAR").last_good_ns, 1500000000LL);
  EXPECT_EQ(h.state(2500000001LL, true), TrackingState::DEGRADED);
  EXPECT_EQ(h.state(5000000000LL, true), TrackingState::LOST);
}

TEST(Health, FirstPositionTimeoutStartsOnlyAfterActivation)
{
  StateMachine h;
  EXPECT_EQ(h.state(5000000000LL, true, true, false, false, 9000000000LL),
            TrackingState::INITIALIZED);
  EXPECT_EQ(h.state(5000000000LL, true, true, false, true, 1500000000LL), TrackingState::DEGRADED);
  EXPECT_EQ(h.state(5000000000LL, true, true, false, true, 3000000000LL), TrackingState::LOST);
  h.record("LIDAR", true, 4900000000LL, "LIDAR:ACCEPT");
  EXPECT_EQ(h.state(5000000000LL, true, true, false, true, 4000000000LL), TrackingState::TRACKING);
}

TEST(Health, SmallFutureHeaderLeadDoesNotFlipFreshPositionToDegraded)
{
  StateMachine h;
  h.record("LIDAR", true, 5010000000LL, "LIDAR:ACCEPT");
  EXPECT_EQ(h.state(5000000000LL, true, true, false), TrackingState::TRACKING);
  EXPECT_EQ(h.state(4980000000LL, true, true, false), TrackingState::DEGRADED);
}

TEST(Health, ReceiveWatchdogIsIndependentOfFilterEventHealth)
{
  StateMachine h;
  h.expectSource("LIDAR");
  const auto before = std::chrono::steady_clock::now();
  h.recordReceived("LIDAR", before);
  const auto receive = h.receiveSnapshot();
  ASSERT_EQ(receive.at("LIDAR").received, 1u);
  EXPECT_EQ(receive.at("LIDAR").last_receive, before);
  EXPECT_TRUE(h.sources().empty()); // Receipt does not imply valid or fused data.
}

TEST(Health, VelocityUpdatesCannotMaskLidarLoss)
{
  StateMachine h;
  h.record("INITIALIZATION", true, 1000000000LL, "INITIALIZED");
  h.record("WHEEL_VX", true, 2000000000LL, "ACCEPT");
  h.record("KISTLER_VY", true, 3000000000LL, "ACCEPT");
  EXPECT_EQ(h.state(4000000000LL, true, true, false), TrackingState::INITIALIZED);
  h.record("LIDAR", true, 3500000000LL, "ACCEPT");
  h.record("WHEEL_VX", true, 5000000000LL, "ACCEPT");
  EXPECT_EQ(h.state(4200000000LL, true, true, false), TrackingState::TRACKING);
  EXPECT_EQ(h.state(5000000001LL, true, true, false), TrackingState::DEGRADED);
}

TEST(FilterSafety, OverflowDoesNotCommitPropagationOrUpdate)
{
  Estimate e;
  e.x.p.x() = e.x.v.x() = std::numeric_limits<double>::max();
  const Estimate prior = e;
  EXPECT_FALSE(propagate(e, ImuSample{}, .01, ImuNoise{}));
  EXPECT_EQ(e.x.stamp_ns, prior.x.stamp_ns);
  EXPECT_EQ(e.x.p, prior.x.p);
  EXPECT_EQ(e.P, prior.P);

  LinearizedObservation o;
  o.residual = Eigen::VectorXd::Constant(1, 1e200);
  o.R = Eigen::MatrixXd::Identity(1, 1);
  o.H = Eigen::MatrixXd::Zero(1, 15);
  o.H(0, 0) = 1.;
  EXPECT_EQ(josephUpdate(e, o).reason, "INVALID_NIS");
  EXPECT_EQ(e.P, prior.P);
}

TEST(FilterSafety, InvalidInputsCannotPoisonHeldSample)
{
  Estimate e;
  ImuSample imu;
  e.x.stamp_ns = imu.stamp_ns = 1000000000LL;
  DelayedReplay replay(e,
                       imu,
                       ImuNoise{},
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(),
                       Eigen::Matrix3d::Identity());
  imu.stamp_ns += 10000000;
  e.x.stamp_ns = imu.stamp_ns;
  imu.omega.x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(replay.ingest({imu.stamp_ns, 1, imu}).accepted);
  imu.omega.setZero();
  EXPECT_TRUE(replay.ingest({imu.stamp_ns, 1, imu}).accepted);
}

TEST(Initialization, SingleFuturePoseWaitsForCoverageAndCanBeReplaced)
{
  const auto zero = Eigen::Vector3d::Zero();
  const auto identity = Eigen::Matrix3d::Identity();
  StateEstimator estimator({}, {}, zero, zero, zero, identity);
  ImuSample imu;
  imu.stamp_ns = 1000000000;
  imu.force.z() = 9.80665;
  estimator.processSelectedImu(imu);
  ASSERT_TRUE(estimator.acceptInitialPose(zero, identity, 1010000000));
  EXPECT_FALSE(estimator.initializeIfReady());
  EXPECT_FALSE(estimator.initialized());
  EXPECT_EQ(estimator.trackingState(1000000000, false, 0, 0, 0), TrackingState::WAITING_IMU);
  EXPECT_EQ(estimator.initializationReport().serial, 0u);
  EXPECT_FALSE(estimator.acceptInitialPose(zero, identity, 1010000000));
  ASSERT_TRUE(estimator.acceptInitialPose(Eigen::Vector3d::UnitX(), identity, 1020000000));
  imu.stamp_ns += 10000000;
  EXPECT_FALSE(estimator.processSelectedImu(imu).initialized_now);
  imu.stamp_ns += 10000000;
  EXPECT_TRUE(estimator.processSelectedImu(imu).initialized_now);
  EXPECT_DOUBLE_EQ(estimator.current().x.p.x(), 1.);
  EXPECT_FALSE(estimator.initializeIfReady());
  EXPECT_EQ(estimator.initializationReport().serial, 1u);
}

TEST(Initialization, PoseBeforeImuExpiresAndRewindClearsIdentity)
{
  const auto zero = Eigen::Vector3d::Zero();
  const auto identity = Eigen::Matrix3d::Identity();
  StateEstimator estimator({}, {}, zero, zero, zero, identity);
  const auto now = StateEstimator::SteadyClock::now();
  ASSERT_TRUE(estimator.acceptInitialPose(zero, identity, 2000000000, now));
  EXPECT_TRUE(estimator.expireInitialPose(now + std::chrono::seconds(5)));
  EXPECT_EQ(estimator.initializationReport().rejection, "INITIALIZATION_IMU_TIMEOUT");
  ASSERT_TRUE(estimator.acceptInitialPose(zero, identity, 2100000000));
  EXPECT_TRUE(estimator.expireInitialPose(now, true));
  EXPECT_EQ(estimator.initializationReport().rejection, "INITIALIZATION_CLOCK_REWIND");
  ASSERT_TRUE(estimator.acceptInitialPose(zero, identity, 1000000000));
  ImuSample imu;
  imu.stamp_ns = 1000000000;
  imu.force.z() = 9.80665;
  EXPECT_TRUE(estimator.processSelectedImu(imu).initialized_now);
}

TEST(Initialization, StaleImuCannotAnchorManualPose)
{
  const auto zero = Eigen::Vector3d::Zero();
  const auto identity = Eigen::Matrix3d::Identity();
  StateEstimator estimator({}, {}, zero, zero, zero, identity);
  ImuSample imu;
  imu.stamp_ns = 1000000000;
  imu.force.z() = 9.80665;
  estimator.processSelectedImu(imu, StateEstimator::SteadyClock::now() - std::chrono::seconds(1));
  ASSERT_TRUE(estimator.acceptInitialPose(zero, identity, 0));
  EXPECT_FALSE(estimator.initializeIfReady());
  imu.stamp_ns += 5000000;
  ASSERT_TRUE(estimator.processSelectedImu(imu).initialized_now);
  EXPECT_EQ(estimator.current().x.stamp_ns, imu.stamp_ns);
}

TEST(RearConstraint, LeverAndRightError)
{
  EskfState x;
  x.R = so3Exp({0.13, -0.09, 1.3});
  const Eigen::Vector3d offset(1.465, .172, .0403), w(.01, -.05, .42);
  x.bg = {0.001, -.002, .003};
  x.v = x.R * (Eigen::Vector3d(5, 0, .3) + (w - x.bg).cross(offset));
  const auto z = rearConstraint(x, w, offset, .175);
  EXPECT_NEAR(z.residual[0], 0., 1e-12);
  EXPECT_GT(std::abs(rearConstraint(x, w, Eigen::Vector3d::Zero(), .175).residual[0]), .5);
  for (int i = 0; i < 15; ++i) {
    auto a = x, b = x;
    inject(a, 1e-6 * Vector15::Unit(i));
    inject(b, -1e-6 * Vector15::Unit(i));
    const double h = (rearConstraint(b, w, offset, .175).residual[0] -
                      rearConstraint(a, w, offset, .175).residual[0]) / 2e-6;
    EXPECT_NEAR(h, z.H(0, i), 1e-8);
  }
  EXPECT_THROW(rearConstraint(x, w, offset, 0), std::invalid_argument);
}

TEST(RearConstraint, FreshnessAndConflict)
{
  LowSpeedGate g;
  for (int j = 1; j <= 300; ++j) {
    const int64_t t = j * 10000000LL;
    g.longitudinal(t, 4.);
    g.directionalTick(t, 0.);
    if (j < 27) EXPECT_FALSE(g.directionalActive(t));
  }
  EXPECT_EQ(g.reason, LowSpeedGate::Enabled);
  g.directionalTick(3010000000LL, .35);
  EXPECT_EQ(g.reason, LowSpeedGate::Conflict);
  g.directionalTick(3200000000LL, 0.);
  EXPECT_FALSE(g.directionalActive(3200000000LL));
}

TEST(RearConstraint, DelayedScanRebuildsGate)
{
  Estimate e;
  e.P = initialCovariance();
  e.x.stamp_ns = 1000000000LL;
  ImuSample held;
  held.stamp_ns = e.x.stamp_ns;
  held.force = {0, .04, 9.80665};
  DelayedReplay a(e, held, {}, {1.465, .172, .0403}, {}, {}, Eigen::Matrix3d::Identity());
  auto b = a, legacy = a;
  a.configureRearModel(DelayedReplay::RearModel::DirectionalContact);
  b.configureRearModel(DelayedReplay::RearModel::DirectionalContact);
  a.configureDirectionalMap(true);
  b.configureDirectionalMap(true);
  for (int j = 1; j <= 120; ++j) {
    const auto t = 1000000000LL + j * 10000000LL;
    held.stamp_ns = t;
    WheelVelocityMeasurement wheel{0., .01, t, true};
    for (auto* r : {&a, &b, &legacy}) {
      ASSERT_TRUE(r->ingest({t, uint64_t(3*j), held}).accepted);
      ASSERT_TRUE(r->ingest({t, uint64_t(3*j+1), wheel}).accepted);
    }
    if (j % 5 == 0) {
      LidarPoseMeasurement z;
      z.p_base = {-1.465, -.172, -.0403};
      z.stamp_ns = t;
      ASSERT_TRUE(a.ingest({t, uint64_t(3*j+2), z}).accepted);
      ASSERT_TRUE(legacy.ingest({t, uint64_t(3*j+2), z}).accepted);
    }
    if (j > 5 && j % 5 == 2) {
      LidarPoseMeasurement z;
      z.p_base = {-1.465, -.172, -.0403};
      z.stamp_ns = t-20000000LL;
      ASSERT_TRUE(b.ingest({z.stamp_ns, uint64_t(3*(j-2)+2), z}).accepted);
    }
  }
  LidarPoseMeasurement z;
  z.p_base = {-1.465, -.172, -.0403};
  z.stamp_ns = held.stamp_ns;
  ASSERT_TRUE(b.ingest({z.stamp_ns, 362, z}).accepted);
  EXPECT_GT(a.rearStatus().applied, 0u);
  EXPECT_EQ(legacy.rearStatus().applied, 0u);
  EXPECT_EQ(a.rearStatus().applied, b.rearStatus().applied);
  EXPECT_LT((a.current().P - b.current().P).norm(), 1e-10);
  EXPECT_LT((a.current().x.v - b.current().x.v).norm(), 1e-10);
}

TEST(DirectionalContact, FastStepIsIdenticalAndLateInsertionIsDeterministic)
{
  for (double speed : {2., 40.}) {
    Estimate e;
    e.x.stamp_ns = 1000000000;
    e.x.v << speed, .02, 0.;
    ImuSample u;
    u.stamp_ns = e.x.stamp_ns;
    u.force.z() = 9.80665;
    const Eigen::Vector3d z = Eigen::Vector3d::Zero();
    auto make = [&] {
      return DelayedReplay(e, u, ImuNoise{}, z, z, z, Eigen::Matrix3d::Identity());
    };
    auto a = make(), b = make(), ref = make();
    a.configureRearModel(DelayedReplay::RearModel::DirectionalContact);
    b.configureRearModel(DelayedReplay::RearModel::DirectionalContact);
    for (int i = 1; i <= 40; ++i) {
      u.stamp_ns += 10000000;
      WheelVelocityMeasurement wheel;
      wheel.stamp_ns = u.stamp_ns;
      wheel.speed_m_s = speed;
      wheel.variance = .01;
      wheel.valid = true;
      const SensorEvent imu{u.stamp_ns, uint64_t(i * 2), u};
      const SensorEvent w{u.stamp_ns, uint64_t(i * 2 + 1), wheel};
      ASSERT_TRUE(a.ingest(imu).accepted);
      ASSERT_TRUE(a.ingest(w).update.accepted);
      ASSERT_TRUE(b.ingest(w).accepted);
      ASSERT_TRUE(b.ingest(imu).accepted);
      ref.ingest(imu);
      ref.ingest(w);
    }
    EXPECT_TRUE(a.current().P.isApprox(b.current().P, 1e-12));
    EXPECT_TRUE(a.current().x.v.isApprox(b.current().x.v, 1e-12));
    EXPECT_EQ(a.rearStatus().applied > 0, speed <= 8.);
    if (speed > 8.) {
      EXPECT_TRUE(a.current().P.isApprox(ref.current().P, 0.));
      EXPECT_TRUE(a.current().x.v.isApprox(ref.current().x.v, 0.));
    } else {
      EXPECT_LT(a.current().x.v.y(), ref.current().x.v.y());
    }
  }
}

TEST(VelocityInputManager, OpticalSelectionAloneCannotRetirePendingWheel)
{
  for (bool accepted : {false, true}) {
    VelocityInputManager manager;
    OpticalVelocityMeasurement z;
    z.stamp_ns = 1000000000;
    z.xy.x() = .99;
    manager.ingestOptical(z);
    WheelVelocityMeasurement w;
    w.stamp_ns = z.stamp_ns + 1000000;
    EXPECT_TRUE(manager.ingestWheel(w, z.xy.x()).events.empty());
    z.stamp_ns += 2000000;
    z.xy.x() = 1.01;
    z.use_y = false;
    auto selected = manager.ingestOptical(z);
    ASSERT_EQ(selected.events.size(), 1u);
    EXPECT_FALSE(std::get<OpticalVelocityMeasurement>(selected.events.front()).use_y);
    if (accepted) manager.confirmOpticalX(z);
    auto drained = manager.drain(w.stamp_ns + manager.kWindowNs, true, true);
    ASSERT_EQ(drained.events.size(), accepted ? 1u : 2u);
    // A pending wheel dispatch must leave the earlier X fallback available until
    // the estimator knows whether that wheel actually fused.
    EXPECT_EQ(std::holds_alternative<WheelVelocityMeasurement>(drained.events.front()), !accepted);
    EXPECT_TRUE(std::holds_alternative<OpticalVelocityMeasurement>(drained.events.back()));
    manager.reset();
    z.use_x = false;
    z.use_y = true;
    z.xy.x() = -3.;
    EXPECT_EQ(manager.ingestOptical(z).events.size(), 1u);
    EXPECT_TRUE(manager.drain(z.stamp_ns + manager.kWindowNs, true, true).events.empty());
  }
}

TEST(StateEstimator, RejectedOpticalDoesNotRefreshCachedMotion)
{
  const auto zero = Eigen::Vector3d::Zero();
  const auto identity = Eigen::Matrix3d::Identity();
  StateEstimator estimator({}, {}, zero, zero, zero, identity);
  ASSERT_TRUE(estimator.acceptInitialPose(zero, identity, 0));
  ImuSample imu;
  imu.stamp_ns = 1000000000;
  imu.force.z() = 9.80665;
  auto advance = [&] {
    auto selection = estimator.selectImuSource(imu, true);
    ASSERT_EQ(selection.samples.size(), 1u);
    estimator.processSelectedImu(selection.samples.front());
  };
  advance();
  OpticalVelocityMeasurement z;
  z.status_good = true;
  z.variance_x = .13;
  z.variance_y = .52;
  z.stamp_ns = imu.stamp_ns + 5000000;
  ASSERT_TRUE(estimator.submit({z.stamp_ns, estimator.nextEventId(), z}, "KISTLER").accepted);
  const auto first = estimator.rawMotion(z.stamp_ns);
  ASSERT_TRUE(first.velocity_valid);
  EXPECT_DOUBLE_EQ(first.variance.x(), .13);
  EXPECT_DOUBLE_EQ(first.variance.y(), .52);
  EXPECT_EQ(estimator.fusion().velocity_receive, z.received);
  z.xy << 80., 80.;
  for (int i = 0; i < 12; ++i) {
    imu.stamp_ns += 10000000;
    advance();
    z.stamp_ns = imu.stamp_ns;
    estimator.processOptical(z);
  }
  EXPECT_FALSE(estimator.rawMotion(imu.stamp_ns).velocity_valid);
}

TEST(Replay, OpticalHeaderPermitsDisjointRowsOnly)
{
  const auto zero = Eigen::Vector3d::Zero();
  for (bool split_first : {true, false}) {
    StateEstimator e({}, {}, zero, zero, zero, Eigen::Matrix3d::Identity());
    initStationaryEstimator(e);
    OpticalVelocityMeasurement k;
    k.stamp_ns = 2005000000;
    k.status_good = true;
    const auto submit = [&] { return e.submit({k.stamp_ns, e.nextEventId(), k}, "KISTLER"); };
    k.use_y = !split_first;
    ASSERT_TRUE(submit().accepted);
    if (split_first) {
      k.use_x = false;
      k.use_y = true;
      ASSERT_TRUE(submit().accepted);
    }
    k.use_x = true;
    k.use_y = split_first;
    EXPECT_FALSE(submit().accepted);
  }
}

TEST(StateEstimator, OpticalOwnsExactHeaderAndWheelRemainsReplayable)
{
  const auto zero = Eigen::Vector3d::Zero();
  for (bool wheel_first : {true, false}) {
    StateEstimator e({}, {}, zero, zero, zero, Eigen::Matrix3d::Identity());
    initStationaryEstimator(e);
    OpticalVelocityMeasurement k;
    WheelVelocityMeasurement w;
    k.status_good = w.valid = true;
    k.stamp_ns = w.stamp_ns = 2005000000;
    k.xy.x() = w.speed_m_s = 1.1;
    if (wheel_first) {
      e.processWheel(w);
      ASSERT_TRUE(e.fusion().have_velocity);
    }
    e.processOptical(k);
    if (!wheel_first) {
      const auto wheel = e.processWheel(w);
      ASSERT_EQ(wheel.reports.size(), 1u);
      ASSERT_EQ(wheel.reports[0].completed.size(), 1u);
      EXPECT_EQ(wheel.reports[0].completed[0].result.reason, "VELOCITY_X_ALREADY_FUSED");
    }
    EXPECT_TRUE(e.fusion().have_velocity);
    EXPECT_TRUE(e.fusion().have_lateral);
    EXPECT_FALSE(e.fusion().velocity_from_wheel);
  }
}

TEST(RearConstraint, DirectionalGateDoesNotRequireScan)
{
  LowSpeedGate gate;
  for (int64_t t = 1000000000; t <= 1300000000; t += 10000000) {
    gate.longitudinal(t, 0.);
    gate.directionalTick(t, 0.);
    const bool due = gate.priorDue(t);
    EXPECT_EQ(due, t == 1260000000);
    if (due) gate.last = t;
  }
  gate.lateral(1310000000, .6);
  gate.directionalTick(1310000000, 0.);
  EXPECT_FALSE(gate.priorDue(1310000000));
  EXPECT_EQ(gate.ready, 0);
}


TEST(VelocityInputManager, RejectedOrDeferredWheelDoesNotEraseOpticalFallback)
{
  for (bool committed : {false,true}) {
    VelocityInputManager manager;
    OpticalVelocityMeasurement k; k.stamp_ns=1000000000; k.xy.x()=.5; k.status_good=true;
    WheelVelocityMeasurement w; w.stamp_ns=k.stamp_ns+10000000; w.valid=true;
    ASSERT_EQ(manager.ingestOptical(k).events.size(),1u);
    ASSERT_EQ(manager.ingestWheel(w, std::nullopt).events.size(),1u);
    if (committed) manager.confirmWheelX(w.stamp_ns);
    auto d=manager.drain(k.stamp_ns+manager.kWindowNs,true,true);
    ASSERT_EQ(d.events.size(),committed?0u:1u);
    if (!committed) { EXPECT_TRUE(std::get<OpticalVelocityMeasurement>(d.events[0]).use_x); }
  }
}

TEST(VelocityInputManager, RevokedWheelReleasesStillPendingOpticalFallback)
{
  VelocityInputManager manager;
  OpticalVelocityMeasurement k; k.stamp_ns=1000000000; k.xy.x()=.5;
  WheelVelocityMeasurement w; w.stamp_ns=k.stamp_ns+10000000;
  manager.ingestOptical(k);manager.ingestWheel(w, std::nullopt);
  manager.confirmWheelX(w.stamp_ns);
  manager.reviseWheelX(w.stamp_ns,false);
  const auto d=manager.drain(k.stamp_ns+manager.kWindowNs,true,true);
  ASSERT_EQ(d.events.size(),1u);
  EXPECT_TRUE(std::get<OpticalVelocityMeasurement>(d.events[0]).use_x);
}

TEST(StateEstimator, SameHeaderWheelOwnershipFollowsFinalReplay)
{
  for(bool wheel_first : {false,true}) for(bool reject_wheel : {false,true}) {
    const auto zero=Eigen::Vector3d::Zero();
    StateEstimator e({}, {}, zero, zero, zero, Eigen::Matrix3d::Identity());
    initStationaryEstimator(e);
    OpticalVelocityMeasurement k; WheelVelocityMeasurement w;
    k.status_good=w.valid=true;
    k.stamp_ns=w.stamp_ns=2005000000;
    k.xy<<1.1,.1; w.speed_m_s=reject_wheel?80.:1.1;
    // Force the two observations through the replay entry directly, as occurs
    // when both are selected before IMU coverage and retried by the queue.
    auto a=e.submit({k.stamp_ns,e.nextEventId(),wheel_first?EventData(w):EventData(k)},wheel_first?"WHEEL":"KISTLER");
    auto b=e.submit({k.stamp_ns,e.nextEventId(),wheel_first?EventData(k):EventData(w)},wheel_first?"KISTLER":"WHEEL");
    ASSERT_EQ(a.completed.size(),1u);ASSERT_EQ(b.completed.size(),1u);
    auto axesA = a.completed[0].result.update.fused_velocity_axes;
    for (const auto& revision : b.completed[0].result.revised_decisions) {
      if (revision.id == a.completed[0].event.id) axesA = revision.fused_velocity_axes;
    }
    const auto axesB=b.completed[0].result.update.fused_velocity_axes;
    EXPECT_EQ(axesA & axesB,0u);
    EXPECT_EQ(axesA | axesB,3u);
    EXPECT_FALSE(e.fusion().velocity_from_wheel);
    EXPECT_TRUE(e.fusion().have_lateral);
  }
}

TEST(StateEstimator, BothVelocitySourcesDeferredThenRetryOwnDistinctRows)
{
  for(bool wheel_first : {false,true}) for(bool reject_wheel : {false,true}) {
    const auto zero=Eigen::Vector3d::Zero();
    StateEstimator e({}, {}, zero, zero, zero, Eigen::Matrix3d::Identity());
    initStationaryEstimator(e);
    OpticalVelocityMeasurement k; WheelVelocityMeasurement w;
    k.status_good=w.valid=true;k.stamp_ns=w.stamp_ns=2100000000;
    k.xy<<1.1,.1; w.speed_m_s=reject_wheel?80.:1.1;
    auto a=e.submit({k.stamp_ns,e.nextEventId(),wheel_first?EventData(w):EventData(k)},wheel_first?"WHEEL":"KISTLER");
    auto b=e.submit({k.stamp_ns,e.nextEventId(),wheel_first?EventData(k):EventData(w)},wheel_first?"KISTLER":"WHEEL");
    ASSERT_FALSE(a.accepted);ASSERT_FALSE(b.accepted);
    EXPECT_EQ(b.pending_count,2u);
    std::vector<uint8_t> rows;
    uint64_t first_id = 0;
    for(int i=1;i<=12;++i){
      ImuSample imu;imu.stamp_ns=2000000000+i*10000000LL;imu.force.z()=9.80665;
      e.processSelectedImu(imu);
      auto retried=e.retryDeferredAfterImu();
      for (const auto& c : retried.completed) {
        if (c.source != "WHEEL" && c.source != "KISTLER") continue;
        for (const auto& revision : c.result.revised_decisions) {
          if (revision.id == first_id) rows.front() = revision.fused_velocity_axes;
        }
        if (rows.empty()) first_id = c.event.id;
        rows.push_back(c.result.update.fused_velocity_axes);
      }
    }
    ASSERT_EQ(rows.size(),2u);
    EXPECT_EQ(rows[0]&rows[1],0u);
    EXPECT_EQ(rows[0]|rows[1],3u);
    EXPECT_FALSE(e.fusion().velocity_from_wheel);
    EXPECT_TRUE(e.fusion().have_lateral);
  }
}

namespace {
const Eigen::Vector3d lever(1.465,-.172,.353);
Estimate initial()
{
  Estimate e;
  e.x.stamp_ns = 1000000000;
  e.x.R = so3Exp({.13,-.24,.64});
  e.x.v << .1,.03,.01;
  e.P = initialCovariance();
  return e;
}
ImuSample sample()
{
  ImuSample u;
  u.stamp_ns = initial().x.stamp_ns;
  u.force = -initial().x.R.transpose()*ImuNoise{}.gravity_map_m_s2;
  u.omega << .02,-.03,.01;
  return u;
}
Vector15 diff(const EskfState& a,const EskfState& b)
{
  Vector15 x;
  x << a.p-b.p,a.v-b.v,so3Log(b.R.transpose()*a.R),a.bg-b.bg,a.ba-b.ba;
  return x;
}
TEST(DelayedReplay, OffGridWheelPreservesFreeMotionAndReset)
{
  auto e=initial();
  auto u=sample();
  DelayedReplay a(e,u,{},lever,{},{},Eigen::Matrix3d::Identity());
  auto b=a;
  WheelVelocityMeasurement w;
  w.valid=true;
  w.stamp_ns=1025000000;
  for(int i=1;i<=9;++i){
    u.stamp_ns+=10000000;
    if(i==3) { ASSERT_TRUE(a.ingest({w.stamp_ns,99,w}).accepted); }
    ASSERT_TRUE(a.ingest({u.stamp_ns,uint64_t(i),u}).accepted);
    ASSERT_TRUE(b.ingest({u.stamp_ns,uint64_t(i),u}).accepted);
    if(i==2) EXPECT_LT((a.current().x.v-e.x.v).norm(), .001);
  }
  ASSERT_TRUE(b.ingest({w.stamp_ns,99,w}).accepted);
  EXPECT_LT(diff(a.current().x,b.current().x).norm(),1e-12);
  EXPECT_LT((a.current().P-b.current().P).norm(),1e-12);
  Estimate past;
  EXPECT_TRUE(b.at(1035000000,past));
  EXPECT_TRUE(validCovariance(past.P));
  u.stamp_ns+=100000000;
  EXPECT_FALSE(b.ingest({u.stamp_ns,109,u}).accepted);
  b.reset(e,sample());
  EXPECT_EQ(b.current().x.stamp_ns,e.x.stamp_ns);
}
}

TEST(StateEstimator, DisableOpticalImmediatelyReleasesWheel)
{
  const auto zero = Eigen::Vector3d::Zero();
  StateEstimator e({}, {}, zero, zero, zero, Eigen::Matrix3d::Identity());
  initStationaryEstimator(e);
  OpticalVelocityMeasurement k;
  k.status_good = true;
  k.stamp_ns = 2005000000;
  k.xy << 1.1, .1;
  e.processOptical(k);
  ASSERT_TRUE(e.fusion().have_velocity);
  auto modes = e.modes();
  modes.use_kistler = false;
  std::string reason;
  const auto before = e.current();
  ASSERT_TRUE(e.setModes(modes, reason));
  EXPECT_EQ(e.current().P, before.P);
  EXPECT_EQ(e.current().x.v, before.x.v);
  EXPECT_FALSE(e.rawMotion(k.stamp_ns).velocity_valid);
  WheelVelocityMeasurement w{.8, .01, k.stamp_ns + 1000000, true};
  EXPECT_FALSE(e.processWheel(w).wheel_suppressed_by_kistler);
  EXPECT_TRUE(e.fusion().velocity_from_wheel);
  EXPECT_FALSE(e.fusion().have_lateral);
}

TEST(StateEstimator, EqualHeaderIsIndependentOfArrival)
{
  Estimate first;
  for (bool wheel_first : {false, true}) {
    const auto zero = Eigen::Vector3d::Zero();
    StateEstimator e({}, {}, zero, zero, zero, Eigen::Matrix3d::Identity());
    initStationaryEstimator(e);
    OpticalVelocityMeasurement k;
    k.status_good = true;
    k.stamp_ns = 2005000000;
    k.xy << 1.1, .1;
    WheelVelocityMeasurement w{.8, .01, k.stamp_ns, true};
    if (wheel_first) e.processWheel(w);
    e.processOptical(k);
    if (!wheel_first) e.processWheel(w);
    EXPECT_FALSE(e.fusion().velocity_from_wheel);
    if (!wheel_first) first = e.current();
    else {
      EXPECT_EQ(e.current().x.v, first.x.v);
      EXPECT_EQ(e.current().x.p, first.x.p);
      EXPECT_EQ(e.current().P, first.P);
    }
  }
}

TEST(StateEstimator, DelayedWheelUsesOnlyPrecedingOpticalEvidence)
{
  const auto zero = Eigen::Vector3d::Zero();
  for (bool previous : {false, true}) {
    StateEstimator e({}, {}, zero, zero, zero, Eigen::Matrix3d::Identity());
    initStationaryEstimator(e);
    OpticalVelocityMeasurement k;
    k.status_good = true;
    k.xy << 1.1, .1;
    k.stamp_ns = 2001000000;
    if (previous) e.processOptical(k);
    k.stamp_ns = 2011000000;
    e.processOptical(k);
    WheelVelocityMeasurement w{.8, .01, 2005000000, true};
    EXPECT_EQ(e.processWheel(w).wheel_suppressed_by_kistler, previous);
  }
}

TEST(VelocityInputManager, LowSpeedCandidateReleasesOpticalPrefixDuringBraking)
{
  for (bool low_precedes_wheel : {false, true}) {
    VelocityInputManager m;
    OpticalVelocityMeasurement k;
    k.status_good = true;
    k.use_x = true;
    k.use_y = false;
    k.xy.x() = 1.08;
    k.stamp_ns = 1000000000;
    ASSERT_EQ(m.ingestOptical(k).events.size(), 1u);
    const auto prefix = k.stamp_ns;
    k.xy.x() = .85;
    k.stamp_ns = prefix + (low_precedes_wheel ? 10000000 : 30000000);
    EXPECT_TRUE(m.ingestOptical(k).events.empty());
    WheelVelocityMeasurement w{.744,.01,prefix+20000000,true};
    const auto r = m.ingestWheel(w, 1.08, prefix);
    EXPECT_EQ(r.wheel_suppressed_by_kistler, !low_precedes_wheel);
    if (low_precedes_wheel) {
      k.stamp_ns = prefix+30000000;
      k.xy.x() = .62;
      const auto next = m.ingestOptical(k);
      ASSERT_EQ(next.events.size(), 1u);
      ASSERT_TRUE(std::holds_alternative<WheelVelocityMeasurement>(next.events.front()));
      EXPECT_EQ(std::get<WheelVelocityMeasurement>(next.events.front()).stamp_ns,w.stamp_ns);
    }
  }
}

TEST(StateEstimator, BrakingWithSingleWheelIsIndependentOfArrival)
{
  Estimate reference;
  for (bool wheel_first : {false, true}) {
    const auto zero = Eigen::Vector3d::Zero();
    StateEstimator e({}, {}, zero, zero, zero, Eigen::Matrix3d::Identity());
    initStationaryEstimator(e);
    OpticalVelocityMeasurement k;
    k.status_good = true;
    k.variance_x = k.variance_y = .26;
    k.xy << 1.1, .1;
    k.stamp_ns = 2010000000;
    e.processOptical(k);
    ASSERT_TRUE(e.fusion().have_velocity);
    k.stamp_ns = 2020000000;
    k.xy.x() = .85;
    WheelVelocityMeasurement w{.744, .01, k.stamp_ns, true};
    if (wheel_first) e.processWheel(w);
    e.processOptical(k);
    if (!wheel_first) e.processWheel(w);
    for (int64_t t = 2010000000; t <= 2160000000; t += 10000000) {
      ImuSample imu;
      imu.stamp_ns = t;
      imu.force.z() = 9.80665;
      ASSERT_TRUE(e.processSelectedImu(imu).processed);
      e.retryDeferredAfterImu();
      e.drainVelocity(t);
    }
    EXPECT_TRUE(e.fusion().velocity_from_wheel);
    if (!wheel_first) {
      reference = e.current();
    } else {
      EXPECT_EQ(reference.x.v, e.current().x.v);
      EXPECT_EQ(reference.x.p, e.current().x.p);
      EXPECT_EQ(reference.P, e.current().P);
    }
  }
}

TEST(StateEstimator, CompatibilityTwistUsesOnlyAcceptedPrefix)
{
  const auto zero = Eigen::Vector3d::Zero();
  StateEstimator e({}, {}, zero, zero, zero, Eigen::Matrix3d::Identity());
  initStationaryEstimator(e);
  OpticalVelocityMeasurement k;
  k.status_good = true;
  k.xy << 1.1, .1;
  k.stamp_ns = 2010000000;
  k.variance_x = .26;
  e.processOptical(k);
  EXPECT_FALSE(e.rawMotion(2005000000).velocity_valid);
  const auto first = e.rawMotion(k.stamp_ns);
  ASSERT_TRUE(first.velocity_valid);
  k.stamp_ns = 2020000000;
  k.xy << 1.2, .2;
  k.variance_x = .14;
  e.processOptical(k);
  ASSERT_EQ(e.fusion().velocity_stamp_ns, k.stamp_ns);
  const auto past = e.rawMotion(2015000000);
  ASSERT_TRUE(past.velocity_valid);
  EXPECT_EQ(past.velocity, first.velocity);
  EXPECT_EQ(past.variance, first.variance);
  EXPECT_TRUE(e.rawMotion(2120000000).velocity_valid);
  EXPECT_FALSE(e.rawMotion(2120000001).velocity_valid);
}

TEST(StateEstimator, LidarModeCycleRetiresPendingAndLiveEvidenceOnly)
{
  const auto zero = Eigen::Vector3d::Zero();
  StateEstimator e({}, {}, zero, zero, zero, Eigen::Matrix3d::Identity());
  initStationaryEstimator(e);
  auto pose = [&](int64_t t) { e.submit({t, e.nextEventId(), poseAt(t, 0.)}, "LIDAR"); };
  pose(2010000000);
  ASSERT_EQ(e.fusion().lidar_stamp_ns, 2010000000);
  pose(2150000000);
  const auto before = e.current();
  auto modes = e.modes();
  std::string reason;
  modes.use_lidar_pose = false;
  ASSERT_TRUE(e.setModes(modes, reason));
  modes.use_lidar_pose = true;
  ASSERT_TRUE(e.setModes(modes, reason));
  EXPECT_EQ(e.current().P, before.P);
  EXPECT_EQ(e.current().x.p, before.x.p);
  EXPECT_NE(e.trackingState(2010000000, true, 10000000, 0., 0.), TrackingState::TRACKING);
  for (int64_t t = 2010000000; t <= 2160000000; t += 10000000) {
    ImuSample imu;
    imu.stamp_ns = t;
    imu.force.z() = 9.80665;
    ASSERT_TRUE(e.processSelectedImu(imu).processed);
    e.retryDeferredAfterImu();
  }
  EXPECT_EQ(e.fusion().lidar_stamp_ns, 0);
  pose(2160000000);
  EXPECT_EQ(e.fusion().lidar_stamp_ns, 2160000000);
}
