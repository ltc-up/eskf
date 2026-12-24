#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <vector>

#include "eskf_localizer/estimation/delayed_replay.hpp"
#include "eskf_localizer/estimation/stationary_detection.hpp"
#include "eskf_localizer/measurements/stationary_constraint.hpp"

using namespace eskf_localizer;

namespace {
StationaryConfig enabledConfig()
{
  StationaryConfig c;
  c.enabled = true;
  return c;
}

ImuSample stillImu(int64_t stamp_ns)
{
  ImuSample s;
  s.stamp_ns = stamp_ns;
  s.force = Eigen::Vector3d(0.0, 0.0, 9.80665);
  return s;
}

void feedStill(StationaryDetector& d,
               const StationaryConfig& c,
               int64_t t,
               double wheel_speed = 0.0,
               double kistler_speed = 0.0)
{
  d.observeImu(stillImu(t), c);
  d.observeWheel(t, wheel_speed, true, true, c);
  d.observeKistler(t, true, kistler_speed, c);
  d.evaluate(t, c, 9.80665);
}

int64_t makeStatic(StationaryDetector& d, const StationaryConfig& c, bool with_lidar = false)
{
  int64_t t = 0;
  for (int i = 0; i <= 20; ++i, t += 50000000LL) {
    if (with_lidar) {
      const double jitter = (i % 2 == 0) ? 0.01 : -0.01;
      d.observeLidarAccepted(t, Eigen::Vector2d(10.0 + jitter, -5.0 - jitter), c);
    }
    feedStill(d, c, t);
  }
  EXPECT_EQ(d.state(), StationaryState::INERTIALLY_STATIC);
  return t - 50000000LL;
}

Estimate replayEstimate(int64_t stamp_ns)
{
  Estimate e;
  e.x.stamp_ns = stamp_ns;
  e.P = Eigen::Matrix<double, 15, 15>::Identity();
  return e;
}

ImuSample replayStill(int64_t stamp_ns)
{
  ImuSample s;
  s.stamp_ns = stamp_ns;
  s.force = Eigen::Vector3d(0.0, 0.0, 9.80665);
  return s;
}
} // namespace

TEST(Stationary, DefaultDisabledStaysMoving)
{
  StationaryConfig c;
  EXPECT_FALSE(c.enabled);
  StationaryDetector d;
  d.observeImu(stillImu(100000000LL), c);
  d.evaluate(100000000LL, c, 9.80665);
  EXPECT_EQ(d.state(), StationaryState::MOVING);
  EXPECT_FALSE(d.zuptActive());
}

TEST(Stationary, ConservativeEnterFastExitAndTwoPhase)
{
  const auto c = enabledConfig();
  StationaryDetector d;
  const double g = 9.80665;

  // Wheel zero alone is insufficient.
  d.observeImu(stillImu(0LL), c);
  d.observeWheel(0LL, 0.0, true, true, c);
  d.evaluate(0LL, c, g);
  EXPECT_EQ(d.state(), StationaryState::MOVING);

  // Kistler + wheel confirm after candidate persistence.
  d.observeKistler(0LL, true, 0.0, c);
  d.observeImu(stillImu(0LL), c);
  d.observeWheel(0LL, 0.0, true, true, c);
  d.evaluate(0LL, c, g);
  EXPECT_EQ(d.state(), StationaryState::STOP_CANDIDATE);
  d.observeImu(stillImu(250000000LL), c);
  d.observeWheel(250000000LL, 0.0, true, true, c);
  d.observeKistler(250000000LL, true, 0.0, c);
  d.evaluate(250000000LL, c, g);
  EXPECT_EQ(d.state(), StationaryState::TRANSLATION_STOPPED);
  EXPECT_TRUE(d.zuptActive());

  // Hysteresis: static quiet must persist before D2.
  d.observeImu(stillImu(500000000LL), c);
  d.observeWheel(500000000LL, 0.0, true, true, c);
  d.observeKistler(500000000LL, true, 0.0, c);
  d.evaluate(500000000LL, c, g);
  EXPECT_EQ(d.state(), StationaryState::TRANSLATION_STOPPED);
  d.observeImu(stillImu(750000000LL), c);
  d.observeWheel(750000000LL, 0.0, true, true, c);
  d.observeKistler(750000000LL, true, 0.0, c);
  d.evaluate(750000000LL, c, g);
  EXPECT_EQ(d.state(), StationaryState::TRANSLATION_STOPPED);
  EXPECT_FALSE(d.staticUpdateActive());

  // Static-quiet persistence reaches the configured 500 ms enter delay.
  d.observeImu(stillImu(1000000000LL), c);
  d.observeWheel(1000000000LL, 0.0, true, true, c);
  d.observeKistler(1000000000LL, true, 0.0, c);
  d.evaluate(1000000000LL, c, g);
  EXPECT_EQ(d.state(), StationaryState::INERTIALLY_STATIC);
  EXPECT_TRUE(d.staticUpdateActive());

  // Any fresh strong motion exits immediately.
  d.observeKistler(1010000000LL, true, 1.0, c);
  d.observeImu(stillImu(1010000000LL), c);
  d.evaluate(1010000000LL, c, g);
  EXPECT_EQ(d.state(), StationaryState::MOVING);
  EXPECT_FALSE(d.zuptActive());
}

TEST(Stationary, InvalidKistlerAndStuckWheelDoNotTriggerStop)
{
  const auto c = enabledConfig();
  StationaryDetector d;
  const double g = 9.80665;
  d.observeImu(stillImu(0LL), c);
  d.observeWheel(0LL, 0.0, true, true, c);
  d.observeKistler(0LL, false, 0.0, c);
  d.evaluate(0LL, c, g);
  EXPECT_EQ(d.state(), StationaryState::MOVING);
}

TEST(Stationary, WindowedLidarRejectsFrameJitterButDetectsRealMotion)
{
  const auto c = enabledConfig();
  StationaryDetector d;
  const double g = 9.80665;
  const Eigen::Vector2d origin(100.0, 20.0);
  int64_t t = 0;
  for (int i = 0; i < 16; ++i, t += 50000000LL) {
    d.observeImu(stillImu(t), c);
    d.observeWheel(t, 0.0, true, true, c);
    const double jitter = (i % 2 == 0) ? 0.02 : -0.02;
    d.observeLidarAccepted(t, origin + Eigen::Vector2d(jitter, -jitter), c);
    d.evaluate(t, c, g);
  }
  EXPECT_EQ(d.state(), StationaryState::TRANSLATION_STOPPED);

  // Real 1 m/s displacement over the window must exit even if wheel is stuck zero.
  Eigen::Vector2d p = origin;
  for (int i = 0; i < 16; ++i, t += 50000000LL) {
    p.x() += 0.05;
    d.observeImu(stillImu(t), c);
    d.observeWheel(t, 0.0, true, true, c);
    d.observeLidarAccepted(t, p, c);
    d.evaluate(t, c, g);
  }
  EXPECT_EQ(d.state(), StationaryState::MOVING);
  EXPECT_FALSE(d.zuptActive());
}

TEST(Stationary, ZuptAndInertialJacobiansMatchFiniteDifference)
{
  EskfState x;
  x.R = so3Exp(Eigen::Vector3d(0.02, -0.03, 0.4));
  x.v = Eigen::Vector3d(0.2, -0.1, 0.0);
  x.bg = Eigen::Vector3d(0.001, -0.002, 0.003);
  x.ba = Eigen::Vector3d(0.01, -0.01, 0.02);
  const Eigen::Vector3d lever(1.465, 0.172, 0.0403);
  const Eigen::Vector3d omega(0.01, -0.02, 0.03);
  const StationaryConfig c = enabledConfig();
  ImuSample sample;
  sample.stamp_ns = 100LL;
  sample.omega = Eigen::Vector3d(0.01, -0.02, 0.03);
  sample.force = x.R.transpose() * (-ImuNoise{}.gravity_map_m_s2) + x.ba;
  const ImuNoise noise;

  const auto check = [&](const LinearizedObservation& o,
                         const std::function<Eigen::VectorXd(const EskfState&)>& h) {
    for (int col = 0; col < 15; ++col) {
      const double eps = col < 3 ? 1e-5 : 1e-6;
      Vector15 dp = Vector15::Zero(), dm = Vector15::Zero();
      dp[col] = eps;
      dm[col] = -eps;
      EskfState plus = x, minus = x;
      inject(plus, dp);
      inject(minus, dm);
      const Eigen::VectorXd numeric = (h(plus) - h(minus)) / (2.0 * eps);
      EXPECT_LT((numeric - o.H.col(col)).norm(), 2e-5)
          << "source=" << o.source << " column=" << col;
    }
  };

  const auto zupt = rearAxleHorizontalZupt(x, omega, lever, c);
  check(zupt, [&](const EskfState& s) {
    Eigen::VectorXd h(2);
    const Eigen::Vector3d vb = s.v - s.R * (omega - s.bg).cross(lever);
    h << vb.x(), vb.y();
    return h;
  });

  const auto stationary = stationaryInertialObservation(x, sample, noise, 0.01, c);
  check(stationary, [&](const EskfState& s) {
    Eigen::VectorXd h(6);
    h.head<3>() = sample.omega - s.bg;
    h.tail<3>() = s.R * (sample.force - s.ba) + noise.gravity_map_m_s2;
    return h;
  });
}

TEST(StationaryFaults, WheelStuckZeroWhileSlidingDoesNotLock)
{
  const auto c = enabledConfig();
  StationaryDetector d;
  int64_t t = 0;
  d.observeImu(stillImu(t), c);
  d.observeWheel(t, 0.0, true, true, c);
  d.observeKistler(t, true, 0.8, c);
  d.evaluate(t, c, 9.80665);
  EXPECT_EQ(d.state(), StationaryState::MOVING);

  // Wheel zero plus moving NDT with no Kistler is also rejected.
  StationaryDetector lidar_only;
  for (int i = 0; i < 20; ++i, t += 50000000LL) {
    lidar_only.observeImu(stillImu(t), c);
    lidar_only.observeWheel(t, 0.0, true, true, c);
    lidar_only.observeLidarAccepted(t, Eigen::Vector2d(0.05 * i, 0.0), c);
    lidar_only.evaluate(t, c, 9.80665);
  }
  EXPECT_EQ(lidar_only.state(), StationaryState::MOVING);
  EXPECT_FALSE(lidar_only.zuptActive());
}

TEST(StationaryFaults, ConstantLowSpeedWithQuietImuIsNotStopped)
{
  const auto c = enabledConfig();
  StationaryDetector d;
  int64_t t = 0;
  d.observeImu(stillImu(t), c);
  d.observeWheel(t, 0.6, true, true, c);
  d.observeKistler(t, true, 0.6, c);
  d.observeRadar(t, true, true, 0.6, c);
  d.evaluate(t, c, 9.80665);
  EXPECT_EQ(d.state(), StationaryState::MOVING);
  EXPECT_FALSE(d.zuptActive());
}

TEST(StationaryFaults, BrakePitchReboundBlocksStaticBiasLearning)
{
  const auto c = enabledConfig();
  StationaryDetector d;
  int64_t t = 0;
  feedStill(d, c, 0);
  feedStill(d, c, 250000000LL);
  EXPECT_EQ(d.state(), StationaryState::TRANSLATION_STOPPED);
  for (t = 300000000LL; t <= 1200000000LL; t += 50000000LL) {
    ImuSample imu = stillImu(t);
    imu.force.z() += 0.30; // pitch/vertical rebound above quiet gate, below exit
    d.observeImu(imu, c);
    d.observeWheel(t, 0.0, true, true, c);
    d.observeKistler(t, true, 0.0, c);
    d.evaluate(t, c, 9.80665);
    EXPECT_NE(d.state(), StationaryState::INERTIALLY_STATIC);
    EXPECT_FALSE(d.staticUpdateActive());
  }
  // Only after rebound settles for the full static-quiet delay may D2 enter.
  for (t = 1250000000LL; t <= 2300000000LL; t += 50000000LL) feedStill(d, c, t);
  EXPECT_EQ(d.state(), StationaryState::INERTIALLY_STATIC);
}

TEST(StationaryFaults, VibrationDuringStopLeavesStaticMode)
{
  const auto c = enabledConfig();
  StationaryDetector d;
  const int64_t t = makeStatic(d, c);
  ImuSample vibr = stillImu(t + 50000000LL);
  vibr.force.z() += 0.30;
  d.observeImu(vibr, c);
  d.observeWheel(t + 50000000LL, 0.0, true, true, c);
  d.observeKistler(t + 50000000LL, true, 0.0, c);
  d.evaluate(t + 50000000LL, c, 9.80665);
  EXPECT_FALSE(d.staticUpdateActive());
  EXPECT_FALSE(d.zuptActive());
}

TEST(StationaryFaults, SensorDropoutAndRadarLatencyNeverFillZero)
{
  StationaryConfig c = enabledConfig();
  StationaryDetector d;
  const int64_t t0 = 1000000000LL;
  d.observeImu(stillImu(t0), c);
  d.observeWheel(t0, 0.0, true, true, c);
  d.observeKistler(t0, false, 0.0, c);
  d.observeRadar(t0, true, true, 0.0, c);
  d.evaluate(t0, c, 9.80665);
  EXPECT_EQ(d.state(), StationaryState::MOVING);
  EXPECT_EQ(d.status(c).stop_sources, 1);

  // Radar latency: physical stamp t0 is not usable until t0 + 90 ms.
  d.observeImu(stillImu(t0 + 50000000LL), c);
  d.observeWheel(t0 + 50000000LL, 0.0, true, true, c);
  d.evaluate(t0 + 50000000LL, c, 9.80665);
  EXPECT_EQ(d.state(), StationaryState::MOVING);

  d.observeImu(stillImu(t0 + 90000000LL), c);
  d.observeWheel(t0 + 90000000LL, 0.0, true, true, c);
  d.evaluate(t0 + 90000000LL, c, 9.80665);
  EXPECT_EQ(d.state(), StationaryState::STOP_CANDIDATE);

  // Stale Wheel/Radar cannot keep a stop alive.
  d.observeImu(stillImu(t0 + 600000000LL), c);
  d.evaluate(t0 + 600000000LL, c, 9.80665);
  EXPECT_EQ(d.state(), StationaryState::MOVING);
}

TEST(StationaryFaults, RadarStaticConsensusCannotOverrideMotion)
{
  const auto c = enabledConfig();
  StationaryDetector d;
  bool ever_active = false;
  int64_t t = 0;
  for (int i = 0; i < 20; ++i, t += 50000000LL) {
    d.observeImu(stillImu(t), c);
    d.observeWheel(t, 0.0, true, true, c);
    d.observeRadar(t, true, true, 0.0, c);
    d.observeLidarAccepted(t, Eigen::Vector2d(0.05 * i, 0.0), c);
    d.evaluate(t, c, 9.80665);
    ever_active = ever_active || d.zuptActive();
  }
  EXPECT_FALSE(ever_active);
  EXPECT_EQ(d.state(), StationaryState::MOVING);
}

TEST(StationaryFaults, SuddenAccelerationExitsStaticImmediately)
{
  const auto c = enabledConfig();
  StationaryDetector d;
  int64_t t = makeStatic(d, c) + 50000000LL;
  d.observeImu(stillImu(t), c);
  d.observeWheel(t, 1.0, true, true, c);
  d.observeKistler(t, true, 1.0, c);
  d.evaluate(t, c, 9.80665);
  EXPECT_EQ(d.state(), StationaryState::MOVING);
  EXPECT_FALSE(d.staticUpdateActive());
  EXPECT_FALSE(d.zuptActive());
  for (int i = 0; i < 4; ++i) {
    t += 50000000LL;
    feedStill(d, c, t, 1.0, 1.0);
    EXPECT_EQ(d.state(), StationaryState::MOVING);
  }
}

TEST(StationaryFaults, ReverseCreepIsNotTreatedAsSignedStop)
{
  const auto c = enabledConfig();
  StationaryDetector d;
  int64_t t = makeStatic(d, c, true);
  t += 50000000LL;
  // Wheel is signed: reverse creep is a magnitude > enter_speed and must not
  // count as a stop vote just because the signed value is negative.
  d.observeLidarAccepted(t, Eigen::Vector2d(10.0, -5.0), c);
  d.observeImu(stillImu(t), c);
  d.observeWheel(t, -0.08, true, true, c);
  d.observeKistler(t, true, 0.08, c);
  d.evaluate(t, c, 9.80665);
  EXPECT_FALSE(d.staticUpdateActive());
  EXPECT_FALSE(d.zuptActive());

  d.observeImu(stillImu(t + 50000000LL), c);
  d.observeWheel(t + 50000000LL, -0.25, true, true, c);
  d.evaluate(t + 50000000LL, c, 9.80665);
  EXPECT_EQ(d.state(), StationaryState::MOVING);
}

TEST(StationaryFaults, LongStationaryThenRestartRecoversAndDoesNotRelock)
{
  const auto c = enabledConfig();
  StationaryDetector d;
  int64_t t = 1000000000LL;
  feedStill(d, c, t);
  for (int i = 0; i < 340; ++i, t += 50000000LL) feedStill(d, c, t);
  EXPECT_EQ(d.state(), StationaryState::INERTIALLY_STATIC);
  const uint64_t before = d.status(c).static_applied;
  feedStill(d, c, t, 0.8, 0.8);
  EXPECT_EQ(d.state(), StationaryState::MOVING);
  for (int i = 0; i < 40; ++i, t += 50000000LL) {
    feedStill(d, c, t, 0.8, 0.8);
    EXPECT_EQ(d.state(), StationaryState::MOVING);
    EXPECT_FALSE(d.zuptActive());
  }
  EXPECT_EQ(d.status(c).static_applied, before);
  // Re-entering requires fresh persistent candidate evidence.
  feedStill(d, c, t, 0.0, 0.0);
  EXPECT_EQ(d.state(), StationaryState::STOP_CANDIDATE);
}

TEST(StationaryFaults, ImuSwitchGapInvalidatesStopUntilRequalified)
{
  const auto c = enabledConfig();
  StationaryDetector d;
  int64_t t = makeStatic(d, c) + 50000000LL;
  const int64_t stale = t + 200000000LL;
  d.observeWheel(stale, 0.0, true, true, c);
  d.observeKistler(stale, true, 0.0, c);
  d.evaluate(stale, c, 9.80665); // TS is stale by 150 ms > 50 ms
  EXPECT_FALSE(d.status(c).imu_fresh);
  EXPECT_FALSE(d.zuptActive());
  EXPECT_FALSE(d.staticUpdateActive());

  t = stale;
  for (int i = 0; i < 22; ++i, t += 50000000LL) feedStill(d, c, t);
  EXPECT_EQ(d.state(), StationaryState::INERTIALLY_STATIC);
}

TEST(StationaryFaults, NdtAbsoluteOffsetAndAbnormalJumpDuringStop)
{
  const auto c = enabledConfig();
  StationaryDetector d;
  const Eigen::Vector2d offset(1000.0, -500.0);
  int64_t t = 0;
  for (int i = 0; i < 15; ++i, t += 50000000LL) {
    const double jitter = (i % 2 == 0) ? 0.01 : -0.01;
    d.observeLidarAccepted(t, offset + Eigen::Vector2d(jitter, -jitter), c);
    d.observeImu(stillImu(t), c);
    d.observeWheel(t, 0.0, true, true, c);
    d.evaluate(t, c, 9.80665);
  }
  EXPECT_EQ(d.state(), StationaryState::TRANSLATION_STOPPED);

  // A 0.5 m single-scan jump is nonphysical motion evidence and withdraws ZUPT.
  t += 50000000LL;
  d.observeLidarAccepted(t, offset + Eigen::Vector2d(0.5, 0.0), c);
  d.observeImu(stillImu(t), c);
  d.observeWheel(t, 0.0, true, true, c);
  d.evaluate(t, c, 9.80665);
  EXPECT_EQ(d.state(), StationaryState::MOVING);
  EXPECT_FALSE(d.zuptActive());

  // Stable new absolute coordinate re-enters only after window + enter delay.
  const Eigen::Vector2d moved = offset + Eigen::Vector2d(0.5, 0.0);
  for (int i = 0; i < 40; ++i, t += 50000000LL) {
    const double jitter = (i % 2 == 0) ? 0.01 : -0.01;
    d.observeLidarAccepted(t, moved + Eigen::Vector2d(jitter, -jitter), c);
    d.observeImu(stillImu(t), c);
    d.observeWheel(t, 0.0, true, true, c);
    d.evaluate(t, c, 9.80665);
  }
  EXPECT_TRUE(d.state() == StationaryState::TRANSLATION_STOPPED ||
              d.state() == StationaryState::INERTIALLY_STATIC);
}

TEST(StationaryConstraint, StationaryPropagateHoldsStateAndRejectsLateOrGap)
{
  Estimate e = replayEstimate(1000000000LL);
  e.x.p = Eigen::Vector3d(1.0, -2.0, 0.3);
  e.x.v = Eigen::Vector3d(0.4, -0.1, 0.0);
  e.x.R = so3Exp(Eigen::Vector3d(0.01, 0.02, 0.3));
  e.x.bg = Eigen::Vector3d(0.001, -0.002, 0.003);
  e.x.ba = Eigen::Vector3d(0.01, -0.02, 0.03);
  const Estimate before = e;
  const ImuNoise noise;
  StationaryConfig c;
  std::string why;
  ASSERT_TRUE(stationaryPropagate(e, 1050000000LL, noise, c, &why)) << why;
  EXPECT_EQ(e.x.stamp_ns, 1050000000LL);
  EXPECT_EQ(e.x.p, before.x.p);
  EXPECT_EQ(e.x.v, before.x.v);
  EXPECT_EQ(e.x.R, before.x.R);
  EXPECT_EQ(e.x.bg, before.x.bg);
  EXPECT_EQ(e.x.ba, before.x.ba);
  EXPECT_GT(e.P(9, 9), before.P(9, 9));
  EXPECT_GT(e.P(12, 12), before.P(12, 12));
  EXPECT_TRUE(e.P.llt().info() == Eigen::Success);
  EXPECT_FALSE(stationaryPropagate(e, 1049000000LL, noise, c, &why));
  EXPECT_EQ(why, "LATE");
  EXPECT_FALSE(stationaryPropagate(e, 1200000000LL, noise, c, &why));
  EXPECT_EQ(why, "IMU_INTERVAL");
}

TEST(ReplayStationary, LateMotionEvidenceWithdrawsStopAndMatchesOrderedReplay)
{
  const int64_t base_ns = 1000000000LL;
  const auto noise = ImuNoise{};
  StationaryConfig c = enabledConfig();
  c.enter_duration_ns = 250000000LL;
  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();

  std::vector<SensorEvent> events;
  uint64_t id = 1;
  for (int i = 1; i <= 10; ++i) {
    const int64_t t = base_ns + i * 50000000LL;
    ImuSample imu = replayStill(t);
    events.emplace_back(t, id++, imu);
    WheelVelocityMeasurement w;
    w.stamp_ns = t;
    w.valid = true;
    w.speed_m_s = 0.0;
    events.emplace_back(t, id++, w);
    OpticalVelocityMeasurement k;
    k.stamp_ns = t;
    k.xy = Eigen::Vector2d::Zero();
    k.use_x = true;
    k.use_y = true;
    k.status_good = true;
    events.emplace_back(t, id++, k);
  }

  DelayedReplay replay(replayEstimate(base_ns), replayStill(base_ns), noise, zero, zero, zero,
                       Eigen::Matrix3d::Identity());
  replay.configureStationary(c);
  replay.setHorizon(1000000000LL);
  for (const auto& e : events) {
    ASSERT_TRUE(replay.ingest(e).accepted);
  }
  EXPECT_TRUE(replay.stationaryState() == StationaryState::TRANSLATION_STOPPED ||
              replay.stationaryState() == StationaryState::INERTIALLY_STATIC);

  // Late high-speed Kistler event physically precedes the current frontier.
  OpticalVelocityMeasurement late;
  late.stamp_ns = base_ns + 460000000LL;
  late.xy = Eigen::Vector2d(1.0, 0.0);
  late.use_x = true;
  late.use_y = true;
  late.status_good = true;
  const auto late_result = replay.ingest({late.stamp_ns, 999, late});
  ASSERT_TRUE(late_result.accepted) << late_result.reason;
  EXPECT_GT(late_result.replayed, 0u);
  EXPECT_GT(late_result.replayed, 0u);
  EXPECT_EQ(replay.stationaryState(), StationaryState::STOP_CANDIDATE);

  // The same final event set in order must produce the same posterior.
  DelayedReplay ordered(replayEstimate(base_ns), replayStill(base_ns), noise, zero, zero, zero,
                        Eigen::Matrix3d::Identity());
  ordered.configureStationary(c);
  ordered.setHorizon(1000000000LL);
  for (const auto& e : events) {
    ASSERT_TRUE(ordered.ingest(e).accepted);
  }
  ASSERT_TRUE(ordered.ingest({late.stamp_ns, 999, late}).accepted);
  const Estimate a = replay.current();
  const Estimate b = ordered.current();
  EXPECT_NEAR((a.x.p - b.x.p).norm(), 0.0, 1e-10);
  EXPECT_NEAR((a.x.v - b.x.v).norm(), 0.0, 1e-10);
  EXPECT_NEAR((a.x.bg - b.x.bg).norm(), 0.0, 1e-10);
  EXPECT_NEAR((a.P - b.P).norm(), 0.0, 1e-10);
  EXPECT_EQ(replay.stationaryState(), ordered.stationaryState());

  // Duplicate identity/stamp and out-of-horizon insertions are rejected.
  EXPECT_EQ(replay.ingest({late.stamp_ns, 999, late}).reason, "DUPLICATE");
  EXPECT_EQ(replay.ingest({late.stamp_ns, 1000, late}).reason, "DUPLICATE_HEADER_STAMP");
}

TEST(StationaryDetector, RadarMaturesAcrossSixteenHertzOverwrite)
{
  StationaryConfig c = enabledConfig();
  c.min_stop_sources = 2;
  c.enter_duration_ns = 100000000LL;
  StationaryDetector d;
  for (int i = 0; i < 18; ++i) {
    const int64_t t = 1000000000LL + i * 60000000LL;
    d.observeImu(stillImu(t), c);
    d.observeWheel(t, 0.0, true, true, c);
    d.observeRadar(t, true, true, 0.0, c, t);
    d.evaluate(t, c, 9.80665);
  }
  EXPECT_TRUE(d.zuptActive());
  const int64_t moving = 2080000000LL;
  d.observeImu(stillImu(moving), c);
  d.observeWheel(moving, 0.0, true, true, c);
  d.observeRadar(moving, true, true, 0.4, c, moving);
  d.evaluate(moving + c.radar_latency_ns, c, 9.80665);
  EXPECT_EQ(d.state(), StationaryState::MOVING);
}

TEST(StationaryDetector, RadarPartialAndDelayedArrivalCannotVoteEarly)
{
  StationaryConfig c = enabledConfig();
  c.min_stop_sources = 2;
  StationaryDetector d;
  for (int i = 0; i < 12; ++i) {
    const int64_t t = 1000000000LL + i * 60000000LL;
    d.observeImu(stillImu(t), c);
    d.observeWheel(t, 0.0, true, true, c);
    d.observeRadar(t, true, false, 0.0, c, t);
    d.evaluate(t, c, 9.80665);
  }
  EXPECT_FALSE(d.zuptActive());
  const int64_t t = 1720000000LL;
  d.observeImu(stillImu(t), c);
  d.observeRadar(t, true, true, 0.0, c, t + 200000000LL);
  d.evaluate(t + 100000000LL, c, 9.80665);
  EXPECT_EQ(d.state(), StationaryState::MOVING);
}

TEST(StationaryDetector, StrictRadarRequiresIndependentQualifiedVoteAndVetoesCreep)
{
  StationaryConfig c = enabledConfig();
  c.strict_radar_stop = true;
  c.enter_duration_ns = 120000000LL;
  StationaryDetector d;
  for (int i = 0; i < 10; ++i) {
    const int64_t t = 1000000000LL + i * 60000000LL;
    d.observeImu(stillImu(t), c);
    d.observeWheel(t, 0.0, true, true, c);
    d.observeRadar(t, true, false, 0.0, c, t);
    d.observeLidarAccepted(t, Eigen::Vector2d::Zero(), c);
    d.evaluate(t, c, 9.80665);
  }
  EXPECT_FALSE(d.zuptActive()); // Partial Radar and quiet NDT cannot vote.
  for (int i = 10; i < 20; ++i) {
    const int64_t t = 1000000000LL + i * 60000000LL;
    d.observeImu(stillImu(t), c);
    d.observeWheel(t, 0.0, true, true, c);
    d.observeRadar(t, true, true, 0.004, c, t);
    d.evaluate(t, c, 9.80665);
  }
  EXPECT_TRUE(d.zuptActive());
  const int64_t creep_t = 2200000000LL;
  d.observeImu(stillImu(creep_t), c);
  d.observeWheel(creep_t, 0.0, true, true, c);
  d.observeRadar(creep_t, true, true, 0.012, c, creep_t);
  d.evaluate(creep_t, c, 9.80665);
  EXPECT_EQ(d.state(), StationaryState::MOVING);
  d.observeImu(stillImu(creep_t + 60000000LL), c);
  d.observeRadar(creep_t + 60000000LL, true, true, 0.007, c, creep_t + 60000000LL);
  d.evaluate(creep_t + 60000000LL, c, 9.80665);
  EXPECT_FALSE(d.zuptActive()); // Hysteresis gap is unknown, never stop.
}

TEST(ReplayStationary, EvidenceOnlyRadarRetainedWithoutVelocityFusion)
{
  const int64_t base = 1000000000LL;
  const auto zero = Eigen::Vector3d::Zero();
  DelayedReplay r(replayEstimate(base), replayStill(base), {}, zero, zero, zero,
                  Eigen::Matrix3d::Identity());
  StationaryConfig c = enabledConfig();
  c.strict_radar_stop = true;
  r.configureStationary(c);
  const int64_t t = base + 50000000LL;
  ASSERT_TRUE(r.ingest({t, 1, replayStill(t)}).accepted);
  RadarLateralMeasurement z;
  z.stamp_ns = t;
  z.vy_mps = 0.0;
  z.planar_evidence_valid = true;
  z.planar_evidence_mps = Eigen::Vector2d::Zero();
  z.evidence_available_ns = t;
  z.evidence_only = true;
  const auto before = r.current();
  const auto first = r.ingest({t, 2, z});
  EXPECT_TRUE(first.accepted) << first.reason;
  EXPECT_EQ(first.reason, "RADAR_EVIDENCE_ONLY");
  EXPECT_FALSE(first.update.accepted);
  EXPECT_NEAR((r.current().P - before.P).norm(), 0., 1e-12);
  EXPECT_EQ(r.ingest({t, 3, z}).reason, "DUPLICATE_HEADER_STAMP");
}

TEST(ReplayStationary, StrictRadarStopsThenSuppressesSameSourceVy)
{
  const int64_t base = 1000000000LL;
  const auto zero = Eigen::Vector3d::Zero();
  DelayedReplay r(replayEstimate(base), replayStill(base), {}, zero, zero, zero,
                  Eigen::Matrix3d::Identity());
  StationaryConfig c = enabledConfig();
  c.strict_radar_stop = true;
  c.enter_duration_ns = 100000000LL;
  r.configureStationary(c);
  uint64_t id = 1;
  bool suppressed = false;
  for (int i = 1; i <= 18; ++i) {
    const int64_t t = base + i * 50000000LL;
    ASSERT_TRUE(r.ingest({t, id++, replayStill(t)}).accepted);
    WheelVelocityMeasurement w;
    w.stamp_ns = t;
    w.speed_m_s = 0.0;
    w.valid = true;
    w.variance = 0.25;
    ASSERT_TRUE(r.ingest({t, id++, w}).accepted);
    RadarLateralMeasurement z;
    z.stamp_ns = t;
    z.vy_mps = 0.0;
    z.planar_evidence_valid = true;
    z.planar_evidence_mps = Eigen::Vector2d::Zero();
    z.evidence_available_ns = t;
    z.suppress_vy_while_stopped = true;
    const auto result = r.ingest({t, id++, z});
    ASSERT_TRUE(result.accepted) << result.reason;
    suppressed |= result.reason == "RADAR_ZUPT_PRIORITY";
  }
  EXPECT_TRUE(suppressed);
  EXPECT_EQ(r.stationaryState(), StationaryState::TRANSLATION_STOPPED);
}

TEST(ReplayStationary, OptInNdtHorizontalVarianceKeepsBaseGateAndRestoresAtMotion)
{
  const int64_t base = 1000000000LL;
  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
  auto run = [&](double scale, bool moving, double x) {
    Estimate initial = replayEstimate(base);
    initial.P = .01 * Eigen::Matrix<double, 15, 15>::Identity();
    DelayedReplay r(initial, replayStill(base), {}, zero, zero, zero,
                    Eigen::Matrix3d::Identity());
    StationaryConfig c = enabledConfig();
    c.strict_radar_stop = true;
    c.ndt_horizontal_variance_scale = scale;
    r.configureStationary(c);
    r.setHorizon(2000000000LL);
    uint64_t id = 1;
    for (int i = 1; i <= 18; ++i) {
      const int64_t t = base + i * 50000000LL;
      EXPECT_TRUE(r.ingest({t, id++, replayStill(t)}).accepted);
      WheelVelocityMeasurement w;
      w.stamp_ns = t; w.valid = true; w.variance = .25;
      EXPECT_TRUE(r.ingest({t, id++, w}).accepted);
      RadarLateralMeasurement radar;
      radar.stamp_ns = t;
      radar.planar_evidence_valid = true;
      radar.planar_evidence_mps = Eigen::Vector2d::Zero();
      radar.evidence_available_ns = t;
      radar.evidence_only = true;
      EXPECT_TRUE(r.ingest({t, id++, radar}).accepted);
    }
    EXPECT_TRUE(r.stationaryState() == StationaryState::TRANSLATION_STOPPED);
    const int64_t t = base + (moving ? 950000000LL : 900000000LL);
    if (moving) {
      EXPECT_TRUE(r.ingest({t, id++, replayStill(t)}).accepted);
      RadarLateralMeasurement radar;
      radar.stamp_ns = t;
      radar.planar_evidence_valid = true;
      radar.planar_evidence_mps = Eigen::Vector2d(.02, 0.);
      radar.evidence_available_ns = t;
      radar.evidence_only = true;
      EXPECT_TRUE(r.ingest({t, id++, radar}).accepted);
    }
    LidarPoseMeasurement lidar;
    lidar.stamp_ns = t + 1000000LL;
    lidar.p_base = Eigen::Vector3d(x, 0., 0.);
    auto result = r.ingest({lidar.stamp_ns, id++, lidar});
    EXPECT_TRUE(result.accepted) << result.reason;
    return result.update;
  };
  const auto base_update = run(1., false, .1);
  const auto scaled = run(10., false, .1);
  ASSERT_TRUE(base_update.accepted);
  ASSERT_TRUE(scaled.accepted);
  EXPECT_DOUBLE_EQ(scaled.stationary_ndt_horizontal_variance_scale, 10.);
  EXPECT_NEAR(scaled.measurement_covariance(0, 0),
              10. * scaled.base_measurement_covariance(0, 0), 1e-12);
  EXPECT_NEAR(scaled.measurement_covariance(1, 1),
              10. * scaled.base_measurement_covariance(1, 1), 1e-12);
  for (int i = 2; i < 6; ++i) {
    EXPECT_NEAR(scaled.measurement_covariance(i, i),
                scaled.base_measurement_covariance(i, i), 1e-12);
  }
  EXPECT_NEAR(scaled.raw_nis, base_update.nis, 1e-10);
  EXPECT_LT(scaled.position_correction.head<2>().norm(),
            base_update.position_correction.head<2>().norm());
  const auto outlier = run(10., false, 4.9);
  EXPECT_FALSE(outlier.accepted);
  EXPECT_EQ(outlier.reason, "NIS_GATE");
  const auto restored = run(10., true, .1);
  EXPECT_DOUBLE_EQ(restored.stationary_ndt_horizontal_variance_scale, 1.);
  EXPECT_NEAR(restored.measurement_covariance(0, 0), .25, 1e-12);
}

TEST(Stationary, NdtHorizontalScaleRequiresStrictResearchConfiguration)
{
  StationaryConfig c;
  c.ndt_horizontal_variance_scale = 10.;
  EXPECT_FALSE(c.valid());
  c.enabled = true;
  EXPECT_FALSE(c.valid());
  c.strict_radar_stop = true;
  EXPECT_TRUE(c.valid());
  c.lidar_isolation = true;
  EXPECT_FALSE(c.valid());
  c.lidar_isolation = false;
  c.ndt_horizontal_variance_scale = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(c.valid());
}

TEST(Stationary, FirstZuptFlagResetsOnlyAfterLockExit)
{
  StationaryConfig c = enabledConfig();
  c.strict_radar_stop = true;
  c.enter_duration_ns = 0;
  StationaryDetector d;
  for (int i = 1; i <= 8; ++i) {
    const int64_t t = i * 50000000LL;
    feedStill(d, c, t);
    d.observeRadar(t, true, true, 0., c, t);
    d.evaluate(t, c, 9.80665);
  }
  ASSERT_TRUE(d.zuptActive());
  EXPECT_TRUE(d.firstZuptInLock());
  d.noteZuptApplied(400000000LL);
  EXPECT_FALSE(d.firstZuptInLock());
  const int64_t t = 450000000LL;
  d.observeRadar(t, true, true, .1, c, t);
  d.evaluate(t, c, 9.80665);
  EXPECT_FALSE(d.zuptActive());
  EXPECT_TRUE(d.firstZuptInLock());
}

TEST(Stationary, SignedCreepNeedsFreshIndependentEvidence)
{
  StationaryConfig c = enabledConfig();
  c.strict_radar_stop = true;
  StationaryDetector d;
  const int64_t t = 1000000000LL;
  d.observeImu(stillImu(t), c);
  d.observeWheel(t, -.02, true, true, c);
  d.observeRadar(t, true, true, .02, c, t);
  d.observeImu(stillImu(t + c.radar_latency_ns), c);
  d.evaluate(t + c.radar_latency_ns, c, 9.80665);
  EXPECT_TRUE(d.qualifiedCreep(t + c.radar_latency_ns, c));
  d.observeWheel(t + 1, .2, true, true, c);
  EXPECT_FALSE(d.qualifiedCreep(t + c.radar_latency_ns, c));
  d.observeWheel(t + 1, -.02, true, true, c);
  EXPECT_FALSE(d.qualifiedCreep(t + c.radar_freshness_ns + 1, c));
}

TEST(StationaryDetector, CreepCannotUseFutureRadarArrival)
{
  auto c = enabledConfig(); c.strict_radar_stop = true;
  StationaryDetector d;
  const int64_t t = 1000000000LL, now = t + c.radar_latency_ns;
  d.observeImu(stillImu(now), c);
  d.observeWheel(now, .02, true, true, c);
  d.observeRadar(t, true, true, .02, c, now + 100000000LL);
  d.evaluate(now, c, 9.80665);
  EXPECT_FALSE(d.qualifiedCreep(now, c));
}

TEST(ReplayStationary, FirstZuptHalfGainAndNextBaseUpdate)
{
  const int64_t base = 1000000000LL;
  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
  auto run = [&](bool half) {
    auto initial = replayEstimate(base);
    initial.P = .01 * Matrix15::Identity();
    initial.P(1,4) = initial.P(4,1) = .004;
    initial.x.v.y() = .02;
    DelayedReplay r(initial, replayStill(base), {}, zero, zero, zero, Eigen::Matrix3d::Identity());
    auto c = enabledConfig(); c.strict_radar_stop=true; c.enter_duration_ns=100000000LL;
    c.first_zupt_half_information=half;
    r.configureStationary(c); uint64_t id=1;
    std::vector<UpdateResult> updates;
    for(int i=1;i<=16;++i) {
      const int64_t t=base+i*50000000LL;
      auto u=r.ingest({t,id++,replayStill(t)});
      EXPECT_TRUE(u.accepted);
      if(u.update.accepted && u.update.measurement_covariance.rows()==2) updates.push_back(u.update);
      WheelVelocityMeasurement w; w.stamp_ns=t; w.valid=true; w.variance=.25;
      EXPECT_TRUE(r.ingest({t,id++,w}).accepted);
      RadarLateralMeasurement radar; radar.stamp_ns=t; radar.planar_evidence_valid=true;
      radar.planar_evidence_mps=Eigen::Vector2d::Zero(); radar.evidence_available_ns=t;
      radar.evidence_only=true;
      EXPECT_TRUE(r.ingest({t,id++,radar}).accepted);
    }
    EXPECT_GE(updates.size(), 2u);
    EXPECT_EQ(r.stationaryStatus().first_zupt_half,half);
    EXPECT_TRUE(r.current().P.llt().info()==Eigen::Success);
    return updates;
  };
  auto b=run(false), h=run(true);
  ASSERT_GE(b.size(),2u); ASSERT_GE(h.size(),2u);
  EXPECT_LT((h[0].kalman_gain-.5*b[0].kalman_gain).norm(),1e-10);
  EXPECT_NEAR(h[0].nis,.5*b[0].nis,1e-10);
  EXPECT_NEAR(h[0].raw_nis,b[0].nis,1e-10);
  EXPECT_NEAR((h[1].measurement_covariance-b[1].measurement_covariance).norm(),0.,1e-12);
}

TEST(ReplayStationary, CreepScaleLateralOnlyAndNoRadarBitwiseFallback)
{
  const int64_t base=1000000000LL;
  const Eigen::Vector3d zero=Eigen::Vector3d::Zero();
  auto run=[&](bool radar, double scale) {
    auto initial=replayEstimate(base);
    initial.P=.01*Matrix15::Identity();
    initial.x.R=Eigen::AngleAxisd(.7,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    DelayedReplay r(initial,replayStill(base),{},zero,zero,zero,Eigen::Matrix3d::Identity());
    auto c=enabledConfig();c.strict_radar_stop=true;c.creep_ndt_lateral_variance_scale=scale;
    r.configureStationary(c);
    uint64_t id=1;
    for(int i=1;i<=8;++i) {
      int64_t t=base+i*50000000LL;
      EXPECT_TRUE(r.ingest({t,id++,replayStill(t)}).accepted);
      WheelVelocityMeasurement w;w.stamp_ns=t;w.valid=true;w.variance=.25;w.speed_m_s=.02;
      EXPECT_TRUE(r.ingest({t,id++,w}).accepted);
      if(radar) {
        RadarLateralMeasurement z;z.stamp_ns=t;z.planar_evidence_valid=true;
        z.planar_evidence_mps=Eigen::Vector2d(.02,0.);z.evidence_available_ns=t;z.evidence_only=true;
        EXPECT_TRUE(r.ingest({t,id++,z}).accepted);
      }
    }
    LidarPoseMeasurement z;z.stamp_ns=base+401000000LL;z.R_base=initial.x.R;z.p_base=Eigen::Vector3d(.01,.02,0.);
    auto a=r.ingest({z.stamp_ns,id++,z});
    EXPECT_TRUE(a.accepted);EXPECT_TRUE(a.update.accepted);
    EXPECT_FALSE(r.stationaryStatus().state==StationaryState::TRANSLATION_STOPPED);
    return std::make_pair(a.update,r.current());
  };
  auto plain=run(true,1.), scaled=run(true,10.), no_radar=run(false,10.), no_radar_ref=run(false,1.);
  EXPECT_EQ(scaled.first.stationary_ndt_scale_mode,"creep_lateral");
  EXPECT_EQ(no_radar.first.stationary_ndt_scale_mode,"none");
  EXPECT_NEAR(scaled.first.raw_nis,plain.first.nis,1e-10);
  Eigen::Vector2d f(std::cos(.7),std::sin(.7)), l(-f.y(),f.x());
  Eigen::Matrix2d rr=scaled.first.measurement_covariance.topLeftCorner<2,2>();
  EXPECT_NEAR(f.dot(rr*f),.25,1e-10);EXPECT_NEAR(l.dot(rr*l),2.5,1e-10);
  EXPECT_TRUE(scaled.second.P.llt().info()==Eigen::Success);
  EXPECT_EQ((no_radar.second.P-no_radar_ref.second.P).norm(),0.);
  EXPECT_EQ((no_radar.second.x.p-no_radar_ref.second.x.p).norm(),0.);
}
