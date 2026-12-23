#include <gtest/gtest.h>

#include <functional>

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
