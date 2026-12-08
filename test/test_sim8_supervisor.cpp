#include <gtest/gtest.h>

#include <array>
#include <cstring>
#include <stdexcept>
#include <type_traits>

#include "eskf_localizer/delayed_replay.hpp"
#include "eskf_localizer/kalman_filter/covariance.hpp"
#include "eskf_localizer/sim8_credibility_supervisor.hpp"

using namespace eskf_localizer;

namespace {
template <typename F>
void expectInvalid(F mutate)
{
  Sim8CredibilitySupervisor::Config c;
  mutate(c);
  EXPECT_THROW(c.validate(), std::invalid_argument);
  EXPECT_THROW(Sim8CredibilitySupervisor{c}, std::invalid_argument);
}

Estimate baseEstimate()
{
  Estimate e;
  e.x.stamp_ns = 1000000000LL;
  e.P = initialCovariance();
  return e;
}

void runMinimalSequence(DelayedReplay& replay)
{
  ImuSample held;
  held.stamp_ns = 1000000000LL;
  held.force = Eigen::Vector3d(0.0, 0.0, 9.80665);

  ImuSample imu1 = held;
  imu1.stamp_ns = 1010000000LL;
  ASSERT_TRUE(replay.ingest({imu1.stamp_ns, 1, imu1}).accepted);
  ImuSample imu2 = held;
  imu2.stamp_ns = 1020000000LL;
  ASSERT_TRUE(replay.ingest({imu2.stamp_ns, 2, imu2}).accepted);

  LidarPoseMeasurement lidar;
  lidar.stamp_ns = 1025000000LL;
  lidar.p_base = Eigen::Vector3d(0.05, -0.02, 0.0);
  lidar.R_base = Eigen::Matrix3d::Identity();
  lidar.matcher_valid = true;
  lidar.converged = true;
  lidar.fitness = 1.0;
  lidar.backend = "cpu_ndt_omp";
  ASSERT_TRUE(replay.ingest({lidar.stamp_ns, 3, lidar}).accepted);

  OpticalVelocityMeasurement optical;
  optical.stamp_ns = 1030000000LL;
  optical.xy = Eigen::Vector2d(1.0, 0.1);
  optical.status_good = true;
  optical.variance = 0.26;
  ASSERT_TRUE(replay.ingest({optical.stamp_ns, 4, optical}).accepted);

  WheelVelocityMeasurement wheel;
  wheel.stamp_ns = 1035000000LL;
  wheel.speed_m_s = 1.0;
  wheel.valid = true;
  ASSERT_TRUE(replay.ingest({wheel.stamp_ns, 5, wheel}).accepted);
}

DelayedReplay makeReplay()
{
  const Estimate e = baseEstimate();
  ImuSample held;
  held.stamp_ns = e.x.stamp_ns;
  held.force = Eigen::Vector3d(0.0, 0.0, 9.80665);
  return DelayedReplay(e, held, ImuNoise{}, Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                       Eigen::Matrix3d::Identity());
}
}  // namespace

TEST(Sim8Supervisor, DefaultConfigIsValidAndDisabled)
{
  Sim8CredibilitySupervisor::Config c;
  EXPECT_NO_THROW(c.validate());
  EXPECT_FALSE(c.enable);
  EXPECT_FALSE(Sim8CredibilitySupervisor{}.enabled());
}

TEST(Sim8Supervisor, InvalidConfigThrows)
{
  expectInvalid([](auto& c) { c.soft_nis = -1.0; });
  expectInvalid([](auto& c) { c.motion.window_s = 0.0; });
  expectInvalid([](auto& c) { c.velocity.window_s = -0.5; });
  expectInvalid([](auto& c) { c.recovery.cap_max_m = 0.0; });
  expectInvalid([](auto& c) { c.recovery.suppress_s = 0.0; });
  expectInvalid([](auto& c) { c.recovery.attribution_cos = 0.0; });
  expectInvalid([](auto& c) { c.recovery.attribution_cos = 1.0; });
  expectInvalid([](auto& c) { c.recovery.beta_max_m2 = -1.0; });
  expectInvalid([](auto& c) { c.motion.persistence_m = 1; });
  expectInvalid([](auto& c) { c.velocity.severe_disagree_mps = 0.3; });
  expectInvalid([](auto& c) { c.recovery.max_dp_m = 0.2; });
  expectInvalid([](auto& c) { c.sentinel_policy = "bogus"; });
  expectInvalid([](auto& c) { c.recovery.suppress_max_s = 0.1; });
  expectInvalid([](auto& c) { c.recovery.confirm_frames = 0; });
}

TEST(Sim8Supervisor, StateIsTriviallyCopyableAndCopiesBitIdentically)
{
  using State = Sim8CredibilitySupervisor::State;
  static_assert(std::is_trivially_copyable_v<State>,
                "state must remain trivially copyable for Snapshot");

  State a;
  a.phase = Sim8CredibilitySupervisor::Phase::Recovering;
  a.epoch = 123456789LL;
  a.d_P_window = {0.4, -0.1};
  a.d_P_init = {1.0, -2.0};
  a.d_P_rem = {0.25, 0.75};
  a.pose_ring[3] = {999LL, {1.0, 2.0, 3.0}, 0.5};
  a.pose_ring_head = 4;
  a.pose_ring_count = 4;
  a.last_accepted_p = {5.0, 6.0, 7.0};
  a.last_accepted_yaw = 0.2;
  a.last_accepted_stamp_ns = 777LL;
  a.optical_velocity[5] = {42LL, 1.5, -0.25};
  a.optical_velocity_head = 6;
  a.optical_velocity_count = 6;
  a.wheel_velocity[7] = {43LL, 2.0, 0.0};
  a.wheel_velocity_head = 8;
  a.wheel_velocity_count = 8;
  a.trust_source = Sim8CredibilitySupervisor::TrustSource::OpticalFault;
  a.rho_l = Sim8CredibilitySupervisor::Credibility::Good;
  a.rho_p = Sim8CredibilitySupervisor::Credibility::Suspect;
  a.motion_ok = true;
  a.corr_total = 0.3;
  a.residual_watch = true;
  a.residual_watch_since_ns = 3000LL;
  a.residual_hold = true;
  a.veto_source = Sim8CredibilitySupervisor::Source::Kistler;
  a.suppress_wheel = true;
  a.suppress_until_ns = 5000LL;
  a.confirm_since_ns = 6000LL;
  a.last_action = Sim8CredibilitySupervisor::Action::InflateStep;
  a.reject_reason.fill('x');
  a.reject_reason[3] = '\0';

  const State b = a;   // copy construction
  State c;
  c = a;               // copy assignment

  // Trivially copyable copies are byte-identical; padding bytes are preserved.
  EXPECT_EQ(std::memcmp(&a, &b, sizeof(State)), 0);
  EXPECT_EQ(std::memcmp(&a, &c, sizeof(State)), 0);
  EXPECT_EQ(b.phase, a.phase);
  EXPECT_EQ(b.d_P_init, a.d_P_init);
  EXPECT_EQ(b.pose_ring[3].p, a.pose_ring[3].p);
  EXPECT_EQ(b.reject_reason, a.reject_reason);
}

TEST(Sim8Supervisor, DisabledSupervisorIsInert)
{
  Sim8CredibilitySupervisor sup;
  EXPECT_FALSE(sup.enabled());
  EXPECT_FALSE(sup.opticalVeto());
  EXPECT_FALSE(sup.wheelVeto());

  const auto& s = sup.state();
  EXPECT_EQ(s.phase, Sim8CredibilitySupervisor::Phase::Tracking);
  EXPECT_EQ(s.epoch, 0);
  EXPECT_EQ(s.last_action, Sim8CredibilitySupervisor::Action::None);
  EXPECT_EQ(s.veto_source, Sim8CredibilitySupervisor::Source::None);
  EXPECT_FALSE(s.suppress_wheel);
  EXPECT_EQ(s.d_P_window, (std::array<double, 2>{}));
  EXPECT_EQ(s.pose_ring_count, 0u);
  EXPECT_EQ(s.optical_velocity_count, 0u);
  EXPECT_EQ(s.wheel_velocity_count, 0u);

  // Veto flags stay false while disabled, even if the state is populated.
  sup.state().veto_source = Sim8CredibilitySupervisor::Source::Kistler;
  sup.state().suppress_wheel = true;
  EXPECT_FALSE(sup.opticalVeto());
  EXPECT_FALSE(sup.wheelVeto());

  sup.reset();
  EXPECT_EQ(sup.state().phase, Sim8CredibilitySupervisor::Phase::Tracking);
  EXPECT_EQ(sup.state().veto_source, Sim8CredibilitySupervisor::Source::None);
  EXPECT_FALSE(sup.state().suppress_wheel);
}

TEST(Sim8Supervisor, VetoFlagsTrackPopulatedStateWhenEnabled)
{
  Sim8CredibilitySupervisor::Config cfg;
  cfg.enable = true;
  Sim8CredibilitySupervisor sup(cfg);
  EXPECT_TRUE(sup.enabled());
  EXPECT_FALSE(sup.opticalVeto());
  EXPECT_FALSE(sup.wheelVeto());

  sup.state().veto_source = Sim8CredibilitySupervisor::Source::Kistler;
  EXPECT_TRUE(sup.opticalVeto());
  EXPECT_FALSE(sup.wheelVeto());

  sup.state().veto_source = Sim8CredibilitySupervisor::Source::None;
  EXPECT_FALSE(sup.opticalVeto());

  sup.state().veto_source = Sim8CredibilitySupervisor::Source::Wheel;
  EXPECT_TRUE(sup.wheelVeto());

  sup.state().veto_source = Sim8CredibilitySupervisor::Source::None;
  sup.state().suppress_wheel = true;
  EXPECT_TRUE(sup.wheelVeto());
}

TEST(Replay, DisabledSim8ReplayIsDeterministicAndInert)
{
  DelayedReplay a = makeReplay();
  DelayedReplay b = makeReplay();
  runMinimalSequence(a);
  runMinimalSequence(b);

  const Estimate ea = a.current();
  const Estimate eb = b.current();
  EXPECT_EQ(ea.x.stamp_ns, eb.x.stamp_ns);
  EXPECT_EQ((ea.x.p - eb.x.p).squaredNorm(), 0.0);
  EXPECT_EQ((ea.x.v - eb.x.v).squaredNorm(), 0.0);
  EXPECT_EQ((ea.x.R - eb.x.R).squaredNorm(), 0.0);
  EXPECT_EQ((ea.x.bg - eb.x.bg).squaredNorm(), 0.0);
  EXPECT_EQ((ea.x.ba - eb.x.ba).squaredNorm(), 0.0);
  EXPECT_EQ((ea.P - eb.P).squaredNorm(), 0.0);

  // The disabled supervisor never runs and never alters the replay.
  EXPECT_FALSE(a.sim8().enabled());
  EXPECT_FALSE(a.sim8OpticalVeto());
  EXPECT_FALSE(a.sim8Veto());
  const auto& s = a.sim8().state();
  EXPECT_EQ(s.phase, Sim8CredibilitySupervisor::Phase::Tracking);
  EXPECT_EQ(s.last_action, Sim8CredibilitySupervisor::Action::None);
  EXPECT_EQ(s.veto_source, Sim8CredibilitySupervisor::Source::None);
  EXPECT_FALSE(s.suppress_wheel);
  EXPECT_EQ(s.epoch, 0);
  EXPECT_EQ(s.d_P_window, (std::array<double, 2>{}));
  EXPECT_EQ(s.pose_ring_count, 0u);
  EXPECT_EQ(s.optical_velocity_count, 0u);
  EXPECT_EQ(s.wheel_velocity_count, 0u);
}
