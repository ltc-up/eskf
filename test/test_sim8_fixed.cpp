// SIM-8 §4.2 fixed-observation validation. Each case replays one short,
// representative anomaly through the real DelayedReplay path (20 Hz IMU,
// 10 Hz NDT) with no ground truth in the loop.
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <string>

#include "eskf_localizer/delayed_replay.hpp"
#include "eskf_localizer/kalman_filter/covariance.hpp"
#include "eskf_localizer/manager/lidar_observation_manager.hpp"
#include "eskf_localizer/measurements/lidar_pose.hpp"

using namespace eskf_localizer;

namespace {
using Sup = Sim8CredibilitySupervisor;
using Manager = LidarObservationManager;

constexpr int64_t kStart = 1000000000LL;  // initial snapshot stamp
constexpr int64_t kFrame = 100000000LL;   // 10 Hz NDT

LidarPoseMeasurement goodLidar(int64_t t, const Eigen::Vector3d& p)
{
  LidarPoseMeasurement z;
  z.stamp_ns = t;
  z.p_base = p;
  z.R_base = Eigen::Matrix3d::Identity();
  z.matcher_valid = true;
  z.converged = true;
  z.fitness = 1.0;
  z.backend = "cpu_ndt_omp";
  return z;
}

OpticalVelocityMeasurement opticalAt(int64_t t, double x)
{
  OpticalVelocityMeasurement m;
  m.stamp_ns = t;
  m.xy = Eigen::Vector2d(x, 0.0);
  m.status_good = true;
  m.variance = 0.26;
  return m;
}

WheelVelocityMeasurement wheelAt(int64_t t, double v)
{
  WheelVelocityMeasurement m;
  m.stamp_ns = t;
  m.speed_m_s = v;
  m.valid = true;
  return m;
}

Manager::Config calibratedConfig()
{
  Manager::Config c;
  c.mode = Manager::Mode::CalibratedFixed;
  return c;
}

Manager::Config adaptiveConfig()
{
  Manager::Config c;
  c.mode = Manager::Mode::QualityAdaptive;
  c.fitness_backend = "cpu_ndt_omp";
  return c;
}

DelayedReplay makeReplay(const Manager::Config& lidar)
{
  Estimate e;
  e.x.stamp_ns = kStart;
  e.P = initialCovariance();
  ImuSample held;
  held.stamp_ns = kStart;
  held.force = Eigen::Vector3d(0.0, 0.0, 9.80665);
  DelayedReplay r(e, held, ImuNoise{}, Eigen::Vector3d::Zero(),
                  Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                  Eigen::Matrix3d::Identity());
  r.configureLidar(lidar);
  return r;
}

struct Harness {
  DelayedReplay r;
  uint64_t id = 1;
  explicit Harness(DelayedReplay&& replay) : r(std::move(replay)) {}

  void imu(int64_t t, double ax)
  {
    ImuSample s;
    s.stamp_ns = t;
    s.force = Eigen::Vector3d(ax, 0.0, 9.80665);
    const auto out = r.ingest({t, id++, s});
    ASSERT_TRUE(out.accepted) << out.reason;
  }

  /// One 10 Hz frame: 20 Hz IMU up to t, supervisor shadow taps and the fused
  /// optical/wheel at t, NDT at t. The shadow tap is what the supervisor sees;
  /// the physical event is what fuses. Both are present in the production
  /// stream, and the shadow tap never drives the estimate.
  void frame(int i, double optical_v, double wheel_v, const Eigen::Vector3d& p,
             double ax = 0.0, double fitness = 1.0, ReplayResult* zout = nullptr,
             double shadow_optical_v = -1.0, bool skip_physical_wheel = false)
  {
    const int64_t t = kStart + 100000000LL + static_cast<int64_t>(i) * kFrame;
    for (int64_t off : {84000000LL, 56000000LL, 28000000LL, 0LL})
      imu(t - off, ax);
    auto os = opticalAt(t, shadow_optical_v >= 0.0 ? shadow_optical_v : optical_v);
    os.supervisor_only = true;
    const auto ros = r.ingest({t, id++, os});
    ASSERT_TRUE(ros.accepted) << ros.reason;
    auto ws = wheelAt(t, wheel_v);
    ws.supervisor_only = true;
    const auto rws = r.ingest({t, id++, ws});
    ASSERT_TRUE(rws.accepted) << rws.reason;
    const auto ro = r.ingest({t, id++, opticalAt(t, optical_v)});
    ASSERT_TRUE(ro.accepted) << ro.reason;
    if (!skip_physical_wheel) {
      const auto rw = r.ingest({t, id++, wheelAt(t, wheel_v)});
      ASSERT_TRUE(rw.accepted) << rw.reason;
    }
    auto z = goodLidar(t, p);
    z.fitness = fitness;
    const auto rz = r.ingest({t, id++, z});
    ASSERT_TRUE(rz.accepted) << rz.reason;
    if (zout) *zout = rz;
  }
};

} // namespace

// (A) Normal operation: enabling the supervisor must not change the estimate.
TEST(Sim8Fixed, NormalRunBitIdenticalToBaseline)
{
  Harness base(makeReplay(calibratedConfig()));
  auto replay = makeReplay(calibratedConfig());
  auto& c = replay.sim8Config();
  c.enable = true;
  c.motion.enable = true;
  Harness sim8(std::move(replay));

  for (int i = 0; i < 20; ++i) {
    const Eigen::Vector3d p(0.05 * i, 0.0, 0.0);
    base.frame(i, 0.5, 0.5, p);
    sim8.frame(i, 0.5, 0.5, p);
  }

  const Estimate& a = base.r.current();
  const Estimate& b = sim8.r.current();
  EXPECT_DOUBLE_EQ(a.x.p.x(), b.x.p.x());
  EXPECT_DOUBLE_EQ(a.x.p.y(), b.x.p.y());
  EXPECT_DOUBLE_EQ(a.x.v.x(), b.x.v.x());
  EXPECT_DOUBLE_EQ(a.x.v.y(), b.x.v.y());
  EXPECT_DOUBLE_EQ(a.x.R(2, 2), b.x.R(2, 2));
  EXPECT_EQ(Sim8CredibilitySupervisor::Phase::Tracking,
            sim8.r.sim8State().phase);
  EXPECT_EQ(Sup::TrustSource::Agree, sim8.r.sim8State().trust_source);
}

// (B) Loop7/8 shape: the vehicle keeps moving while the Wheel reports zero.
// The Wheel source must be vetoed after the 0.5 s zero dwell and the estimate
// must keep the trusted Kistler speed instead of being dragged to zero.
TEST(Sim8Fixed, WheelZeroWhileMovingIsVetoed)
{
  auto replay = makeReplay(calibratedConfig());
  auto& c = replay.sim8Config();
  c.enable = true;
  c.motion.enable = true;
  c.velocity.fallback = false;
  Harness h(std::move(replay));

  for (int i = 0; i < 8; ++i) h.frame(i, 0.7, 0.0, {0.07 * i, 0.0, 0.0});

  const auto& st = h.r.sim8State();
  EXPECT_EQ(Sup::Source::Wheel, st.veto_source);
  EXPECT_EQ(Sup::TrustSource::WheelFault, st.trust_source);
  EXPECT_FALSE(st.suppress_wheel);  // only the Kistler may stay fused

  const int64_t t = kStart + 100000000LL + 8 * kFrame;
  h.imu(t - 60000000LL, 0.0);
  h.imu(t - 30000000LL, 0.0);
  h.imu(t, 0.0);
  const auto rw = h.r.ingest({t, h.id++, wheelAt(t, 0.0)});
  EXPECT_TRUE(rw.accepted);
  EXPECT_EQ("SIM8_SUPPRESSED_WHEEL", rw.reason);
  const auto ro = h.r.ingest({t + 10000000LL, h.id++, opticalAt(t + 10000000LL, 0.7)});
  EXPECT_TRUE(ro.accepted);
  EXPECT_NE("SIM8_SUPPRESSED", ro.reason);

  const double vx = h.r.current().x.v.x();
  EXPECT_GT(vx, 0.45) << "trusted speed must survive the wheel-zero fault";
}

// (C) The NDT pose is correct but the backend fitness marks it Suspect.
// Baseline rejects the frame; with C1 the trusted-source consistency evidence
// admits exactly this BACKEND_FITNESS_SUSPECT frame.
TEST(Sim8Fixed, CorrectPoseWithSuspectFitnessIsAdmitted)
{
  Harness base(makeReplay(adaptiveConfig()));
  auto replay = makeReplay(adaptiveConfig());
  auto& c = replay.sim8Config();
  c.enable = true;
  c.motion.enable = true;
  Harness sim8(std::move(replay));

  for (int i = 0; i < 8; ++i) {
    const Eigen::Vector3d p(0.05 * i, 0.0, 0.0);
    base.frame(i, 0.5, 0.5, p);
    sim8.frame(i, 0.5, 0.5, p);
  }
  ReplayResult rb, rs;
  const Eigen::Vector3d p(0.40, 0.0, 0.0);
  base.frame(8, 0.5, 0.5, p, 0.0, 12.0, &rb);
  sim8.frame(8, 0.5, 0.5, p, 0.0, 12.0, &rs);

  EXPECT_FALSE(rb.update.accepted);
  EXPECT_EQ("BACKEND_FITNESS_SUSPECT", rb.update.quality_reason);
  EXPECT_TRUE(rs.update.accepted);
  EXPECT_EQ("BACKEND_FITNESS_SUSPECT_SIM8_FORCED", rs.update.quality_reason);
  EXPECT_NEAR(0.40, sim8.r.current().x.p.x(), 0.20);
}

// (D) A stable +1 m wrong NDT offset is not silently accepted. It is held
// against the still-consistent prediction for the bounded window and then the
// supervisor declares AMBIGUOUS instead of claiming a correction.
TEST(Sim8Fixed, StableWrongOffsetHeldThenAmbiguous)
{
  auto replay = makeReplay(calibratedConfig());
  auto& c = replay.sim8Config();
  c.enable = true;
  c.motion.enable = true;
  Harness h(std::move(replay));

  for (int i = 0; i < 5; ++i) h.frame(i, 0.5, 0.5, {0.05 * i, 0.0, 0.0});

  // Offset starts at frame 5; the watch window is 2.0 s (20 frames).
  ReplayResult rz;
  for (int i = 5; i < 26; ++i) {
    h.frame(i, 0.5, 0.5, {0.05 * i + 1.0, 0.0, 0.0}, 0.0, 1.0, &rz);
    EXPECT_EQ("LIDAR:SIM8_UNEXPLAINED_RESIDUAL", rz.reason) << "frame " << i;
    EXPECT_LT(std::abs(h.r.current().x.p.x() - 0.05 * i), 0.30) << "frame " << i;
  }
  EXPECT_NE(Sup::Phase::Ambiguous, h.r.sim8State().phase);

  // Timeout frame: C1 stops holding and the supervisor latches AMBIGUOUS.
  h.frame(26, 0.5, 0.5, {0.05 * 26 + 1.0, 0.0, 0.0}, 0.0, 1.0, &rz);
  EXPECT_NE("LIDAR:SIM8_UNEXPLAINED_RESIDUAL", rz.reason);
  EXPECT_EQ(Sup::Phase::Ambiguous, h.r.sim8State().phase);
}

// (E) Kistler small bias (+1.0 m/s, the §4.2 boundary) while the vehicle moves
// at 0.5 m/s. The NDT motion fails the Kistler window bound, so Kistler is
// vetoed and the Wheel fuses.
TEST(Sim8Fixed, SmallKistlerBiasIsVetoedAndVelocityRecovers)
{
  auto replay = makeReplay(calibratedConfig());
  auto& c = replay.sim8Config();
  c.enable = true;
  c.motion.enable = true;
  c.velocity.fallback = true;  // Kistler fault falls back to Wheel
  Harness h(std::move(replay));

  for (int i = 0; i < 14; ++i) h.frame(i, 1.5, 0.5, {0.05 * i, 0.0, 0.0});

  const auto& st = h.r.sim8State();
  EXPECT_EQ(Sup::Source::Kistler, st.veto_source);
  EXPECT_EQ(Sup::TrustSource::OpticalFault, st.trust_source);

  const int64_t t = kStart + 100000000LL + 14 * kFrame;
  h.imu(t - 60000000LL, 0.0);
  h.imu(t - 30000000LL, 0.0);
  h.imu(t, 0.0);
  const auto ro = h.r.ingest({t, h.id++, opticalAt(t, 1.5)});
  EXPECT_TRUE(ro.accepted);
  EXPECT_EQ("SIM8_SUPPRESSED", ro.reason);
  const auto rw = h.r.ingest({t + 10000000LL, h.id++, wheelAt(t + 10000000LL, 0.5)});
  EXPECT_TRUE(rw.accepted);
  EXPECT_NE("SIM8_SUPPRESSED_WHEEL", rw.reason);

  const double vx = h.r.current().x.v.x();
  EXPECT_GT(vx, 0.30);
  EXPECT_LT(vx, 0.90);
}

// (G) Production sampling: velocity arrives at ~100 Hz while NDT is 10 Hz, so
// the last velocity sample of a 0.5 s window can trail the NDT stamp by almost
// one sample period. At 50 m/s an open-edge trapezoid loses ~0.5 m, larger
// than the 0.40 m attribution tolerance, and would veto a healthy source. The
// endpoint-closed integral must keep both sources inside the tolerance and
// still attribute a +1 m/s step to the Kistler.
TEST(Sim8Fixed, UnalignedHundredHzVelocityWindowStaysInsideTolerance)
{
  auto replay = makeReplay(calibratedConfig());
  auto& c = replay.sim8Config();
  c.enable = true;
  c.motion.enable = true;
  c.velocity.fallback = true;
  Harness h(std::move(replay));

  constexpr double kSpeed = 50.0;
  bool normal_ok = false;
  bool fault_veto = false;
  bool fault_trust = false;

  for (int i = 0; i < 45; ++i) {
    const int64_t t = kStart + 100000000LL + static_cast<int64_t>(i) * kFrame;
    const bool faulted = i >= 24 && i < 34;
    // 9 samples over [t-0.09, t-0.01]: a 10 ms trailing edge remains when the
    // NDT frame at t closes the 0.5 s window.
    for (int k = 0; k < 9; ++k) {
      const int64_t ts = t - 90000000LL + static_cast<int64_t>(k) * 10000000LL;
      h.imu(ts, 0.0);
      auto shadow_os = opticalAt(ts, faulted ? kSpeed + 1.0 : kSpeed);
      shadow_os.supervisor_only = true;
      const auto rso = h.r.ingest({ts, h.id++, shadow_os});
      ASSERT_TRUE(rso.accepted) << rso.reason;
      const auto ro = h.r.ingest({ts, h.id++, opticalAt(ts, faulted ? kSpeed + 1.0 : kSpeed)});
      ASSERT_TRUE(ro.accepted) << ro.reason;
      auto ws = wheelAt(ts, kSpeed);
      ws.supervisor_only = true;
      const auto rw = h.r.ingest({ts, h.id++, ws});
      ASSERT_TRUE(rw.accepted) << rw.reason;
    }
    h.imu(t, 0.0);
    const auto rz = h.r.ingest({t, h.id++,
                                goodLidar(t, {kSpeed * 0.1 * i, 0.0, 0.0})});
    ASSERT_TRUE(rz.accepted) << rz.reason;

    const auto& st = h.r.sim8State();
    if (i >= 8 && i < 20 && st.window_k_ok && st.window_w_ok) normal_ok = true;
    if (i >= 28 && i <= 33) {
      fault_trust = fault_trust || st.trust_source == Sup::TrustSource::OpticalFault;
      fault_veto = fault_veto || st.veto_source == Sup::Source::Kistler;
    }
  }
  EXPECT_TRUE(normal_ok) << "open-edge integration would fail the normal window";
  EXPECT_TRUE(fault_trust);
  EXPECT_TRUE(fault_veto);
}

// (F) Post-fusion correction tested on its own. The pre-fusion layer is
// deliberately blind here: the supervisor shadow taps keep reporting the true
// 0.5 m/s while the fused Kistler carries a +1 m/s bias. At the same time the
// NDT is held for 0.9 s through the manager's config-gated rejection injection
// -- the design's "fusion gain small / NDT not applied" condition. The NDT
// itself remains correct. This is the brief's controlled-perturbation setup,
// so the drift cannot be attributed to the protection path. C2 must enter the
// bounded recovery, cap every correction at c_max, and bring the position back
// to the NDT trajectory once the correct frames return.
TEST(Sim8Fixed, PredictionDriftRecoveredByC2)
{
  Manager::Config lidar = calibratedConfig();
  lidar.sim7_quality_reject.enable = true;
  lidar.sim7_quality_reject.start_s = 0.6;
  lidar.sim7_quality_reject.end_s = 1.5;
  auto replay = makeReplay(lidar);
  auto& c = replay.sim8Config();
  c.enable = true;
  c.motion.enable = true;
  c.velocity.fallback = true;
  c.recovery.enable = true;
  Harness h(std::move(replay));

  constexpr int kFaultStart = 6;
  constexpr int kFaultEnd = 16;  // 1.0 s: +1 m/s Kistler, NDT held 0.9 s
  bool engaged = false;
  bool saw_step = false;
  double max_step = 0.0;

  for (int i = 0; i < 40; ++i) {
    const bool faulted = i >= kFaultStart && i < kFaultEnd;
    // During the fault the velocity manager would suppress Wheel behind a
    // fused 1 m/s Kistler, so no physical Wheel event reaches the filter.
    h.frame(i, faulted ? 1.5 : 0.5, 0.5, {0.05 * i, 0.0, 0.0},
            0.0, 1.0, nullptr, 0.5, faulted);
    const auto& st = h.r.sim8State();
    // Recovering is a same-call transient (entry and the accepted step occur
    // in one frame), so the observable marks are Confirming and the step.
    if (st.phase == Sup::Phase::Recovering ||
        st.phase == Sup::Phase::Confirming)
      engaged = true;
    if (st.last_action == Sup::Action::InflateStep &&
        st.last_accepted_stamp_ns == kStart + 100000000LL + i * kFrame) {
      saw_step = true;
      engaged = true;
      max_step = std::max(max_step, st.last_c_actual);
    }
  }

  EXPECT_TRUE(engaged) << "C2 never engaged the bounded recovery";
  EXPECT_TRUE(saw_step);
  EXPECT_LE(max_step, 0.30 * 1.05 + 1e-9)
      << "bounded correction must respect c_max";
  EXPECT_NE(Sup::Phase::Ambiguous, h.r.sim8State().phase);
  EXPECT_LT(std::abs(h.r.current().x.p.x() - 0.05 * 39), 0.45)
      << "position must return to the NDT trajectory";
  EXPECT_GT(h.r.current().x.v.x(), 0.30);
  EXPECT_LT(h.r.current().x.v.x(), 0.80);
}
