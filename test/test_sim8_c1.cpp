#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <variant>

#include "eskf_localizer/delayed_replay.hpp"
#include "eskf_localizer/kalman_filter/covariance.hpp"
#include "eskf_localizer/manager/lidar_observation_manager.hpp"
#include "eskf_localizer/manager/velocity_input_manager.hpp"
#include "eskf_localizer/measurements/lidar_pose.hpp"
#include "eskf_localizer/sim8_credibility_supervisor.hpp"

using namespace eskf_localizer;

namespace {
using Sup = Sim8CredibilitySupervisor;
using Manager = LidarObservationManager;

std::string text(const std::array<char, 48>& r) { return std::string(r.data()); }

Sup::Config enabledConfig()
{
  Sup::Config c;
  c.enable = true;
  return c;
}

Estimate estimateAt(int64_t t)
{
  Estimate e;
  e.x.stamp_ns = t;
  e.P = Matrix15::Identity() * 0.01;
  return e;
}

LidarPoseMeasurement goodLidar(int64_t t, const Eigen::Vector3d& p = Eigen::Vector3d::Zero())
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

Manager::Config adaptiveConfig()
{
  Manager::Config c;
  c.mode = Manager::Mode::QualityAdaptive;
  c.fitness_backend = "cpu_ndt_omp";
  return c;
}

DelayedReplay makeReplay()
{
  Estimate e;
  e.x.stamp_ns = 1000000000LL;
  e.P = initialCovariance();
  ImuSample held;
  held.stamp_ns = e.x.stamp_ns;
  held.force = Eigen::Vector3d(0.0, 0.0, 9.80665);
  return DelayedReplay(e, held, ImuNoise{}, Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                       Eigen::Matrix3d::Identity());
}

OpticalVelocityMeasurement opticalAt(int64_t t, double x, double y)
{
  OpticalVelocityMeasurement m;
  m.stamp_ns = t;
  m.xy = Eigen::Vector2d(x, y);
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

/// Drive one consistent 10 Hz frame: optical=wheel=0.5 m/s, raw NDT advancing
/// 0.05 m per frame. Reaches 2/3 motion persistence by frame index 2.
void driveFrame(Sup& sup, Sup::State& st, Manager::State& ls, int i,
                const Manager::Decision& d, bool sentinel = false,
                bool matcher_valid = true)
{
  const int64_t t = 1000000000LL + static_cast<int64_t>(i) * 100000000LL;
  sup.onOptical(t, 0.5, 0.0, st);
  sup.onWheel(t, 0.5, st);
  auto z = goodLidar(t, Eigen::Vector3d(0.05 * i, 0.0, 0.0));
  z.covariance_sentinel = sentinel;
  z.matcher_valid = matcher_valid;
  Sup::LidarEvidence ev;
  ev.prior_base = z.p_base;
  ev.prior_yaw = 0.0;
  ev.residual_valid = true;
  ev.residual_norm = 0.0;
  ev.base_nis = 0.5;
  sup.onLidarPreview(estimateAt(t), z, d, ev, ls, st);
}
} // namespace

// ---------------------------------------------------------------------------
// Manager: base_nis is the full 6D NIS under the configured base R, before the
// monitor scaling/isolation and for frames the manager later rejects.
// ---------------------------------------------------------------------------
TEST(Sim8C1Manager, BaseNisIsBaseRNotScaled)
{
  auto c = adaptiveConfig();
  c.monitor.enable = true;
  Manager m(c);
  const LidarPoseObservation model(Eigen::Vector3d::Zero());
  auto e = estimateAt(1000000000LL);
  Manager::State s;
  auto z = goodLidar(1000000000LL, Eigen::Vector3d(1.0, 0.0, 0.0));
  const Manager::Decision d = m.evaluate(e.x, z);
  auto full = model.linearize(e.x, z);
  full.R = d.base_R;
  const Eigen::MatrixXd S = full.H * e.P * full.H.transpose() + full.R;
  const double expected = full.residual.dot(S.ldlt().solve(full.residual));

  const auto out = m.update(e, z, model, s);
  EXPECT_TRUE(std::isfinite(out.base_nis));
  EXPECT_NEAR(out.base_nis, expected, 1e-9);

  // A later-rejected frame still reports the pre-monitor base-R statistic.
  auto e2 = estimateAt(1000000000LL);
  Manager::State s2;
  auto bad = goodLidar(1000000000LL, Eigen::Vector3d(4.0, 0.0, 0.0));
  const auto bad_decision = m.evaluate(e2.x, bad);
  auto bad_full = model.linearize(e2.x, bad);
  bad_full.R = bad_decision.base_R;
  const Eigen::MatrixXd Sbad = bad_full.H * e2.P * bad_full.H.transpose() + bad_full.R;
  const double bad_expected = bad_full.residual.dot(Sbad.ldlt().solve(bad_full.residual));
  const auto rejected = m.update(e2, bad, model, s2);
  EXPECT_FALSE(rejected.accepted);
  EXPECT_NEAR(rejected.base_nis, bad_expected, 1e-9);
  EXPECT_GT(rejected.base_nis, 6.0);
}

// ---------------------------------------------------------------------------
// Manager: monitor bypass skips only the action scaling and only when the
// monitor is faulted and base_nis <= 6.0 with non-Suspect quality.
// ---------------------------------------------------------------------------
TEST(Sim8C1Manager, MonitorBypassGatesOnFaultAndBaseNis)
{
  auto c = adaptiveConfig();
  c.monitor.enable = true;
  c.monitor.isolate = false;
  Manager m(c);
  const LidarPoseObservation model(Eigen::Vector3d::Zero());

  // Small residual: base_nis <= 6. Bypass suppresses the x25 scaling.
  {
    auto e = estimateAt(1000000000LL);
    Manager::State s;
    s.monitor_faulted = true;
    s.monitor_has_last = false;
    const auto z = goodLidar(1000000000LL);
    const auto out = m.update(e, z, model, s, true);
    EXPECT_NEAR(out.base_nis, 0.0, 1e-6);
    EXPECT_NEAR(out.measurement_covariance(0, 0), 0.25, 1e-9);
    EXPECT_NE(out.quality_reason.find("_SIM8_BYPASS"), std::string::npos);
  }
  // Same state without bypass: x25 downweight sees the scaled R.
  {
    auto e = estimateAt(1000000000LL);
    Manager::State s;
    s.monitor_faulted = true;
    s.monitor_has_last = false;
    const auto z = goodLidar(1000000000LL);
    const auto out = m.update(e, z, model, s, false);
    EXPECT_NEAR(out.measurement_covariance(0, 0), 6.25, 1e-9);
  }
  // Large residual: base_nis > 6, so bypass must not engage.
  {
    auto e = estimateAt(1000000000LL);
    Manager::State s;
    s.monitor_faulted = true;
    s.monitor_has_last = false;
    const auto z = goodLidar(1000000000LL, Eigen::Vector3d(1.5, 0.0, 0.0));
    const auto out = m.update(e, z, model, s, true);
    EXPECT_GT(out.base_nis, 6.0);
    EXPECT_NEAR(out.measurement_covariance(0, 0), 6.25, 1e-9);
    EXPECT_EQ(out.quality_reason.find("_SIM8_BYPASS"), std::string::npos);
  }
}

// ---------------------------------------------------------------------------
// Manager: force_usable only converts a Suspect caused by the backend fitness.
// ---------------------------------------------------------------------------
TEST(Sim8C1Manager, ForceUsableOnlyForBackendFitnessSuspect)
{
  Manager m(adaptiveConfig());
  const LidarPoseObservation model(Eigen::Vector3d::Zero());
  auto z = goodLidar(1000000000LL);
  z.fitness = 12.0;  // >= fitness_suspect_min => Suspect
  {
    auto e = estimateAt(1000000000LL);
    Manager::State s;
    const auto out = m.update(e, z, model, s, false, false);
    EXPECT_FALSE(out.accepted);
    EXPECT_EQ(out.reason, "BACKEND_FITNESS_SUSPECT");
  }
  {
    auto e = estimateAt(1000000000LL);
    Manager::State s;
    const auto out = m.update(e, z, model, s, false, true);
    EXPECT_TRUE(out.accepted);
    EXPECT_NE(out.quality_reason.find("_SIM8_FORCED"), std::string::npos);
  }
  // A different Suspect path (SIM-7 injection) must never be forced.
  {
    auto c = adaptiveConfig();
    c.sim7_quality_reject.enable = true;
    c.sim7_quality_reject.start_s = 0.0;
    c.sim7_quality_reject.end_s = 100.0;
    Manager injected(c);
    auto e = estimateAt(1000000000LL);
    Manager::State s;
    const auto good = goodLidar(1000000000LL);
    const auto out = injected.update(e, good, model, s, false, true);
    EXPECT_FALSE(out.accepted);
    EXPECT_EQ(out.reason, "SIM7_QUALITY_REJECT_INJECTION");
  }
}

TEST(Sim8C1Manager, PreviewReusesDecision)
{
  Manager m(adaptiveConfig());
  const LidarPoseObservation model(Eigen::Vector3d::Zero());
  const auto z = goodLidar(1000000000LL, Eigen::Vector3d(0.1, -0.05, 0.02));

  auto e_preview = estimateAt(1000000000LL);
  Manager::State s_preview;
  const auto d = m.evaluate(e_preview.x, z);
  const auto a = m.update(e_preview, z, model, s_preview, false, false, &d);

  auto e_plain = estimateAt(1000000000LL);
  Manager::State s_plain;
  const auto b = m.update(e_plain, z, model, s_plain);

  EXPECT_EQ(a.accepted, b.accepted);
  EXPECT_EQ(a.reason, b.reason);
  EXPECT_TRUE(e_preview.P.isApprox(e_plain.P, 0.0));
  EXPECT_TRUE(e_preview.x.p.isApprox(e_plain.x.p, 0.0));
}

// ---------------------------------------------------------------------------
// Replay: normal + shadow share a Header; duplicate shadows are rejected;
// shadows never propagate, linearize or update the estimate/manager state.
// ---------------------------------------------------------------------------
TEST(Sim8C1Replay, ShadowAndNormalShareStampButDuplicateShadowRejected)
{
  auto replay = makeReplay();
  const auto normal = opticalAt(1030000000LL, 1.0, 0.1);
  OpticalVelocityMeasurement shadow = normal;
  shadow.supervisor_only = true;

  ASSERT_TRUE(replay.ingest({normal.stamp_ns, 1, normal}).accepted);
  const Estimate after_normal = replay.current();
  const auto lidar_after_normal = replay.lidarState();

  auto r = replay.ingest({shadow.stamp_ns, 2, shadow});
  EXPECT_TRUE(r.accepted);
  EXPECT_EQ(r.reason, "SIM8_SHADOW_ONLY");
  const Estimate after_shadow = replay.current();
  EXPECT_EQ((after_shadow.x.p - after_normal.x.p).squaredNorm(), 0.0);
  EXPECT_EQ((after_shadow.x.v - after_normal.x.v).squaredNorm(), 0.0);
  EXPECT_EQ((after_shadow.P - after_normal.P).squaredNorm(), 0.0);
  EXPECT_EQ(after_shadow.x.stamp_ns, after_normal.x.stamp_ns);
  const auto lidar_after_shadow = replay.lidarState();
  EXPECT_EQ(lidar_after_shadow.last_stamp_ns, lidar_after_normal.last_stamp_ns);

  OpticalVelocityMeasurement duplicate = shadow;
  const auto dup = replay.ingest({duplicate.stamp_ns, 3, duplicate});
  EXPECT_FALSE(dup.accepted);
  EXPECT_EQ(dup.reason, "DUPLICATE_HEADER_STAMP");
}

TEST(Sim8C1Replay, ShadowBeforeNormalSameStampBothAccepted)
{
  auto replay = makeReplay();
  replay.sim8Config().enable = true;
  const auto normal = opticalAt(1030000000LL, 1.0, 0.1);
  auto shadow = normal;
  shadow.supervisor_only = true;

  // Production order: StateEstimator submits the shadow tap before dispatch.
  const auto sr = replay.ingest({shadow.stamp_ns, 1, shadow});
  ASSERT_TRUE(sr.accepted);
  EXPECT_EQ(sr.reason, "SIM8_SHADOW_ONLY");
  const auto nr = replay.ingest({normal.stamp_ns, 2, normal});
  ASSERT_TRUE(nr.accepted);
  EXPECT_EQ(nr.reason.rfind("KISTLER:", 0), 0u);

  const auto st = replay.sim8State();
  ASSERT_EQ(st.optical_velocity_count, 1u);
  const size_t idx = (st.optical_velocity_head + st.optical_velocity.size() - 1) %
                     st.optical_velocity.size();
  EXPECT_NEAR(st.optical_velocity[idx].vx, 1.0, 1e-12);
  EXPECT_NEAR(st.optical_velocity[idx].vy, 0.1, 1e-12);
  EXPECT_EQ(replay.current().x.stamp_ns, normal.stamp_ns);
}

TEST(Sim8C1Replay, DisabledShadowDoesNotPopulateSupervisor)
{
  auto replay = makeReplay();
  OpticalVelocityMeasurement shadow = opticalAt(1010000000LL, 0.5, 0.0);
  shadow.supervisor_only = true;
  ASSERT_TRUE(replay.ingest({shadow.stamp_ns, 1, shadow}).accepted);
  EXPECT_EQ(replay.sim8State().optical_velocity_count, 0u);
}

TEST(Sim8C1Replay, EnabledShadowFeedsVelocityRingsDeterministically)
{
  auto configure = [](DelayedReplay& r) {
    auto& c = r.sim8Config();
    c.enable = true;
  };

  auto a = makeReplay();
  auto b = makeReplay();
  configure(a);
  configure(b);
  OpticalVelocityMeasurement o = opticalAt(1010000000LL, 0.5, -0.1);
  o.supervisor_only = true;
  WheelVelocityMeasurement w = wheelAt(1010000000LL, 0.5);
  w.supervisor_only = true;
  for (auto* replay : {&a, &b}) {
    ASSERT_TRUE(replay->ingest({o.stamp_ns, 1, o}).accepted);
    ASSERT_TRUE(replay->ingest({w.stamp_ns, 2, w}).accepted);
  }
  const auto sa = a.sim8State();
  const auto sb = b.sim8State();
  EXPECT_EQ(sa.optical_velocity_count, 1u);
  EXPECT_EQ(sa.wheel_velocity_count, 1u);
  EXPECT_EQ(sa.optical_velocity[0].vx, 0.5);
  EXPECT_EQ(sa.optical_velocity[0].vy, -0.1);
  EXPECT_EQ(std::memcmp(&sa, &sb, sizeof(sa)), 0);
  EXPECT_EQ((a.current().x.p - b.current().x.p).squaredNorm(), 0.0);
}

// ---------------------------------------------------------------------------
// Supervisor evidence: 2-of-3 motion persistence.
// ---------------------------------------------------------------------------
TEST(Sim8C1Supervisor, MotionOkRequiresTwoOfThreeFrames)
{
  auto c = enabledConfig();
  c.motion.enable = true;
  Sup sup(c);
  auto& st = sup.state();
  Manager::State ls;
  Manager::Decision d;
  d.quality = Manager::Quality::Good;
  d.reason = "CALIBRATED_FIXED";

  for (int i = 0; i < 3; ++i) {
    const int64_t t = 1000000000LL + static_cast<int64_t>(i) * 100000000LL;
    sup.onOptical(t, 0.5, 0.0, st);
    sup.onWheel(t, 0.5, st);
    auto z = goodLidar(t, Eigen::Vector3d(0.05 * i, 0.0, 0.0));
    Sup::LidarEvidence ev;
    ev.prior_base = z.p_base;
    ev.prior_yaw = 0.0;
    ev.residual_valid = true;
    ev.residual_norm = 0.0;
    ev.base_nis = 0.5;
    sup.onLidarPreview(estimateAt(t), z, d, ev, ls, st);
    if (i == 0) {
      EXPECT_FALSE(st.motion_ok);
    }
    if (i == 2) {
      // Frames 1 and 2 matched the motion model (frame 0 had no prior).
      EXPECT_TRUE(st.motion_ok);
    }
  }
}

// ---------------------------------------------------------------------------
// Supervisor evidence: +1 m/s Kistler fault with NDT matching Wheel.
// ---------------------------------------------------------------------------
TEST(Sim8C1Supervisor, KistlerFaultClassifiedOpticalFault)
{
  auto c = enabledConfig();
  c.motion.enable = true;
  Sup sup(c);
  auto& st = sup.state();
  Manager::State ls;
  Manager::Decision d;
  d.quality = Manager::Quality::Good;
  d.reason = "CALIBRATED_FIXED";

  constexpr double v_true = 0.5;
  for (int i = 0; i <= 8; ++i) {
    const int64_t t = 1000000000LL + static_cast<int64_t>(i) * 100000000LL;
    sup.onOptical(t, v_true + 1.0, 0.0, st);  // +1 m/s fault
    sup.onWheel(t, v_true, st);
    auto z = goodLidar(t, Eigen::Vector3d(v_true * 0.1 * i, 0.0, 0.0));
    Sup::LidarEvidence ev;
    ev.prior_base = z.p_base;
    ev.prior_yaw = 0.0;
    ev.residual_valid = true;
    ev.residual_norm = 0.0;
    ev.base_nis = 0.5;
    sup.onLidarPreview(estimateAt(t), z, d, ev, ls, st);
  }
  EXPECT_EQ(st.trust_source, Sup::TrustSource::OpticalFault);
  EXPECT_TRUE(st.trust_valid);
  EXPECT_NEAR(st.trust_vx, v_true, 1e-6);
  EXPECT_NEAR(st.vel_mu_x, 1.0, 1e-6);
  EXPECT_TRUE(st.match_wheel);
  EXPECT_FALSE(st.match_kistler);
}

// Loop8 real data delivers Kistler and Wheel at 250 Hz, not the 10 Hz the
// unit tests above use. The 0.5 s endpoint window then needs >125 samples;
// the original 64-entry rings spanned only 0.26 s, so both integrals covered
// half the window and no source could be attributed. This reproduces the
// field failure and guards the enlarged ring capacity.
TEST(Sim8C1Supervisor, KistlerFaultClassifiedOpticalFaultAt250Hz)
{
  auto c = enabledConfig();
  c.motion.enable = true;
  Sup sup(c);
  auto& st = sup.state();
  Manager::State ls;
  Manager::Decision d;
  d.quality = Manager::Quality::Good;
  d.reason = "CALIBRATED_FIXED";

  constexpr double v_true = 10.0;
  constexpr int64_t frame_ns = 50000000LL;  // 20 Hz NDT
  constexpr int64_t vel_ns = 4000000LL;     // 250 Hz velocity
  constexpr int frames = 60;                // 3 s
  for (int i = 0; i <= frames; ++i) {
    const int64_t t = 1000000000LL + static_cast<int64_t>(i) * frame_ns;
    for (int64_t vt = t - frame_ns + vel_ns; vt <= t; vt += vel_ns) {
      sup.onOptical(vt, v_true + 1.0, 0.0, st);  // +1 m/s fault
      sup.onWheel(vt, v_true, st);
    }
    const double x = v_true * 1e-9 * static_cast<double>(t - 1000000000LL);
    auto z = goodLidar(t, Eigen::Vector3d(x, 0.0, 0.0));
    Sup::LidarEvidence ev;
    ev.prior_base = z.p_base;
    ev.prior_yaw = 0.0;
    ev.residual_valid = true;
    ev.residual_norm = 0.0;
    ev.base_nis = 0.5;
    sup.onLidarPreview(estimateAt(t), z, d, ev, ls, st);
  }
  EXPECT_EQ(st.trust_source, Sup::TrustSource::OpticalFault);
  EXPECT_TRUE(st.match_wheel);
  EXPECT_FALSE(st.match_kistler);
  EXPECT_NEAR(st.window_k, -0.5, 0.05);
  EXPECT_NEAR(st.window_w, 0.0, 0.05);
}

// ---------------------------------------------------------------------------
// Both sources inside the 0.5 s window tolerance: their residuals may differ
// by more than the former 0.10 m order margin (Loop8 normal data did this at
// 30 m/s), but neither source failed its own bound, so no fault may be
// attributed and no veto may be issued.
// ---------------------------------------------------------------------------
TEST(Sim8C1Supervisor, BothInToleranceDoesNotAttributeFault)
{
  auto c = enabledConfig();
  c.motion.enable = true;
  Sup sup(c);
  auto& st = sup.state();
  Manager::State ls;
  Manager::Decision d;
  d.quality = Manager::Quality::Good;
  d.reason = "CALIBRATED_FIXED";

  for (int i = 0; i <= 8; ++i) {
    const int64_t t = 1000000000LL + static_cast<int64_t>(i) * 100000000LL;
    sup.onOptical(t, 1.15, 0.0, st);  // +0.65 m/s bias, still inside tolerance
    sup.onWheel(t, 0.5, st);
    auto z = goodLidar(t, Eigen::Vector3d(0.05 * i, 0.0, 0.0));
    Sup::LidarEvidence ev;
    ev.prior_base = z.p_base;
    ev.prior_yaw = 0.0;
    ev.residual_valid = true;
    ev.residual_norm = 0.0;
    ev.base_nis = 0.5;
    sup.onLidarPreview(estimateAt(t), z, d, ev, ls, st);
  }
  EXPECT_GT(std::abs(st.vel_mu_x), c.velocity.disagree_mps);
  EXPECT_TRUE(st.window_k_ok);
  EXPECT_TRUE(st.window_w_ok);
  EXPECT_FALSE(st.match_kistler);
  EXPECT_FALSE(st.match_wheel);
  EXPECT_EQ(st.trust_source, Sup::TrustSource::Ambiguous);
  EXPECT_FALSE(st.trust_valid);
  EXPECT_EQ(st.veto_source, Sup::Source::None);
}

// ---------------------------------------------------------------------------
// Supervisor admission flags.
// ---------------------------------------------------------------------------
TEST(Sim8C1Supervisor, SentinelAdmissionNeedsVerifiedFrame)
{
  auto c = enabledConfig();
  c.motion.enable = true;
  Sup sup(c);
  auto& st = sup.state();
  Manager::State ls;
  Manager::Decision d;
  d.quality = Manager::Quality::Good;
  d.reason = "CALIBRATED_FIXED";

  for (int i = 0; i < 3; ++i) driveFrame(sup, st, ls, i, d);
  ASSERT_TRUE(st.motion_ok);

  driveFrame(sup, st, ls, 3, d, /*sentinel=*/true);
  EXPECT_EQ(text(st.reject_reason), "SIM8_SENTINEL_ADMITTED");
  EXPECT_FALSE(st.frame_reject_sentinel_unverified);

  // An unverified matcher cannot admit a substitutable sentinel frame; the
  // replay must reject it rather than fusing the substituted fixed R (§7.7).
  driveFrame(sup, st, ls, 4, d, /*sentinel=*/true, /*matcher_valid=*/false);
  EXPECT_EQ(text(st.reject_reason), "SIM8_SENTINEL_UNVERIFIED");
  EXPECT_TRUE(st.frame_reject_sentinel_unverified);
  EXPECT_FALSE(st.frame_force_usable);
}

TEST(Sim8C1Supervisor, FitnessForceRequiresKnownRhoP)
{
  auto c = enabledConfig();
  c.motion.enable = true;
  Manager::State ls;
  Manager::Decision d;
  d.quality = Manager::Quality::Suspect;
  d.usable = false;
  d.reason = "BACKEND_FITNESS_SUSPECT";

  {
    Sup sup(c);
    auto& st = sup.state();
    for (int i = 0; i < 3; ++i) driveFrame(sup, st, ls, i, d);
    EXPECT_TRUE(st.motion_ok);
    EXPECT_NE(st.rho_p, Sup::Credibility::Unknown);
    EXPECT_TRUE(st.frame_force_usable);

    // Even a fitness Suspect with a known rho_p must not be forced when the
    // matcher is invalid (§7.4).
    driveFrame(sup, st, ls, 3, d, /*sentinel=*/false, /*matcher_valid=*/false);
    EXPECT_FALSE(st.frame_matcher_ok);
    EXPECT_FALSE(st.frame_force_usable);
  }
  {
    Sup sup(c);  // no velocity history => rho_p Unknown
    auto& st = sup.state();
    const int64_t t = 1000000000LL;
    auto z = goodLidar(t);
    Sup::LidarEvidence ev;
    ev.prior_base = z.p_base;
    ev.residual_valid = true;
    ev.residual_norm = 0.0;
    sup.onLidarPreview(estimateAt(t), z, d, ev, ls, st);
    EXPECT_EQ(st.rho_p, Sup::Credibility::Unknown);
    EXPECT_FALSE(st.frame_force_usable);
  }
}

// ---------------------------------------------------------------------------
// C1c residual watch: unexplained residual holds; a prediction drift that
// explains the residual releases the hold.
// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
// Enabled managed-LiDAR replay: normal frames populate the supervisor and an
// unexplained 1.5 m NDT jump is held (not fused) by the C1c residual gate.
// ---------------------------------------------------------------------------
TEST(Sim8C1Replay, EnabledC1cHoldsUnexplainedJump)
{
  auto replay = makeReplay();
  Manager::Config lc;
  lc.mode = Manager::Mode::CalibratedFixed;
  replay.configureLidar(lc);
  auto& sc = replay.sim8Config();
  sc.enable = true;
  sc.motion.enable = true;

  uint64_t id = 1;
  int64_t imu_t = 1000000000LL;
  auto ingestImu = [&](int64_t t) {
    ImuSample s;
    s.stamp_ns = t;
    s.force = Eigen::Vector3d(0.0, 0.0, 9.80665);
    ASSERT_TRUE(replay.ingest({t, id++, s}).accepted);
  };
  auto ingestFrame = [&](int64_t t, double x) -> ReplayResult {
    OpticalVelocityMeasurement o = opticalAt(t, 0.5, 0.0);
    o.supervisor_only = true;
    EXPECT_TRUE(replay.ingest({t, id++, o}).accepted);
    WheelVelocityMeasurement w = wheelAt(t, 0.5);
    w.supervisor_only = true;
    EXPECT_TRUE(replay.ingest({t, id++, w}).accepted);
    auto z = goodLidar(t, Eigen::Vector3d(x, 0.0, 0.0));
    return replay.ingest({t, id++, z});
  };

  ReplayResult last;
  for (int i = 1; i <= 6; ++i) {
    imu_t += 50000000LL;
    ingestImu(imu_t);
    if (i % 2 == 0) {
      last = ingestFrame(imu_t, 0.05 * (i / 2));
      ASSERT_TRUE(last.accepted);
      ASSERT_TRUE(last.update.accepted);
    }
  }
  ASSERT_EQ(replay.sim8State().optical_velocity_count, 3u);
  ASSERT_GT(replay.sim8State().raw_ndt_count, 0u);
  ASSERT_TRUE(replay.sim8State().motion_ok);
  ASSERT_GT(replay.sim8State().last_accepted_stamp_ns, 0);

  // A 1.5 m jump from the last accepted pose is inside the baseline NIS gate
  // but has no prediction-drift explanation, so C1c holds it.
  imu_t += 50000000LL;
  ingestImu(imu_t);
  imu_t += 50000000LL;
  ingestImu(imu_t);
  const auto held = ingestFrame(imu_t, 1.70);
  EXPECT_TRUE(held.accepted);
  EXPECT_EQ(held.reason, "LIDAR:SIM8_UNEXPLAINED_RESIDUAL");
  EXPECT_FALSE(held.update.accepted);
  EXPECT_TRUE(replay.sim8State().residual_hold);
  // The estimate was not dragged to the 1.7 m jump.
  EXPECT_LT(replay.current().x.p.x(), 1.0);
}

TEST(Sim8C1Supervisor, ResidualHoldOnlyWhenUnexplained)
{
  auto c = enabledConfig();
  c.motion.enable = false;
  Manager::State ls;
  Manager::Decision d;
  d.quality = Manager::Quality::Good;
  d.reason = "CALIBRATED_FIXED";

  // Unexplained: a residual step with no valid d_P candidate holds the frame.
  {
    Sup sup(c);
    auto& st = sup.state();
    const int64_t t1 = 1200000000LL;
    Sup::LidarEvidence calm;
    calm.prior_base = Eigen::Vector3d::Zero();
    calm.residual_valid = true;
    calm.residual_norm = 0.2;
    EXPECT_FALSE(sup.residualHold(estimateAt(t1), goodLidar(t1), d, calm, ls, st));

    const int64_t t2 = t1 + 100000000LL;
    Sup::LidarEvidence jump;
    jump.prior_base = Eigen::Vector3d::Zero();
    jump.residual_valid = true;
    jump.residual_norm = 1.5;
    EXPECT_TRUE(sup.residualHold(estimateAt(t2), goodLidar(t2), d, jump, ls, st));
    EXPECT_TRUE(st.residual_hold);
    EXPECT_EQ(text(st.reject_reason), "SIM8_UNEXPLAINED_RESIDUAL");
  }

  // Explained: prediction drift magnitude matches the residual.
  {
    Sup sup(c);
    auto& st = sup.state();
    const int64_t t_now = 2000000000LL;
    const int64_t t_ref = t_now - 500000000LL;
    st.pose_ring[0] = {t_ref, {0.0, 0.0, 0.0}, 0.0};
    st.pose_ring_head = 1;
    st.pose_ring_count = 1;
    sup.onOptical(t_ref, 0.0, 0.0, st);
    sup.onOptical(t_now, 0.0, 0.0, st);
    sup.onWheel(t_ref, 0.0, st);
    sup.onWheel(t_now, 0.0, st);
    st.residual_watch = true;
    st.residual_watch_since_ns = t_now - 100000000LL;

    Sup::LidarEvidence ev;
    ev.prior_base = Eigen::Vector3d(1.5, 0.0, 0.0);
    ev.residual_valid = true;
    ev.residual_norm = 1.5;
    EXPECT_FALSE(sup.residualHold(estimateAt(t_now), goodLidar(t_now), d, ev, ls, st));
    EXPECT_TRUE(st.d_P_candidate_valid);
    EXPECT_FALSE(st.residual_hold);
  }
}

// ---------------------------------------------------------------------------
// V1: zero/stuck attribution, suppression, cap, release, and Wheel fallback.
// ---------------------------------------------------------------------------
namespace {
void v1Frame(Sup& sup, Sup::State& st, Manager::State& ls, const Manager::Decision& d,
             int i, double v_opt, double v_wheel)
{
  const int64_t t = 1000000000LL + static_cast<int64_t>(i) * 100000000LL;
  sup.onOptical(t, v_opt, 0.0, st);
  sup.onWheel(t, v_wheel, st);
  auto z = goodLidar(t, Eigen::Vector3d(v_wheel * 0.1 * i, 0.0, 0.0));
  Sup::LidarEvidence ev;
  ev.prior_base = z.p_base;
  ev.prior_yaw = 0.0;
  ev.residual_valid = true;
  ev.residual_norm = 0.0;
  ev.base_nis = 0.5;
  sup.onLidarPreview(estimateAt(t), z, d, ev, ls, st);
}
} // namespace

TEST(Sim8V1Supervisor, OpticalStuckVetoesKistlerAndWheelWhenNoFallback)
{
  for (bool fallback : {false, true}) {
    auto c = enabledConfig();
    c.motion.enable = true;
    c.velocity.fallback = fallback;
    Sup sup(c);
    auto& st = sup.state();
    Manager::State ls;
    Manager::Decision d;
    d.quality = Manager::Quality::Good;
    d.reason = "CALIBRATED_FIXED";

    // Kistler stuck at zero while Wheel and NDT move at 0.8 m/s: dwell 0.5 s.
    for (int i = 0; i <= 7; ++i) v1Frame(sup, st, ls, d, i, 0.0, 0.8);
    EXPECT_EQ(st.trust_source, Sup::TrustSource::OpticalFault);
    EXPECT_EQ(st.veto_source, Sup::Source::Kistler);
    // fallback=false keeps pure IMU by also vetoing Wheel (§6.3, B4-2).
    EXPECT_EQ(st.suppress_wheel, !fallback);
    EXPECT_GT(st.suppress_until_ns, 1700000000LL);
  }
}

TEST(Sim8V1Supervisor, AgreeReleasesVetoEarly)
{
  auto c = enabledConfig();
  c.motion.enable = true;
  c.velocity.fallback = false;
  Sup sup(c);
  auto& st = sup.state();
  Manager::State ls;
  Manager::Decision d;
  d.quality = Manager::Quality::Good;
  d.reason = "CALIBRATED_FIXED";

  for (int i = 0; i <= 7; ++i) v1Frame(sup, st, ls, d, i, 0.0, 0.8);
  ASSERT_EQ(st.veto_source, Sup::Source::Kistler);
  // The 0.5 s velocity window must drain the zero-speed samples before AGREE.
  for (int i = 8; i <= 14; ++i) v1Frame(sup, st, ls, d, i, 0.8, 0.8);
  EXPECT_EQ(st.trust_source, Sup::TrustSource::Agree);
  EXPECT_EQ(st.veto_source, Sup::Source::None);
  EXPECT_FALSE(st.suppress_wheel);
}

TEST(Sim8V1Supervisor, PersistentFaultIsCappedAndLatched)
{
  auto c = enabledConfig();
  c.motion.enable = true;
  Sup sup(c);
  auto& st = sup.state();
  Manager::State ls;
  Manager::Decision d;
  d.quality = Manager::Quality::Good;
  d.reason = "CALIBRATED_FIXED";

  // Fault starts at t=0.5 s (dwell) and is held past suppress_max_s=2.0 s.
  for (int i = 0; i <= 30; ++i) v1Frame(sup, st, ls, d, i, 0.0, 0.8);
  EXPECT_TRUE(st.veto_capped);
  EXPECT_EQ(st.veto_source, Sup::Source::None);
  EXPECT_FALSE(st.suppress_wheel);
  EXPECT_EQ(st.phase, Sup::Phase::Ambiguous);
}

TEST(Sim8V1VelocityManager, OpticalVetoReleasesWheel)
{
  VelocityInputManager m;
  const auto w = wheelAt(1000000000LL, 0.8);
  m.ingestOptical(opticalAt(1000000000LL, 1.2, 0.0));
  auto suppressed = m.ingestWheel(w, /*kistler_x_fused=*/true, true);
  EXPECT_TRUE(suppressed.wheel_suppressed_by_kistler);
  EXPECT_TRUE(suppressed.events.empty());

  m.setOpticalVeto(true);
  auto released = m.ingestWheel(w, /*kistler_x_fused=*/true, true);
  EXPECT_FALSE(released.wheel_suppressed_by_kistler);
  ASSERT_EQ(released.events.size(), 1u);
  EXPECT_TRUE(std::holds_alternative<WheelVelocityMeasurement>(released.events.front()));
}

namespace {
DelayedReplay v1Replay(bool fallback)
{
  DelayedReplay r = makeReplay();
  LidarObservationManager::Config lc;
  lc.mode = LidarObservationManager::Mode::CalibratedFixed;
  r.configureLidar(lc);
  auto& c = r.sim8Config();
  c.enable = true;
  c.motion.enable = true;
  c.velocity.fallback = fallback;
  return r;
}

void v1ReplayFault(DelayedReplay& r, int frames)
{
  int64_t id = 1;
  for (int i = 0; i < frames; ++i) {
    // First event must be strictly after the initial snapshot stamp (1.0 s).
    const int64_t t = 1100000000LL + static_cast<int64_t>(i) * 100000000LL;
    // Keep the zero-order-held IMU within 2*max_interval_s (0.05 s) for
    // propagation across each 0.1 s frame.
    for (int64_t off : {84000000LL, 56000000LL, 28000000LL, 0LL}) {
      ImuSample imu;
      imu.stamp_ns = t - off;
      imu.force = Eigen::Vector3d(0.0, 0.0, 9.80665);
      const auto ri = r.ingest({imu.stamp_ns, id++, imu});
      ASSERT_TRUE(ri.accepted) << off << " " << ri.reason;
    }
    OpticalVelocityMeasurement o = opticalAt(t, 0.0, 0.0);
    o.supervisor_only = true;
    const auto ro = r.ingest({t, id++, o});
    ASSERT_TRUE(ro.accepted) << ro.reason;
    WheelVelocityMeasurement w = wheelAt(t, 0.8);
    w.supervisor_only = true;
    const auto rw = r.ingest({t, id++, w});
    ASSERT_TRUE(rw.accepted) << rw.reason;
    const auto z = goodLidar(t, Eigen::Vector3d(0.08 * i, 0.0, 0.0));
    const auto rz = r.ingest({t, id++, z});
    ASSERT_TRUE(rz.accepted) << rz.reason;
  }
}
} // namespace

TEST(Sim8V1Replay, SuppressesFaultySourceBeforeFusion)
{
  auto replay = v1Replay(/*fallback=*/false);
  v1ReplayFault(replay, 8);
  const auto st = replay.sim8State();
  ASSERT_EQ(st.veto_source, Sup::Source::Kistler);
  ASSERT_TRUE(st.suppress_wheel);

  const int64_t t2 = 1900000000LL;
  int64_t id = 100;
  for (int64_t t : std::array<int64_t, 3>{int64_t{1840000000}, int64_t{1870000000}, t2}) {
    ImuSample imu;
    imu.stamp_ns = t;
    imu.force = Eigen::Vector3d(0.0, 0.0, 9.80665);
    ASSERT_TRUE(replay.ingest({t, id++, imu}).accepted);
  }
  const auto wr = replay.ingest({t2, id++, wheelAt(t2, 0.8)});
  EXPECT_TRUE(wr.accepted);
  EXPECT_EQ(wr.reason, "SIM8_SUPPRESSED_WHEEL");
  const auto orr = replay.ingest({t2 + 10000000LL, id++, opticalAt(t2 + 10000000LL, 0.8, 0.0)});
  EXPECT_TRUE(orr.accepted);
  EXPECT_EQ(orr.reason, "SIM8_SUPPRESSED");
}

TEST(Sim8V1Replay, FallbackLetsWheelFuseWhileKistlerSuppressed)
{
  auto replay = v1Replay(/*fallback=*/true);
  v1ReplayFault(replay, 8);
  const auto st = replay.sim8State();
  ASSERT_EQ(st.veto_source, Sup::Source::Kistler);
  ASSERT_FALSE(st.suppress_wheel);

  const int64_t t2 = 1900000000LL;
  int64_t id = 100;
  for (int64_t t : std::array<int64_t, 3>{int64_t{1840000000}, int64_t{1870000000}, t2}) {
    ImuSample imu;
    imu.stamp_ns = t;
    imu.force = Eigen::Vector3d(0.0, 0.0, 9.80665);
    ASSERT_TRUE(replay.ingest({t, id++, imu}).accepted);
  }
  const auto wr = replay.ingest({t2, id++, wheelAt(t2, 0.8)});
  EXPECT_TRUE(wr.accepted);
  EXPECT_NE(wr.reason, "SIM8_SUPPRESSED_WHEEL");
  const auto orr = replay.ingest({t2 + 10000000LL, id++, opticalAt(t2 + 10000000LL, 0.8, 0.0)});
  EXPECT_TRUE(orr.accepted);
  EXPECT_EQ(orr.reason, "SIM8_SUPPRESSED");
}
