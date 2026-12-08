#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <string>

#include "eskf_localizer/kalman_filter/covariance.hpp"
#include "eskf_localizer/manager/lidar_observation_manager.hpp"
#include "eskf_localizer/measurements/lidar_pose.hpp"
#include "eskf_localizer/sim8_credibility_supervisor.hpp"

using namespace eskf_localizer;

namespace {
using Sup = Sim8CredibilitySupervisor;
using Manager = LidarObservationManager;

std::string text(const std::array<char, 48>& r) { return std::string(r.data()); }

Sup::Config c2Config()
{
  Sup::Config c;
  c.enable = true;
  c.recovery.enable = true;
  return c;
}

Estimate estimateAt(int64_t t, double p_var = 0.01)
{
  Estimate e;
  e.x.stamp_ns = t;
  e.x.R = Eigen::Matrix3d::Identity();
  e.P = Matrix15::Zero();
  e.P(0, 0) = p_var;
  e.P(1, 1) = p_var;
  return e;
}

LidarPoseMeasurement goodLidar(int64_t t)
{
  LidarPoseMeasurement z;
  z.stamp_ns = t;
  z.p_base = Eigen::Vector3d::Zero();
  z.R_base = Eigen::Matrix3d::Identity();
  z.matcher_valid = true;
  z.converged = true;
  z.fitness = 1.0;
  z.backend = "cpu_ndt_omp";
  return z;
}

Manager::Decision usableDecision()
{
  Manager::Decision d;
  d.quality = Manager::Quality::Good;
  d.reason = "CALIBRATED_FIXED";
  d.usable = true;
  d.base_R = Eigen::Matrix<double, 6, 6>::Identity();
  d.base_R(0, 0) = d.base_R(1, 1) = d.base_R(2, 2) = 0.25;
  d.R = d.base_R;
  return d;
}

Sup::LidarEvidence evidenceFor(const Eigen::Vector2d& rxy)
{
  Sup::LidarEvidence ev;
  ev.prior_base = Eigen::Vector3d::Zero();
  ev.prior_yaw = 0.0;
  ev.r_xy = Eigen::Vector3d(rxy.x(), rxy.y(), 0.0);
  ev.r_yaw = 0.0;
  ev.residual_norm = rxy.norm();
  ev.residual_valid = true;
  ev.base_nis = 1.0;
  return ev;
}

/// A Watching state with all entry guards satisfied; the recovery history is
/// empty so persistence still needs two guarded frames.
Sup::State watchingState(int64_t t, const Eigen::Vector2d& dp)
{
  Sup::State s;
  s.phase = Sup::Phase::Watching;
  s.watch_since_ns = t - 100000000LL;
  s.rho_p = Sup::Credibility::Suspect;
  s.trust_source = Sup::TrustSource::Agree;
  s.trust_valid = true;
  s.vel_mu_valid = false;
  s.d_P_candidate = {dp.x(), dp.y()};
  s.d_P_candidate_valid = true;
  s.frame_matcher_ok = true;
  s.frame_cov_ok = true;
  s.frame_r_yaw = 0.0;
  s.frame_motion_valid = true;
  s.frame_motion_k_ok = true;
  s.frame_motion_w_ok = true;
  s.frame_motion_cons_ok = true;
  s.frame_motion_trust_ok = true;
  s.motion_ok = true;
  s.prev_prior_valid = true;
  s.prev_prior_stamp_ns = t - 100000000LL;
  return s;
}
} // namespace

// ---------------------------------------------------------------------------
// Entry: two guarded Watching frames (2/3 persistence) freeze d_P_init and emit
// the bounded inflation command with β from §4.6.
// ---------------------------------------------------------------------------
TEST(Sim8C2Supervisor, EntersAfterPersistenceAndComputesBoundedBeta)
{
  Sup sup(c2Config());
  const int64_t t = 1000000000LL;
  Sup::State s = watchingState(t, Eigen::Vector2d(0.78, 0.0));
  const auto d = usableDecision();
  const auto z = goodLidar(t);
  auto ev = evidenceFor(Eigen::Vector2d(-0.78, 0.0));
  Manager::State ls;
  const Estimate e = estimateAt(t);

  const auto first = sup.recoveryCommand(e, z, d, ev, ls, s);
  EXPECT_FALSE(first.active);
  EXPECT_EQ(s.phase, Sup::Phase::Watching);
  EXPECT_TRUE(s.d_P_candidate_valid);

  const auto second = sup.recoveryCommand(e, z, d, ev, ls, s);
  EXPECT_TRUE(second.active);
  EXPECT_TRUE(second.enter);
  EXPECT_NEAR(second.u.x(), 1.0, 1e-12);
  EXPECT_NEAR(second.u.y(), 0.0, 1e-12);
  EXPECT_NEAR(second.c_max, 0.30, 1e-12);
  // β = c_max·r_u/(|r_long|−c_max) − p_u
  EXPECT_NEAR(second.beta, 0.30 * 0.25 / (0.78 - 0.30) - 0.01, 1e-12);
  EXPECT_EQ(s.phase, Sup::Phase::Recovering);
  EXPECT_NEAR(s.d_P_init[0], 0.78, 1e-12);
  EXPECT_NEAR(s.d_P_init[1], 0.0, 1e-12);
  EXPECT_NEAR(s.d_P_rem[0], 0.78, 1e-12);
  EXPECT_DOUBLE_EQ(s.corr_total, 0.0);
  EXPECT_EQ(s.recovery_since_ns, t);
  EXPECT_NEAR(s.last_beta, second.beta, 1e-12);
  EXPECT_NEAR(s.last_c_max, 0.30, 1e-12);
}

// The signed axis follows the frozen drift direction.
TEST(Sim8C2Supervisor, NegativeDriftSignsAxis)
{
  Sup sup(c2Config());
  const int64_t t = 2000000000LL;
  Sup::State s = watchingState(t, Eigen::Vector2d(-0.78, 0.0));
  const auto d = usableDecision();
  const auto z = goodLidar(t);
  auto ev = evidenceFor(Eigen::Vector2d(0.78, 0.0));
  Manager::State ls;
  const Estimate e = estimateAt(t);

  sup.recoveryCommand(e, z, d, ev, ls, s);
  const auto cmd = sup.recoveryCommand(e, z, d, ev, ls, s);
  EXPECT_TRUE(cmd.active);
  EXPECT_NEAR(cmd.u.x(), -1.0, 1e-12);
  EXPECT_NEAR(cmd.beta, 0.30 * 0.25 / (0.78 - 0.30) - 0.01, 1e-12);
}

// ---------------------------------------------------------------------------
// Entry gates: drift below the band, lateral drift, magnitude mismatch and a
// suspect NDT side must all stay in Watching with no command.
// ---------------------------------------------------------------------------
TEST(Sim8C2Supervisor, BelowBandStaysWatching)
{
  Sup sup(c2Config());
  const int64_t t = 3000000000LL;
  Sup::State s = watchingState(t, Eigen::Vector2d(0.30, 0.0));
  const auto d = usableDecision();
  const auto z = goodLidar(t);
  auto ev = evidenceFor(Eigen::Vector2d(-0.30, 0.0));
  Manager::State ls;
  const Estimate e = estimateAt(t);

  for (int i = 0; i < 4; ++i) {
    const auto cmd = sup.recoveryCommand(e, z, d, ev, ls, s);
    EXPECT_FALSE(cmd.active);
  }
  EXPECT_EQ(s.phase, Sup::Phase::Watching);
}

TEST(Sim8C2Supervisor, LateralDriftRejected)
{
  Sup sup(c2Config());
  const int64_t t = 4000000000LL;
  Sup::State s = watchingState(t, Eigen::Vector2d(0.78, 0.40));
  const auto d = usableDecision();
  const auto z = goodLidar(t);
  auto ev = evidenceFor(Eigen::Vector2d(-0.78, -0.40));
  Manager::State ls;
  const Estimate e = estimateAt(t);

  for (int i = 0; i < 4; ++i) {
    const auto cmd = sup.recoveryCommand(e, z, d, ev, ls, s);
    EXPECT_FALSE(cmd.active);
  }
  EXPECT_EQ(s.phase, Sup::Phase::Watching);
}

TEST(Sim8C2Supervisor, MagnitudeMismatchRejected)
{
  Sup sup(c2Config());
  const int64_t t = 5000000000LL;
  Sup::State s = watchingState(t, Eigen::Vector2d(0.78, 0.0));
  const auto d = usableDecision();
  const auto z = goodLidar(t);
  auto ev = evidenceFor(Eigen::Vector2d(-0.20, 0.0));
  Manager::State ls;
  const Estimate e = estimateAt(t);

  for (int i = 0; i < 4; ++i) {
    const auto cmd = sup.recoveryCommand(e, z, d, ev, ls, s);
    EXPECT_FALSE(cmd.active);
  }
  EXPECT_EQ(s.phase, Sup::Phase::Watching);
}

TEST(Sim8C2Supervisor, SuspectNdtSideRejected)
{
  Sup sup(c2Config());
  const int64_t t = 6000000000LL;
  Sup::State s = watchingState(t, Eigen::Vector2d(0.78, 0.0));
  s.frame_r_yaw = 0.05;  // > 1 deg: rho_l Suspect
  const auto d = usableDecision();
  const auto z = goodLidar(t);
  auto ev = evidenceFor(Eigen::Vector2d(-0.78, 0.0));
  ev.r_yaw = 0.05;
  Manager::State ls;
  const Estimate e = estimateAt(t);

  for (int i = 0; i < 4; ++i) {
    const auto cmd = sup.recoveryCommand(e, z, d, ev, ls, s);
    EXPECT_FALSE(cmd.active);
  }
  EXPECT_EQ(s.phase, Sup::Phase::Watching);
}

// ---------------------------------------------------------------------------
// Recovering: residual collapse enters Confirming; attribution loss and the
// 1 s episode limit enter Ambiguous.
// ---------------------------------------------------------------------------
TEST(Sim8C2Supervisor, ResidualCollapseEntersConfirming)
{
  Sup sup(c2Config());
  const int64_t t = 7000000000LL;
  Sup::State s = watchingState(t, Eigen::Vector2d(0.78, 0.0));
  s.phase = Sup::Phase::Recovering;
  s.d_P_init = {0.78, 0.0};
  s.d_P_rem = {0.50, 0.0};
  s.recovery_since_ns = t - 200000000LL;
  const auto d = usableDecision();
  const auto z = goodLidar(t);
  auto ev = evidenceFor(Eigen::Vector2d(-0.20, 0.0));
  Manager::State ls;
  const Estimate e = estimateAt(t);

  const auto cmd = sup.recoveryCommand(e, z, d, ev, ls, s);
  EXPECT_FALSE(cmd.active);
  EXPECT_EQ(s.phase, Sup::Phase::Confirming);
  EXPECT_EQ(s.confirm_count, 0);
  EXPECT_EQ(s.confirm_since_ns, t);
}

TEST(Sim8C2Supervisor, ResidualBelowRemainingEntersConfirming)
{
  Sup sup(c2Config());
  const int64_t t = 8000000000LL;
  Sup::State s = watchingState(t, Eigen::Vector2d(0.78, 0.0));
  s.phase = Sup::Phase::Recovering;
  s.d_P_init = {0.78, 0.0};
  s.d_P_rem = {0.20, 0.0};
  s.recovery_since_ns = t - 100000000LL;
  const auto d = usableDecision();
  const auto z = goodLidar(t);
  auto ev = evidenceFor(Eigen::Vector2d(-0.45, 0.0));
  Manager::State ls;
  const Estimate e = estimateAt(t);

  const auto cmd = sup.recoveryCommand(e, z, d, ev, ls, s);
  EXPECT_FALSE(cmd.active);
  EXPECT_EQ(s.phase, Sup::Phase::Confirming);
}

TEST(Sim8C2Supervisor, AttributionLossGoesAmbiguous)
{
  Sup sup(c2Config());
  const int64_t t = 9000000000LL;
  Sup::State s = watchingState(t, Eigen::Vector2d(0.78, 0.0));
  s.phase = Sup::Phase::Recovering;
  s.d_P_init = {0.78, 0.0};
  s.d_P_rem = {0.78, 0.0};
  s.recovery_since_ns = t - 200000000LL;
  const auto d = usableDecision();
  const auto z = goodLidar(t);
  auto ev = evidenceFor(Eigen::Vector2d(0.0, -0.60));  // orthogonal to the freeze
  Manager::State ls;
  const Estimate e = estimateAt(t);

  const auto cmd = sup.recoveryCommand(e, z, d, ev, ls, s);
  EXPECT_FALSE(cmd.active);
  EXPECT_EQ(s.phase, Sup::Phase::Ambiguous);
  EXPECT_NE(text(s.reject_reason).find("SIM8_RECOVERY_ATTRIBUTION_LOST"),
            std::string::npos);
}

TEST(Sim8C2Supervisor, RecoveryTimeLimitGoesAmbiguous)
{
  Sup sup(c2Config());
  const int64_t t = 10000000000LL;
  Sup::State s = watchingState(t, Eigen::Vector2d(0.78, 0.0));
  s.phase = Sup::Phase::Recovering;
  s.d_P_init = {0.78, 0.0};
  s.d_P_rem = {0.70, 0.0};
  s.recovery_since_ns = t - 1100000000LL;  // > 1.0 s
  const auto d = usableDecision();
  const auto z = goodLidar(t);
  auto ev = evidenceFor(Eigen::Vector2d(-0.70, 0.0));
  Manager::State ls;
  const Estimate e = estimateAt(t);

  const auto cmd = sup.recoveryCommand(e, z, d, ev, ls, s);
  EXPECT_FALSE(cmd.active);
  EXPECT_EQ(s.phase, Sup::Phase::Ambiguous);
  EXPECT_NE(text(s.reject_reason).find("SIM8_RECOVERY_LIMIT"), std::string::npos);
}

// While Recovering with a valid attribution the command carries β and c_max.
TEST(Sim8C2Supervisor, RecoveringEmitsInflationCommand)
{
  Sup sup(c2Config());
  const int64_t t = 11000000000LL;
  Sup::State s = watchingState(t, Eigen::Vector2d(0.78, 0.0));
  s.phase = Sup::Phase::Recovering;
  s.d_P_init = {0.78, 0.0};
  s.d_P_rem = {0.60, 0.0};
  s.recovery_since_ns = t - 200000000LL;
  const auto d = usableDecision();
  const auto z = goodLidar(t);
  auto ev = evidenceFor(Eigen::Vector2d(-0.60, 0.0));
  Manager::State ls;
  const Estimate e = estimateAt(t);

  const auto cmd = sup.recoveryCommand(e, z, d, ev, ls, s);
  EXPECT_TRUE(cmd.active);
  EXPECT_FALSE(cmd.enter);
  EXPECT_NEAR(cmd.u.x(), 1.0, 1e-12);
  EXPECT_NEAR(cmd.c_max, 0.30, 1e-12);
  EXPECT_NEAR(cmd.beta, 0.30 * 0.25 / (0.60 - 0.30) - 0.01, 1e-12);
}

// ---------------------------------------------------------------------------
// Confirming: baseline updates, two clean accepted frames return to Tracking;
// a rejected frame or a base-NIS above the soft gate enters Ambiguous.
// ---------------------------------------------------------------------------
TEST(Sim8C2Supervisor, ConfirmingRequiresTwoCleanFrames)
{
  Sup sup(c2Config());
  const int64_t t = 12000000000LL;
  Sup::State s = watchingState(t, Eigen::Vector2d(0.78, 0.0));
  s.phase = Sup::Phase::Confirming;
  s.frame_prior_stamp_ns = t;
  s.frame_motion_trust_ok = true;
  const Estimate post = estimateAt(t);

  UpdateResult ok;
  ok.accepted = true;
  ok.base_nis = 1.0;
  sup.onLidarApplied(ok, post, Eigen::Vector3d::Zero(), s);
  EXPECT_EQ(s.phase, Sup::Phase::Confirming);
  EXPECT_EQ(s.confirm_count, 1u);

  sup.onLidarApplied(ok, post, Eigen::Vector3d::Zero(), s);
  EXPECT_EQ(s.phase, Sup::Phase::Tracking);
}

TEST(Sim8C2Supervisor, ConfirmingRejectedFrameGoesAmbiguous)
{
  Sup sup(c2Config());
  const int64_t t = 13000000000LL;
  Sup::State s = watchingState(t, Eigen::Vector2d(0.78, 0.0));
  s.phase = Sup::Phase::Confirming;
  s.frame_prior_stamp_ns = t;
  s.frame_motion_trust_ok = true;
  const Estimate post = estimateAt(t);

  UpdateResult bad;
  bad.accepted = true;
  bad.base_nis = 9.0;
  sup.onLidarApplied(bad, post, Eigen::Vector3d::Zero(), s);
  EXPECT_EQ(s.phase, Sup::Phase::Ambiguous);
  EXPECT_EQ(s.confirm_count, 0u);
}

// ---------------------------------------------------------------------------
// Ambiguous latch clears only after 5 s of clean NDT evidence.
// ---------------------------------------------------------------------------
TEST(Sim8C2Supervisor, AmbiguousLatchClearsAfterFiveCleanSeconds)
{
  Sup sup(c2Config());
  const int64_t t = 14000000000LL;
  Sup::State s = watchingState(t, Eigen::Vector2d(0.78, 0.0));
  s.phase = Sup::Phase::Ambiguous;
  s.ambiguous_since_ns = t - 4000000000LL;
  const auto d = usableDecision();
  const auto z = goodLidar(t);
  auto ev = evidenceFor(Eigen::Vector2d(-0.10, 0.0));
  Manager::State ls;
  const Estimate e = estimateAt(t);

  auto cmd = sup.recoveryCommand(e, z, d, ev, ls, s);
  EXPECT_FALSE(cmd.active);
  EXPECT_EQ(s.phase, Sup::Phase::Ambiguous);  // only 4 s elapsed

  s.ambiguous_since_ns = t - 5100000000LL;
  cmd = sup.recoveryCommand(e, z, d, ev, ls, s);
  EXPECT_FALSE(cmd.active);
  EXPECT_EQ(s.phase, Sup::Phase::Tracking);
}

// ---------------------------------------------------------------------------
// onRecoveryAccepted: d_P_rem/corr_total bookkeeping, residual stop and the
// 2.0 m cumulative correction limit.
// ---------------------------------------------------------------------------
TEST(Sim8C2Supervisor, AcceptedStepAdvancesRemainingAndStopsOnResidual)
{
  Sup sup(c2Config());
  const int64_t t = 15000000000LL;
  Sup::State s;
  s.phase = Sup::Phase::Recovering;
  s.d_P_init = {0.78, 0.0};
  s.d_P_rem = {0.78, 0.0};
  s.recovery_since_ns = 0;

  sup.onRecoveryAccepted(Eigen::Vector2d(-0.25, 0.0), 0.30, 0.10, t, s);
  EXPECT_EQ(s.phase, Sup::Phase::Recovering);
  EXPECT_NEAR(s.d_P_rem[0], 0.53, 1e-12);
  EXPECT_NEAR(s.corr_total, 0.25, 1e-12);
  EXPECT_EQ(s.last_action, Sup::Action::InflateStep);
  EXPECT_NEAR(s.last_c_actual, 0.25, 1e-12);

  sup.onRecoveryAccepted(Eigen::Vector2d(-0.25, 0.0), 0.30, 0.10, t, s);
  EXPECT_EQ(s.phase, Sup::Phase::Confirming);
  EXPECT_NEAR(s.d_P_rem[0], 0.28, 1e-12);
  EXPECT_NEAR(s.corr_total, 0.50, 1e-12);
}

TEST(Sim8C2Supervisor, CumulativeCorrectionLimitGoesAmbiguous)
{
  Sup sup(c2Config());
  const int64_t t = 16000000000LL;
  Sup::State s;
  s.phase = Sup::Phase::Recovering;
  s.d_P_init = {5.0, 0.0};
  s.d_P_rem = {5.0, 0.0};
  s.recovery_since_ns = 0;

  for (int i = 0; i < 8; ++i) {
    sup.onRecoveryAccepted(Eigen::Vector2d(-0.25, 0.0), 0.30, 0.10, t, s);
  }
  EXPECT_EQ(s.phase, Sup::Phase::Ambiguous);
  EXPECT_NEAR(s.corr_total, 2.0, 1e-12);
  EXPECT_NEAR(s.d_P_rem[0], 3.0, 1e-12);
}
