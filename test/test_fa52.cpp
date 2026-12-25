#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <ostream>
#include <unistd.h>
#include <fstream>
#include <limits>

#include "eskf_localizer/estimation/correction_smoother.hpp"
#include "eskf_localizer/estimation/ndt_profile_metadata_reader.hpp"
#include "eskf_localizer/estimation/ndt_stuck_gate.hpp"

namespace eskf_localizer {
std::ostream& operator<<(std::ostream& os, SmootherState state)
{
  return os << smootherStateName(state);
}
namespace {

NdtStuckGateConfig gateConfig()
{
  NdtStuckGateConfig c;
  c.enabled = true;
  c.min_speed_mps = 15.0;
  c.max_iterations = 8.0;
  c.max_corr_xy_m = 0.30;
  c.history_size = 10;
  c.min_history = 5;
  c.max_residual_m = 0.60;
  return c;
}

NdtStuckGateSample gateSample(int64_t stamp,
                              bool valid,
                              double iterations,
                              double corr,
                              double ox,
                              double oy,
                              double speed)
{
  NdtStuckGateSample s;
  s.stamp_ns = stamp;
  s.measurement_valid = valid;
  s.iterations = iterations;
  s.corr_xy_m = corr;
  s.offset_xy = Eigen::Vector2d(ox, oy);
  s.speed_mps = speed;
  return s;
}

TEST(NdtStuckGate, RequiresHistoryAndFlagsLowIterationOffsetJump)
{
  NdtStuckGate gate(gateConfig());
  for (int i = 0; i < 4; ++i) {
    const auto d = gate.evaluate(
        gateSample(1000000000LL + i * 50000000LL, true, 25, 0.05, 1.0, 0.2, 40.0));
    EXPECT_FALSE(d.suspect);
    EXPECT_FALSE(d.evaluated);
  }
  ASSERT_EQ(gate.historySize(), 4u);
  auto d = gate.evaluate(
      gateSample(1000000000LL + 4 * 50000000LL, true, 25, 0.05, 1.0, 0.2, 40.0));
  EXPECT_FALSE(d.suspect);
  ASSERT_EQ(gate.historySize(), 5u);

  d = gate.evaluate(gateSample(1000000000LL + 5 * 50000000LL, true, 4, 0.05, 1.9, 0.2, 40.0));
  EXPECT_TRUE(d.suspect);
  EXPECT_TRUE(d.evaluated);
  EXPECT_NEAR(d.median_offset_x_m, 1.0, 1e-12);
  EXPECT_NEAR(d.residual_m, 0.9, 1e-12);
  EXPECT_EQ(gate.historySize(), 5u);

  // A normal high-speed scan with many iterations and large corr is never rejected.
  d = gate.evaluate(gateSample(1000000000LL + 6 * 50000000LL, true, 30, 0.05, 2.5, 0.2, 40.0));
  EXPECT_FALSE(d.suspect);
  EXPECT_TRUE(d.evaluated);
  EXPECT_EQ(gate.historySize(), 6u);

  // Low speed or invalid scans neither trigger nor enter the history.
  d = gate.evaluate(gateSample(1000000000LL + 7 * 50000000LL, true, 4, 0.05, 9.0, 9.0, 5.0));
  EXPECT_FALSE(d.suspect);
  EXPECT_FALSE(d.high_speed_valid);
  EXPECT_EQ(gate.historySize(), 6u);
  d = gate.evaluate(gateSample(1000000000LL + 8 * 50000000LL, false, 4, 0.05, 9.0, 9.0, 40.0));
  EXPECT_FALSE(d.suspect);
  EXPECT_EQ(gate.historySize(), 6u);

  // History prunes to its configured length.
  for (int i = 0; i < 12; ++i) {
    gate.evaluate(gateSample(2000000000LL + i * 50000000LL, true, 25, 0.05, 1.0, 0.2, 40.0));
  }
  EXPECT_EQ(gate.historySize(), 10u);
  gate.reset();
  EXPECT_EQ(gate.historySize(), 0u);
}

TEST(NdtStuckGate, ConfigValidation)
{
  std::string why;
  auto c = gateConfig();
  EXPECT_TRUE(c.valid(why));
  c.min_history = 11;
  EXPECT_FALSE(c.valid(why));
  c = gateConfig();
  c.max_residual_m = 0.0;
  EXPECT_FALSE(c.valid(why));
}

TEST(NdtProfileMetadataReader, TailsCompleteRowsByExactStamp)
{
  namespace fs = std::filesystem;
  const fs::path dir =
      fs::temp_directory_path() / ("fa52_meta_test_" + std::to_string(::getpid()));
  fs::remove_all(dir);
  fs::create_directories(dir);
  const fs::path file = dir / "lidar_ndt_runtime_profiling_0.csv";
  {
    std::ofstream out(file);
    out << "sensor_stamp_ns,measurement_valid,converged,iterations,corr_body_x,corr_body_y,"
           "corr_body_z,fitness_score,seed_dt_ms,matching_total_ms\n";
    out << "1770000000000000000,1,1,4,0.02,0.03,0.0,0.25,-4.5,15.0";
  }
  NdtProfileMetadataReader reader(dir.string());
  reader.poll();
  EXPECT_EQ(reader.indexedRows(), 0u);
  EXPECT_FALSE(reader.find(1770000000000000000LL).has_value());
  {
    std::ofstream out(file, std::ios::app);
    out << "\n1770000000050000000,1,1,37,0.4,0.3,0.0,0.18,1.25,42.5\n";
  }
  reader.poll();
  ASSERT_EQ(reader.indexedRows(), 2u);
  const auto first = reader.find(1770000000000000000LL);
  ASSERT_TRUE(first.has_value());
  EXPECT_TRUE(first->valid());
  EXPECT_DOUBLE_EQ(first->iterations, 4.0);
  EXPECT_NEAR(first->corrBodyXYNorm(), std::hypot(0.02, 0.03), 1e-12);
  EXPECT_DOUBLE_EQ(first->fitness_score, 0.25);
  EXPECT_DOUBLE_EQ(first->seed_dt_ms, -4.5);
  EXPECT_DOUBLE_EQ(first->matching_total_ms, 15.0);
  const auto second = reader.find(1770000000050000000LL);
  ASSERT_TRUE(second.has_value());
  EXPECT_DOUBLE_EQ(second->iterations, 37.0);
  EXPECT_DOUBLE_EQ(second->matching_total_ms, 42.5);
  reader.erase(1770000000000000000LL);
  EXPECT_FALSE(reader.find(1770000000000000000LL).has_value());
  fs::remove_all(dir);
}

CorrectionSmootherConfig smootherConfig(double tau, double cap)
{
  CorrectionSmootherConfig c;
  c.time_constant_s = tau;
  c.max_lateral_step_m = cap;
  c.max_residual_m = 0.3;
  c.low_speed_max_mps = 8.0;
  c.braking_decel_mps2 = 3.0;
  c.braking_max_speed_mps = 50.0;
  c.reset_gap_s = 0.5;
  return c;
}

CorrectionSmootherInput smootherInput(int64_t stamp, double x, double y, double vx, double vy)
{
  CorrectionSmootherInput in;
  in.stamp_ns = stamp;
  in.p_raw_map = Eigen::Vector2d(x, y);
  in.v_map = Eigen::Vector2d(vx, vy);
  in.yaw_rad = 0.0;
  return in;
}

TEST(CorrectionSmoother, ConfigValidation)
{
  std::string why;
  EXPECT_TRUE(smootherConfig(0.3, 0.002).valid(why));
  EXPECT_FALSE(smootherConfig(0.0, 0.002).valid(why));
  EXPECT_FALSE(smootherConfig(0.3, -1.0).valid(why));
  auto c = smootherConfig(0.3, 0.002);
  c.release_speed_margin_mps = -1.0;
  EXPECT_FALSE(c.valid(why));
  c = smootherConfig(0.3, 0.002);
  c.release_max_duration_s = 0.0;
  EXPECT_FALSE(c.valid(why));
  c = smootherConfig(0.3, 0.002);
  c.release_time_constant_s = 0.0;
  EXPECT_FALSE(c.valid(why));
}

TEST(CorrectionSmoother, HighSpeedNonBrakingBypassesRaw)
{
  CorrectionSmoother smoother(smootherConfig(0.3, 0.002));
  const auto out = smoother.update(smootherInput(1000000000LL, 1.0, 2.0, 30.0, 0.0));
  EXPECT_EQ(out.state, SmootherState::BYPASS);
  EXPECT_FALSE(out.degraded);
  EXPECT_DOUBLE_EQ(out.p_smooth_map.x(), 1.0);
  EXPECT_DOUBLE_EQ(out.p_smooth_map.y(), 2.0);
}

TEST(CorrectionSmoother, LowSpeedLateralStepIsBoundedAndConverges)
{
  CorrectionSmoother smoother(smootherConfig(0.3, 0.002));
  int64_t t = 1000000000LL;
  auto out = smoother.update(smootherInput(t, 0.0, 0.0, 0.0, 0.0));
  EXPECT_EQ(out.state, SmootherState::ACTIVE);
  EXPECT_DOUBLE_EQ(out.p_smooth_map.y(), 0.0);

  const double step_y = 0.010;
  double max_lateral_step = 0.0;
  for (int i = 1; i <= 400; ++i) {
    t += 10000000LL;
    out = smoother.update(smootherInput(t, 0.0, step_y, 0.0, 0.0));
    EXPECT_EQ(out.state, SmootherState::ACTIVE);
    EXPECT_FALSE(out.degraded);
    max_lateral_step = std::max(max_lateral_step, std::abs(out.step_lateral_m));
    EXPECT_LE(std::abs(out.step_lateral_m), 0.002 + 1e-12);
  }
  EXPECT_GT(max_lateral_step, 0.0);
  EXPECT_NEAR(out.p_smooth_map.y(), step_y, 1e-4);
  EXPECT_LT(out.residual_norm_m, 1e-3);
}

TEST(CorrectionSmoother, LateralSlewCapLimitsLargeSubthresholdStep)
{
  CorrectionSmoother smoother(smootherConfig(0.5, 0.002));
  int64_t t = 1000000000LL;
  smoother.update(smootherInput(t, 0.0, 0.0, 0.0, 0.0));
  t += 10000000LL;
  const auto out = smoother.update(smootherInput(t, 0.0, 0.15, 0.0, 0.0));
  EXPECT_EQ(out.state, SmootherState::ACTIVE);
  EXPECT_FALSE(out.degraded);
  EXPECT_NEAR(out.step_lateral_m, 0.002, 1e-12);
  EXPECT_NEAR(out.p_smooth_map.y(), 0.002, 1e-12);
  EXPECT_NEAR(out.residual_lateral_m, 0.148, 1e-12);
}

TEST(CorrectionSmoother, ResidualSafetyDegradesAndLatchesRawUntilReset)
{
  CorrectionSmoother smoother(smootherConfig(0.3, 0.002));
  int64_t t = 1000000000LL;
  smoother.update(smootherInput(t, 0.0, 0.0, 0.0, 0.0));
  t += 10000000LL;
  auto out = smoother.update(smootherInput(t, 0.0, 0.5, 0.0, 0.0));
  EXPECT_EQ(out.state, SmootherState::DEGRADED);
  EXPECT_TRUE(out.degraded);
  EXPECT_EQ(out.degraded_reason, "RESIDUAL_EXCEEDED");
  EXPECT_DOUBLE_EQ(out.p_smooth_map.y(), 0.5);

  t += 10000000LL;
  out = smoother.update(smootherInput(t, 0.0, 0.5005, 0.0, 0.0));
  EXPECT_EQ(out.state, SmootherState::DEGRADED);
  EXPECT_DOUBLE_EQ(out.p_smooth_map.y(), 0.5005);
  EXPECT_EQ(smoother.resetCount(), 0u);

  smoother.reset();
  EXPECT_EQ(smoother.resetCount(), 1u);
  t += 10000000LL;
  out = smoother.update(smootherInput(t, 0.0, 0.5005, 0.0, 0.0));
  EXPECT_EQ(out.state, SmootherState::ACTIVE);
  EXPECT_FALSE(out.degraded);
  EXPECT_DOUBLE_EQ(out.p_smooth_map.y(), 0.5005);
}

TEST(CorrectionSmoother, BrakingActivationSmoothsTransitionAndHighSpeedCurveBypasses)
{
  CorrectionSmoother smoother(smootherConfig(0.3, 0.002));
  int64_t t = 1000000000LL;
  auto out = smoother.update(smootherInput(t, 0.0, 0.0, 40.0, 0.0));
  EXPECT_EQ(out.state, SmootherState::BYPASS);

  // 10 ms at 40 -> 39.95 m/s is -5 m/s^2 braking; expected travel 0.3995 m.
  t += 10000000LL;
  out = smoother.update(smootherInput(t, 0.3995, 0.005, 39.95, 0.0));
  EXPECT_EQ(out.state, SmootherState::ACTIVE);
  EXPECT_NEAR(out.p_smooth_map.x(), 0.3995, 1e-6);
  EXPECT_LE(std::abs(out.step_lateral_m), 0.002 + 1e-12);
  EXPECT_LT(out.p_smooth_map.y(), 0.001);

  // Constant high speed resumes (braking ends): residual fades out without dumping to raw.
  t += 10000000LL;
  const double prev_y = out.p_smooth_map.y();
  out = smoother.update(smootherInput(t, 0.7990, 0.009, 39.95, 0.0));
  EXPECT_EQ(out.state, SmootherState::RELEASING);
  EXPECT_NEAR(out.p_smooth_map.x(), 0.7990, 1e-6);
  EXPECT_LE(std::abs(out.p_smooth_map.y() - prev_y), 0.002 + 1e-9);
  EXPECT_LT(out.p_smooth_map.y(), 0.009);
  bool bypassed = false;
  double max_release_step = 0.0;
  for (int i = 0; i < 80; ++i) {
    t += 10000000LL;
    const double py_before = out.p_smooth_map.y();
    out = smoother.update(smootherInput(t, 0.7990 + (i + 1) * 0.3995, 0.009, 39.95, 0.0));
    max_release_step = std::max(max_release_step, std::abs(out.p_smooth_map.y() - py_before));
    if (out.state == SmootherState::BYPASS) {
      bypassed = true;
      break;
    }
  }
  EXPECT_TRUE(bypassed);
  EXPECT_LE(max_release_step, 0.002 + 1e-9);
  EXPECT_DOUBLE_EQ(out.p_smooth_map.y(), 0.009);
}

TEST(CorrectionSmoother, HighSpeedBrakingExitReleaseIsBounded)
{
  CorrectionSmoother smoother(smootherConfig(0.5, 0.002));
  int64_t t = 1000000000LL;
  auto out = smoother.update(smootherInput(t, 0.0, 0.0, 49.6, 0.0));
  EXPECT_EQ(out.state, SmootherState::BYPASS);

  // 49.6 -> 49.5 m/s at 10 ms is -10 m/s^2: braking regime active at high speed.
  t += 10000000LL;
  out = smoother.update(smootherInput(t, 0.495, 0.045, 49.5, 0.0));
  EXPECT_EQ(out.state, SmootherState::ACTIVE);
  EXPECT_LE(std::abs(out.step_lateral_m), 0.002 + 1e-12);
  EXPECT_GT(out.residual_norm_m, 0.04);

  // Constant speed resumes at 49.5 m/s: release must drain residual, never jump to raw.
  bool bypassed = false;
  double max_step = 0.0;
  for (int i = 0; i < 200; ++i) {
    const double py_before = out.p_smooth_map.y();
    t += 10000000LL;
    out = smoother.update(smootherInput(t, 0.495 + (i + 1) * 0.495, 0.045, 49.5, 0.0));
    max_step = std::max(max_step, std::abs(out.p_smooth_map.y() - py_before));
    if (out.state == SmootherState::BYPASS) {
      bypassed = true;
      break;
    }
    EXPECT_EQ(out.state, SmootherState::RELEASING);
    EXPECT_LE(std::abs(out.step_total_m), 0.002 + 1e-12);
  }
  EXPECT_TRUE(bypassed);
  EXPECT_LE(max_step, 0.002 + 1e-9);
  EXPECT_DOUBLE_EQ(out.p_smooth_map.y(), 0.045);
}

TEST(CorrectionSmoother, ReleaseEnvelopeAndDuration)
{
  // Active-regime exits up to the active speed envelope release without dumping residual.
  CorrectionSmoother smoother(smootherConfig(0.3, 0.002));
  int64_t t = 1000000000LL;
  smoother.update(smootherInput(t, 0.0, 0.0, 7.5, 0.0));
  t += 10000000LL;
  auto out = smoother.update(smootherInput(t, 0.075, 0.010, 7.5, 0.0));
  EXPECT_EQ(out.state, SmootherState::ACTIVE);
  EXPECT_LT(out.p_smooth_map.y(), 0.010);
  // Speed jumps above low_speed + margin but within braking envelope: bounded release.
  t += 10000000LL;
  const double prev_y = out.p_smooth_map.y();
  out = smoother.update(smootherInput(t, 0.45, 0.010, 25.0, 0.0));
  EXPECT_EQ(out.state, SmootherState::RELEASING);
  EXPECT_LE(std::abs(out.p_smooth_map.y() - prev_y), 0.002 + 1e-12);
  EXPECT_LT(out.p_smooth_map.y(), 0.010);

  // Above the configured active-speed envelope release is refused and output equals raw.
  CorrectionSmootherConfig low = smootherConfig(0.3, 0.002);
  low.low_speed_max_mps = 8.0;
  low.braking_max_speed_mps = 8.0;
  low.release_speed_margin_mps = 2.0;
  CorrectionSmoother bounded_envelope(low);
  t = 1000000000LL;
  bounded_envelope.update(smootherInput(t, 0.0, 0.0, 7.5, 0.0));
  t += 10000000LL;
  out = bounded_envelope.update(smootherInput(t, 0.075, 0.010, 7.5, 0.0));
  EXPECT_EQ(out.state, SmootherState::ACTIVE);
  t += 10000000LL;
  out = bounded_envelope.update(smootherInput(t, 0.20, 0.010, 20.0, 0.0));
  EXPECT_EQ(out.state, SmootherState::BYPASS);
  EXPECT_DOUBLE_EQ(out.p_smooth_map.x(), 0.20);
  EXPECT_DOUBLE_EQ(out.p_smooth_map.y(), 0.010);

  // Duration bound: a tiny-speed exit with release duration exhausted falls back to raw.
  smoother.reset();
  CorrectionSmootherConfig c = smootherConfig(0.5, 0.002);
  c.release_max_duration_s = 0.03;
  CorrectionSmoother bounded(c);
  t = 2000000000LL;
  bounded.update(smootherInput(t, 0.0, 0.0, 7.9, 0.0));
  t += 10000000LL;
  out = bounded.update(smootherInput(t, 0.079, 0.020, 8.1, 0.0));
  EXPECT_EQ(out.state, SmootherState::RELEASING);
  bool saw_releasing = true;
  bool bypassed = false;
  for (int i = 0; i < 10; ++i) {
    t += 10000000LL;
    out = bounded.update(smootherInput(t, 0.079 + (i + 1) * 0.0798, 0.020, 8.15, 0.0));
    if (out.state == SmootherState::RELEASING) {
      saw_releasing = true;
      EXPECT_LE(std::abs(out.step_lateral_m), 0.002 + 1e-12);
    }
    if (out.state == SmootherState::BYPASS) {
      bypassed = true;
      break;
    }
  }
  EXPECT_TRUE(saw_releasing);
  EXPECT_TRUE(bypassed);
}

TEST(CorrectionSmoother, NonFiniteInputDegradesAndResetRecovers)
{
  CorrectionSmoother smoother(smootherConfig(0.3, 0.002));
  smoother.update(smootherInput(1000000000LL, 0.0, 0.0, 0.0, 0.0));
  auto out = smoother.update(
      smootherInput(1010000000LL, std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, 0.0));
  EXPECT_EQ(out.state, SmootherState::DEGRADED);
  EXPECT_EQ(out.degraded_reason, "NONFINITE_INPUT");
  smoother.reset();
  out = smoother.update(smootherInput(1020000000LL, 1.0, 2.0, 0.0, 0.0));
  EXPECT_EQ(out.state, SmootherState::ACTIVE);
  EXPECT_FALSE(out.degraded);
}

} // namespace
} // namespace eskf_localizer
