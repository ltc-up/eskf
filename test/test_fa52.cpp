#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <ostream>
#include <unistd.h>
#include <fstream>
#include <limits>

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

} // namespace
} // namespace eskf_localizer
