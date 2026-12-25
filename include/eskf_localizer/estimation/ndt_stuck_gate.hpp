#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <string>
#include <vector>

namespace eskf_localizer {

/** @brief One read-only row of NDT runtime profiling metadata. */
struct NdtScanMetadata
{
  int64_t stamp_ns = 0;
  bool measurement_valid = false;
  bool converged = false;
  double iterations = std::numeric_limits<double>::quiet_NaN();
  double corr_body_x = std::numeric_limits<double>::quiet_NaN();
  double corr_body_y = std::numeric_limits<double>::quiet_NaN();
  double corr_body_z = std::numeric_limits<double>::quiet_NaN();
  double fitness_score = std::numeric_limits<double>::quiet_NaN();
  double seed_dt_ms = std::numeric_limits<double>::quiet_NaN();
  double matching_total_ms = std::numeric_limits<double>::quiet_NaN();

  bool valid() const
  {
    return measurement_valid && converged;
  }
  double corrBodyXYNorm() const;
};

/** @brief High-speed low-iteration NDT stuck-scan gate using scan-stamp offset history. */
struct NdtStuckGateConfig
{
  bool enabled = false;
  double min_speed_mps = 15.0;
  double max_iterations = 8.0;
  double max_corr_xy_m = 0.30;
  size_t history_size = 10;
  size_t min_history = 5;
  double max_residual_m = 0.60;

  bool valid(std::string& why) const;
};

struct NdtStuckGateSample
{
  int64_t stamp_ns = 0;
  bool measurement_valid = false;
  double iterations = std::numeric_limits<double>::quiet_NaN();
  double corr_xy_m = std::numeric_limits<double>::quiet_NaN();
  Eigen::Vector2d offset_xy = Eigen::Vector2d::Zero();
  double speed_mps = std::numeric_limits<double>::quiet_NaN();
};

struct NdtStuckGateDecision
{
  bool suspect = false;
  bool evaluated = false;
  bool high_speed_valid = false;
  size_t history_size = 0;
  double residual_m = std::numeric_limits<double>::quiet_NaN();
  double median_offset_x_m = std::numeric_limits<double>::quiet_NaN();
  double median_offset_y_m = std::numeric_limits<double>::quiet_NaN();
  double speed_mps = std::numeric_limits<double>::quiet_NaN();
  double corr_xy_m = std::numeric_limits<double>::quiet_NaN();
  double iterations = std::numeric_limits<double>::quiet_NaN();
};

class NdtStuckGate
{
public:
  explicit NdtStuckGate(NdtStuckGateConfig config = {}) : config_(config)
  {
  }

  /** @brief Evaluate one scan and update offset history only on accepted high-speed scans. */
  NdtStuckGateDecision evaluate(const NdtStuckGateSample& sample);
  void reset()
  {
    history_.clear();
    last_stamp_ns_ = 0;
  }
  size_t historySize() const
  {
    return history_.size();
  }
  const NdtStuckGateConfig& config() const
  {
    return config_;
  }

private:
  NdtStuckGateConfig config_;
  struct HistoryEntry
  {
    Eigen::Vector2d offset;
    int64_t stamp_ns = 0;
  };
  std::deque<HistoryEntry> history_;
  int64_t last_stamp_ns_ = 0;
};

} // namespace eskf_localizer
