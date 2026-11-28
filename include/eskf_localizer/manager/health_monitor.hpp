#pragma once

#include <map>
#include <string>

#include "eskf_localizer/manager/initialization_manager.hpp"

namespace eskf_localizer {
/** @brief Per-source event counts, last accepted Header time and latest reason. */
struct SourceHealth
{
  /// Counts include rejected events; last_good_ns advances only on accepted events.
  uint64_t accepted = 0;
  uint64_t rejected = 0;
  int64_t last_good_ns = 0;
  /// Latest processed event Header time, regardless of validity or fusion decision.
  int64_t last_event_header_ns = 0;
  std::string last_reason;
};

/** @brief Aggregate sensor event health without conflating it with filter state. */
class HealthMonitor
{
public:
  /** @brief Record one accepted/rejected event and its Header-time reason. */
  void
  record(const std::string& source, bool accepted, int64_t stamp_ns, const std::string& reason);
  /** @brief Classify state from initialization and age of accepted observations. */
  TrackingState state(int64_t now_ns, bool initialized,
                      bool use_lidar_pose = true, bool use_gnss = false) const;
  /** @brief Clear freshness after a filter reset while preserving lifetime counters. */
  void resetFreshness();

  /** @brief Read source diagnostics; caller must hold the owning node mutex. */
  const std::map<std::string, SourceHealth>& sources() const
  {
    return sources_;
  }

private:
  std::map<std::string, SourceHealth> sources_;
  /// Latest accepted non-IMU observation Header time for filter-health transitions.
  int64_t last_observation_ns_ = 0;
  /// Epoch start, used to age an initialized filter that never receives a usable pose.
  int64_t initialized_ns_ = 0;
};
} // namespace eskf_localizer
