#pragma once

#include <map>
#include <mutex>
#include <chrono>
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

struct ReceiveHealth
{
  std::chrono::steady_clock::time_point last_receive{};
  uint64_t received = 0;
};

/** @brief Aggregate sensor event health without conflating it with filter state. */
class HealthMonitor
{
public:
  /** @brief Record one accepted/rejected event and its Header-time reason. */
  void
  record(const std::string& source, bool accepted, int64_t stamp_ns, const std::string& reason);
  /** @brief Record transport reception without taking the filter-state mutex. */
  void recordReceived(const std::string& source, std::chrono::steady_clock::time_point received);
  void expectSource(const std::string& source);
  std::map<std::string, ReceiveHealth> receiveSnapshot() const;
  bool hasAcceptedPosition(bool use_lidar_pose, bool use_gnss) const;
  /** @brief Classify state from initialization and age of accepted observations. */
  TrackingState state(int64_t now_ns, bool initialized,
                      bool use_lidar_pose = true, bool use_gnss = false,
                      bool active = false, int64_t active_elapsed_ns = 0) const;
  /** @brief Clear freshness after a filter reset while preserving lifetime counters. */
  void resetFreshness();

  /** @brief Read source diagnostics; caller must hold the owning node mutex. */
  const std::map<std::string, SourceHealth>& sources() const
  {
    return sources_;
  }

private:
  std::map<std::string, SourceHealth> sources_;
  mutable std::mutex receive_mutex_;
  std::map<std::string, ReceiveHealth> received_;
  /// Latest accepted non-IMU observation Header time for filter-health transitions.
  int64_t last_observation_ns_ = 0;
};
} // namespace eskf_localizer
