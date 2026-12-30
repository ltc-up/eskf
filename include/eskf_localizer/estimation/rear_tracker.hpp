#pragma once
#include <Eigen/Core>
#include <cstdint>
#include <cmath>
#include <algorithm>

namespace eskf_localizer {
// One update per formal rear-axle Header. Inputs in map coordinates.
// The caller retains the physical twist, attitude and covariance provenance.
struct RearTracker
{
  using V = Eigen::Vector2d;

  enum Status
  {
    Valid,
    BadInput,
    Gap,
    Excess,
    Inactive
  };

  Status status = Inactive;
  V p = V::Zero(), velocity = V::Zero(), integral = V::Zero(), correction = V::Zero();
  int64_t last = 0;

  Status update(int64_t ns, bool begin, bool active, V raw, V v, double yaw)
  {
    if (!active) {
      return status = Inactive;
    }
    if (ns <= 0 || !raw.allFinite() || !v.allFinite() || !std::isfinite(yaw)) {
      return status = BadInput;
    }
    if (begin) {
      last = ns;
      p = raw;
      velocity = v;
      integral.setZero();
      correction.setZero();
      return status = Valid;
    }
    if (status != Valid) {
      return status;
    }
    if (ns <= last || ns - last > 50000000) {
      return status = Gap;
    }
    const double dt = (ns - last) * 1e-9;
    const V predicted = p + 0.5 * dt * (velocity + v);
    const V error = raw - predicted;
    // PX4-style PI. Integrate in map axes, so the memory does not turn
    // with the car. Time-normalized for uneven formal intervals.
    const V next = integral + dt * error;
    const V forward(std::cos(yaw), std::sin(yaw)), lateral(-forward.y(), forward.x());
    const double longitudinal = 0.025;
    // Continuous transition from time-limited to distance-limited tracking.
    const double transverse = std::hypot(1.0 / 0.12, v.norm() / 1.5);
    auto channel = [&](const V& axis, double bandwidth) {
      double g = std::min(1.0, dt * bandwidth);
      return g * axis.dot(error) + 0.1 * g * g / dt * axis.dot(next);
    };
    const V candidate =
        forward * channel(forward, 1 / longitudinal) + lateral * channel(lateral, transverse);
    if (!candidate.allFinite() || !next.allFinite() || !(predicted + candidate).allFinite()) {
      return status = BadInput;
    }
    // Apply the residual budget before feedback as well. At long intervals
    // unity gain can hide a discontinuity in the post-update residual.
    constexpr double budget_m = .30;
    if (error.norm() > budget_m || candidate.norm() > budget_m ||
        (error - candidate).norm() > budget_m) {
      return status = Excess;
    }
    correction = candidate;
    p = predicted + correction;
    velocity = v;
    integral = next;
    last = ns;
    return status;
  }
};

// During backup catch-up, use an existing historical posterior at each
// selected IMU instead of consuming the entire batch at the frontier time.
inline bool useHandoverSnapshot(bool enabled, bool switched, int64_t imu, int64_t frontier)
{
  return enabled && switched && imu > 0 && imu < frontier;
}
} // namespace eskf_localizer
