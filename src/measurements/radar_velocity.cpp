#include "eskf_localizer/measurements/radar_velocity.hpp"

namespace eskf_localizer {
using namespace Eigen;

bool RadarHandoffConfig::valid(std::string* reason) const
{
  const auto fail = [&](const char* why) {
    if (reason) *reason = why;
    return false;
  };
  if (ready_scans < 1 || ready_scans > 20)
    return fail("invalid handoff scan window");
  if (!(std::isfinite(strong_variance) && strong_variance > 0. &&
        std::isfinite(conservative_variance) && conservative_variance >= strong_variance))
    return fail("invalid handoff variance floor");
  if (!(std::isfinite(direction_budget_mps) && direction_budget_mps > 0.))
    return fail("invalid directional budget");
  if (!(continuity_ns >= 1000000LL && wheel_freshness_ns >= 1000000LL))
    return fail("invalid continuity/freshness window");
  return true;
}

} // namespace eskf_localizer
