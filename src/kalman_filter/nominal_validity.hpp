#pragma once

#include <cmath>

#include "eskf_localizer/kalman_filter/eskf_state.hpp"

namespace eskf_localizer {

// Use the same SO(3) tolerance as the activation health check.
inline bool validNominal(const EskfState& x)
{
  return x.p.allFinite() && x.v.allFinite() && x.bg.allFinite() && x.ba.allFinite() &&
         x.R.allFinite() &&
         (x.R.transpose() * x.R - Eigen::Matrix3d::Identity()).norm() < 1e-3 &&
         std::abs(x.R.determinant() - 1.0) < 1e-3;
}

} // namespace eskf_localizer
