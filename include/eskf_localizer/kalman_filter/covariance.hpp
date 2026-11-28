#pragma once

#include <string>

#include "eskf_localizer/kalman_filter/eskf_state.hpp"

namespace eskf_localizer {
/** @brief Check symmetry, finiteness and positive definiteness of 15 x 15 P. */
bool validCovariance(const Matrix15& P, std::string* reason = nullptr);

/** @brief Build the frozen initial covariance for `[dp,dv,dtheta,dbg,dba]`. */
Matrix15 initialCovariance();
} // namespace eskf_localizer
