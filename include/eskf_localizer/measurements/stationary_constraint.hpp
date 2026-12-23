#pragma once

#include <cstdint>
#include <string>

#include "eskf_localizer/estimation/stationary_detection.hpp"
#include "eskf_localizer/kalman_filter/eskf_filter.hpp"
#include "eskf_localizer/kalman_filter/imu_propagation.hpp"

namespace eskf_localizer {

/** @brief Hold nominal position/velocity/attitude while propagating bias RW covariance. */
bool stationaryPropagate(Estimate& estimate,
                         int64_t target_ns,
                         const ImuNoise& noise,
                         const StationaryConfig& config,
                         std::string* reason = nullptr);

/**
 * @brief Build the OpenVINS-style stationary inertial residual at the current IMU sample.
 *
 * The sample is used only as a measurement of zero angular rate and gravity
 * specific force.  It is never also injected by stationaryPropagate().
 */
LinearizedObservation stationaryInertialObservation(const EskfState& x,
                                                     const ImuSample& sample,
                                                     const ImuNoise& noise,
                                                     double dt_s,
                                                     const StationaryConfig& config);

/** @brief Rear-axle reference point map-horizontal 2D zero-velocity observation. */
LinearizedObservation rearAxleHorizontalZupt(const EskfState& x,
                                             const Eigen::Vector3d& omega,
                                             const Eigen::Vector3d& imu_in_base,
                                             const StationaryConfig& config);

} // namespace eskf_localizer
