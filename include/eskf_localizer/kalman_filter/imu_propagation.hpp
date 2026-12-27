#pragma once

#include <string>

#include "eskf_localizer/kalman_filter/eskf_state.hpp"

namespace eskf_localizer {
/**
 * @brief Specific-force and angular-rate sample expressed in the ESKF body axes.
 * @note The timestamp is the original sensor Header time in nanoseconds; units
 * are rad/s and m/s^2. Bias subtraction belongs to the core state.
 */
struct ImuSample
{
  int64_t stamp_ns = 0;
  Eigen::Vector3d omega = Eigen::Vector3d::Zero();
  Eigen::Vector3d force = Eigen::Vector3d::Zero();
};

/** @brief Frozen continuous-time process noise and map gravity configuration. */
struct ImuNoise
{
  /// Gravity vector in map ENU axes, metres per second squared.
  Eigen::Vector3d gravity_map_m_s2{0., 0., -9.80665};
  /// Continuous noise densities; units are encoded in each field name.
  double gyro_density_rad_s_sqrt_hz = 0.005;
  double accel_density_m_s2_sqrt_hz = 0.1;
  double gyro_bias_rw_rad_s2_sqrt_hz = 0.0001;
  double accel_bias_rw_m_s3_sqrt_hz = 0.001;
  /// Maximum numerical integration substep for zero-order-held input, seconds.
  double max_interval_s = 0.025;
};

/** @brief Discrete transition and noise Jacobians, exposed for numeric tests. */
struct PropagationMatrices
{
  /// Discrete 15D right-error transition Jacobian.
  Matrix15 F = Matrix15::Identity();
  /// 15-by-12 process-noise mapping for gyro, accel and bias random walks.
  Matrix15x12 G = Matrix15x12::Zero();
  /// Discrete covariance of those 12 process-noise channels.
  Matrix12 Q = Matrix12::Zero();
};

/**
 * @brief Propagate nominal state and 15 x 15 covariance over one IMU interval.
 * @param estimate State at the beginning of the interval; updated in place.
 * @param sample Held body-frame IMU sample, timestamped by its sensor Header.
 * @param dt Numerical integration interval in seconds; intervals above
 *        `max_interval_s` are rejected. DelayedReplay subdivides longer gaps.
 * @param noise Process noise densities and gravity expressed in ENU map axes.
 * @param reason Optional rejection reason, including invalid or excessive dt.
 * @param matrices Optional output of the linearized F, G and discrete Q.
 * @return True if the state and covariance were propagated.
 */
bool propagate(Estimate& estimate,
               const ImuSample& sample,
               double dt,
               const ImuNoise& noise,
               std::string* reason = nullptr,
               PropagationMatrices* matrices = nullptr);
// Research rear-axle kinematic propagation with a full discrete linearization.
bool propagateKinematic(Estimate&, const ImuSample&, double, const ImuNoise&,
                        const Eigen::Vector3d&, double, std::string* = nullptr,
                        PropagationMatrices* = nullptr);
// Research mode. Applies one rear-lateral drift step after the native INS step.
bool propagateRear(Estimate& estimate, const ImuSample& held, double dt,
                   const ImuNoise& noise, const Eigen::Vector3d& lever, double lateral_stddev,
                   std::string* reason = nullptr, PropagationMatrices* matrices = nullptr,
                   Matrix15* vehicle_q = nullptr);
} // namespace eskf_localizer
