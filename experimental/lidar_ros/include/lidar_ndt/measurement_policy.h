#pragma once

#include "lidar_ndt/ndt_registration.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace a2rl_lidar_ndt
{

struct CpuMeasurementPolicyResult
{
  bool measurement_valid = false;
  std::array<double, 36> output_covariance{};
};

struct CudaMeasurementPolicyResult
{
  bool measurement_valid = false;
  bool pcl_fit_covariance_used = false;
  bool pcl_fit_covariance_fallback = false;
  std::array<double, 36> output_covariance{};
};

inline void fillFitnessCovariance(
  std::array<double, 36> & covariance,
  const double fitness)
{
  covariance.fill(0.0);

  covariance[0] = fitness;
  covariance[7] = fitness;
  covariance[14] = fitness;

  covariance[21] = 0.5 * fitness;
  covariance[28] = 0.5 * fitness;
  covariance[35] = 0.5 * fitness;
}

inline bool nativeCovarianceUsable(const Matrix6d & covariance)
{
  return covariance.allFinite() &&
         covariance.isApprox(covariance.transpose(), 1.0e-8) &&
         covariance.diagonal().minCoeff() > 0.0;
}

/** Applies the frozen CPU NDT-OMP measurement gate and pseudo covariance. */
inline CpuMeasurementPolicyResult applyCpuMeasurementPolicy(
  const RegistrationResult & native)
{
  CpuMeasurementPolicyResult result;

  result.measurement_valid =
    native.converged && std::isfinite(native.fitness_score);

  if (!result.measurement_valid) {
    return result;
  }

  fillFitnessCovariance(
    result.output_covariance,
    native.fitness_score);

  return result;
}

inline CudaMeasurementPolicyResult applyCudaMeasurementPolicy(
  const RegistrationResult & native)
{
  CudaMeasurementPolicyResult result;

  result.measurement_valid =
    native.candidate_valid &&
    native.final_transform.allFinite() &&
    nativeCovarianceUsable(native.covariance);

  if (!result.measurement_valid) {
    return result;
  }

  if (native.pcl_fit_enabled && std::isfinite(native.pcl_fit_score)) {
    const double fitness = std::max(native.pcl_fit_score, 1.0e-5);

    fillFitnessCovariance(
      result.output_covariance,
      fitness);

    result.pcl_fit_covariance_used = true;
    return result;
  }

  for (int row = 0; row < 6; ++row) {
    for (int col = 0; col < 6; ++col) {
      result.output_covariance[row * 6 + col] =
        native.covariance(row, col);
    }
  }

  result.pcl_fit_covariance_fallback = native.pcl_fit_enabled;
  return result;
}

}  // namespace a2rl_lidar_ndt
