#include "lidar_ndt/measurement_policy.h"

#include <cmath>
#include <iostream>
#include <limits>

using a2rl_lidar_ndt::RegistrationResult;
using a2rl_lidar_ndt::applyCpuMeasurementPolicy;

int main()
{
  RegistrationResult valid;
  valid.converged = true;
  valid.fitness_score = 2.0;
  const auto accepted = applyCpuMeasurementPolicy(valid);
  if (!accepted.measurement_valid || accepted.output_covariance[0] != 2.0 ||
    accepted.output_covariance[21] != 1.0 || accepted.output_covariance[1] != 0.0)
  {
    return 1;
  }

  auto nonfinite = valid;
  nonfinite.fitness_score = std::numeric_limits<double>::quiet_NaN();
  if (applyCpuMeasurementPolicy(nonfinite).measurement_valid) {
    return 2;
  }

  auto not_converged = valid;
  not_converged.converged = false;
  if (applyCpuMeasurementPolicy(not_converged).measurement_valid) {
    return 3;
  }

  std::cout << "CPU measurement policy finite/converged cases passed\n";
  return 0;
}
