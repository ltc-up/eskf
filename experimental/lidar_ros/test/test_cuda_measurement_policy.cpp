#include "lidar_ndt/measurement_policy.h"

#include <cmath>
#include <iostream>

using a2rl_lidar_ndt::RegistrationResult;
using a2rl_lidar_ndt::applyCudaMeasurementPolicy;

RegistrationResult validNative()
{
  RegistrationResult r;
  r.candidate_valid = true;
  r.final_transform = Eigen::Matrix4f::Identity();
  r.covariance = a2rl_lidar_ndt::Matrix6d::Identity() * 2.0;
  return r;
}

int main()
{
  const auto off = applyCudaMeasurementPolicy(validNative());
  if (!off.measurement_valid || off.pcl_fit_covariance_used ||
    off.output_covariance[0] != 2.0 || off.output_covariance[1] != 0.0) {return 1;}

  auto complete = validNative();
  complete.pcl_fit_enabled = true;
  complete.pcl_fit_score = 3.0;
  complete.pcl_fit_score_complete = true;
  const auto on = applyCudaMeasurementPolicy(complete);
  if (!on.measurement_valid || !on.pcl_fit_covariance_used ||
    on.output_covariance[0] != 3.0 || on.output_covariance[21] != 1.5) {return 2;}

  auto incomplete = complete;
  incomplete.pcl_fit_score_complete = false;
  incomplete.pcl_fit_miss_count = 20;
  const auto missed = applyCudaMeasurementPolicy(incomplete);
  if (!missed.measurement_valid || !missed.pcl_fit_covariance_used ||
    missed.output_covariance != on.output_covariance) {return 3;}

  auto nan = complete;
  nan.pcl_fit_score = std::numeric_limits<double>::quiet_NaN();
  const auto fallback = applyCudaMeasurementPolicy(nan);
  if (!fallback.measurement_valid || fallback.pcl_fit_covariance_used ||
    !fallback.pcl_fit_covariance_fallback || fallback.output_covariance != off.output_covariance) {
    return 4;
  }
  std::cout << "CUDA measurement policy OFF/complete/incomplete/NaN passed\n";
  return 0;
}
