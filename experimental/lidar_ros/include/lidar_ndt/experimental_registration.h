#pragma once
#include "lidar_ndt/ndt_registration.h"
#include "lidar_ndt/gicp_registration.h"
#include "eskf_lidar/registration.hpp"
namespace a2rl_lidar_ndt {
// Thin orchestration only: G1 calls the existing ndt_test backend on original PCL buffers.
// G2 uses an Eigen/CUDA contract, never writes or updates the fixed target with scans.
class ExperimentalRegistration {
public:
  ExperimentalRegistration(const std::string&, const GicpConfig&, const eskf_lidar::Config&);
  RegistrationResult align(const RegistrationInput&);
private:
  std::unique_ptr<GicpRegistration> small_;
  std::unique_ptr<eskf_lidar::Registration> far_;
  RegistrationPointCloudConstPtr target_owner_;
  eskf_lidar::Target target_;
  eskf_lidar::Cloud source_;
};
}  // namespace a2rl_lidar_ndt
