#include "lidar_ndt/ndt_registration.h"
#include "lidar_ndt/frame_execution.h"
#include "pclomp/ndt_omp.h"

#include <exception>
#include <iostream>
#include <omp.h>
#include <random>
#include <stdexcept>
#include <thread>
#include <utility>

using namespace a2rl_lidar_ndt;

int main()
{
  NdtOmpConfig config;
  config.resolution = 1.5;
  config.step_size = 0.2;
  config.transformation_epsilon = 0.01;
  config.max_iterations = 35;
  config.num_threads = 8;
  NdtRegistration registration(config);
  // Reference retains the original per-frame setInputTarget lifecycle.
  pclomp::NormalDistributionsTransform<LidarPointType, LidarPointType> reference;
  reference.setNumThreads(config.num_threads);
  reference.setNeighborhoodSearchMethod(pclomp::DIRECT7);
  reference.setResolution(config.resolution);
  reference.setStepSize(config.step_size);
  reference.setTransformationEpsilon(config.transformation_epsilon);
  reference.setMaximumIterations(config.max_iterations);

  auto target = std::make_shared<RegistrationPointCloud>();
  std::mt19937 rng(42);
  std::normal_distribution<float> jitter(0.0F, 0.12F);
  for (int x = 0; x < 8; ++x) {
    for (int y = 0; y < 8; ++y) {
      for (int z = 0; z < 4; ++z) {
        for (int i = 0; i < 16; ++i) {
          LidarPointType p;
          p.x = 1.5F * x + 0.75F + jitter(rng);
          p.y = 1.5F * y + 0.75F + jitter(rng);
          p.z = 1.5F * z + 0.75F + jitter(rng);
          p.intensity = static_cast<float>(i);
          target->push_back(p);
        }
      }
    }
  }
  auto source_a = std::make_shared<RegistrationPointCloud>();
  auto source_b = std::make_shared<RegistrationPointCloud>();
  for (std::size_t i = 0; i < target->size(); ++i) {
    auto p = (*target)[i];
    p.x -= 0.2F;
    p.y += 0.1F;
    if (i % 4 == 0) {source_a->push_back(p);}
    if (i % 5 == 0) {source_b->push_back(p);}
  }
  auto replacement = std::make_shared<RegistrationPointCloud>(*target);
  for (auto & p : replacement->points) {p.x += 0.3F;}
  const auto empty = std::make_shared<RegistrationPointCloud>();
  RegistrationInput input;
  input.target = target;
  std::size_t comparisons = 0;
  const auto compare = [&](NdtRegistration & matcher) {
    input.source = comparisons % 2 == 0 ? source_a : source_b;
    input.initial_guess = Eigen::Matrix4f::Identity();
    input.initial_guess(0, 3) = 0.2F + 0.02F * (comparisons % 3);
    input.initial_guess(1, 3) = -0.1F;
    RegistrationResult actual;
    runJoinedFrameWorker([&matcher, &input, &actual] {
      actual = matcher.align(input);
    });
    reference.setInputSource(input.source);
    reference.setInputTarget(input.target);
    RegistrationPointCloud aligned;
    reference.align(aligned, input.initial_guess);
    if (!actual.converged || !reference.hasConverged() || !actual.success ||
      actual.source_points != input.source->size() ||
      actual.iterations != reference.getFinalNumIteration() ||
      actual.fitness_score != reference.getFitnessScore() ||
      actual.match_score != actual.fitness_score ||
      actual.transformation_probability != reference.getTransformationProbability() ||
      actual.final_transform != reference.getFinalTransformation())
    {throw std::runtime_error("CPU result differs from per-frame target reference");}
    ++comparisons;
  };
  compare(registration);  // First initialization, including version zero.
  compare(registration);  // Same version and pointer.
  compare(registration);  // Different source and guess, unchanged target.
  input.map_version = 1;
  compare(registration);  // Different version, same pointer.
  input.target = replacement;
  compare(registration);  // Same version, different pointer and cloud contents.
  input.map_version = 2;
  compare(registration);  // Different version, same replacement pointer.

  const auto invalid = [&]() {
    const auto result = registration.align(input);
    if (result.success || result.converged || result.backend_name != "cpu_ndt_omp" ||
      result.source_points != (input.source ? input.source->size() : 0))
    {throw std::runtime_error("invalid input handling changed");}
  };
  input.target.reset(); invalid();
  input.target = empty; invalid();
  input.target = replacement;
  input.source.reset(); invalid();
  input.source = empty; invalid();
  compare(registration);  // Invalid inputs must not disturb the valid target.

  NdtRegistration moved(std::move(registration));
  compare(moved);
  NdtRegistration fresh(config);
  compare(fresh);
  fresh = std::move(moved);
  compare(fresh);
  input.target = target;
  compare(fresh);
  fresh.initializeGlobalTarget(replacement, 99);  // CPU path remains a no-op.
  compare(fresh);
  fresh.updateConvergenceCriteria(config.transformation_epsilon, config.max_iterations);
  compare(fresh);
  std::cout << "PASS: " << comparisons
            << " transient-thread CPU results exactly match per-frame target initialization\n";
}
