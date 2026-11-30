#include <gtest/gtest.h>

#include "eskf_localizer/periodic_fusion_candidate.hpp"

using namespace eskf_localizer;

namespace {
PeriodicFusionCandidate makeCandidate(int64_t start)
{
  Estimate initial;
  initial.x.stamp_ns = start;
  initial.P *= 0.1;
  ImuSample held;
  held.stamp_ns = start;
  ImuNoise noise;
  return PeriodicFusionCandidate(initial, held, noise,
                                 Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                                 Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity());
}
} // namespace

TEST(PeriodicCandidate, RequiresRealImuFrontierAndMonotonicTick)
{
  auto candidate = makeCandidate(1000000000);
  EXPECT_FALSE(candidate.tick(1010000000).advanced);
  EXPECT_FALSE(candidate.tick(1020000000).advanced);
  ImuSample imu;
  imu.stamp_ns = 1010000000;
  imu.force = Eigen::Vector3d(0, 0, 9.81);
  ASSERT_TRUE(candidate.ingestImu(imu).accepted);
  EXPECT_TRUE(candidate.tick(1010000000).advanced);
  EXPECT_FALSE(candidate.tick(1010000000).advanced);
  EXPECT_FALSE(candidate.tick(1020000000).advanced);
}

TEST(PeriodicCandidate, KeepsPhysicalIdentityOnVirtualPose)
{
  auto candidate = makeCandidate(1000000000);
  LidarPoseMeasurement lidar;
  lidar.stamp_ns = 1000000001;
  ASSERT_TRUE(candidate.cacheLidar(lidar, {0.25, 0.25, 0.25, 0.001, 0.001, 0.001}));
  EXPECT_FALSE(candidate.cacheLidar(lidar, {0.25, 0.25, 0.25, 0.001, 0.001, 0.001}));
  ImuSample imu;
  imu.stamp_ns = 1010000000;
  imu.force = Eigen::Vector3d(0, 0, 9.81);
  ASSERT_TRUE(candidate.ingestImu(imu).accepted);
  const auto result = candidate.tick(1010000000);
  EXPECT_TRUE(result.advanced);
  EXPECT_EQ(result.newest_lidar_origin_ns, lidar.stamp_ns);
  EXPECT_LE(result.accepted_updates, result.virtual_submissions);
  EXPECT_EQ(result.output_stamp_ns, imu.stamp_ns);
}
