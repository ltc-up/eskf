#include "lidar_ndt/experimental_registration.h"
#include "lidar_ndt/experimental_measurement.h"
#include <gtest/gtest.h>
#include <random>
using namespace a2rl_lidar_ndt;
TEST(GicpBridge,OriginalHeaderFixedProvenanceAndNoInventedFitness){RegistrationResult r;r.success=r.candidate_valid=r.converged=true;r.correspondences=20;r.match_score=7.5;r.backend_name="small_gicp_gicp";r.diagnostics.correspondences_available=true;
 auto p=applyExperimentalMeasurementPolicy(r);ASSERT_TRUE(p.measurement_valid);EXPECT_DOUBLE_EQ(p.output_covariance[0],0.25);
 geometry_msgs::msg::PoseWithCovarianceStamped pose;pose.header.frame_id="map";pose.header.stamp.sec=123;pose.header.stamp.nanosec=456;pose.pose.covariance=p.output_covariance;pose.pose.pose.orientation.w=1;
 auto m=makeExperimentalAtomicMatch(r,pose,99,true);EXPECT_EQ(m.observation_id,99u);EXPECT_EQ(m.pose.header.stamp.nanosec,456u);EXPECT_EQ(m.pose.header.frame_id,"map");EXPECT_FALSE(m.fitness_available);EXPECT_TRUE(m.score_available);EXPECT_TRUE(m.correspondences_available);
 r.converged=false;EXPECT_FALSE(applyExperimentalMeasurementPolicy(r).measurement_valid);
 r.converged=true;r.correspondences=0;EXPECT_FALSE(applyExperimentalMeasurementPolicy(r).measurement_valid);}
TEST(GicpBridge,ReuseSmallAndSnapshotGeneration){GicpConfig c;c.num_threads=2;c.max_iterations=50;eskf_lidar::Config f;ExperimentalRegistration reg("small_gicp",c,f);
 auto cloud=std::make_shared<RegistrationPointCloud>();std::mt19937 g(5);std::uniform_real_distribution<float> u(-2,2);
 for(int i=0;i<600;++i){LidarPointType p;p.x=u(g);p.y=u(g);p.z=i%2?0:u(g);cloud->push_back(p);}
 RegistrationInput in;in.source=in.target=cloud;in.sensor_stamp_ns=1234567;in.sensor_frame_id="base_link";in.frame_id=88;in.map_version=1;
 auto a=reg.align(in);ASSERT_TRUE(a.success)<<a.exit_reason;EXPECT_EQ(a.backend_name,"small_gicp_gicp");auto b=reg.align(in);EXPECT_TRUE(b.diagnostics.target_cache_hit);
 in.active_region.generation=2;EXPECT_FALSE(reg.align(in).diagnostics.target_cache_hit);
 in.sensor_stamp_ns=0;EXPECT_FALSE(reg.align(in).success);}
