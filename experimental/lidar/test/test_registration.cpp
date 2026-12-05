#include "eskf_lidar/registration.hpp"
#include <gtest/gtest.h>
#include <random>
#ifdef ESKF_LIDAR_TEST_FAR
#include <cuda_runtime.h>
#endif
using namespace eskf_lidar;
namespace {
Cloud scene(){Cloud c;std::mt19937 g(42);std::uniform_real_distribution<double> u(-3,3);
 for(int i=0;i<900;++i){double a=u(g),b=u(g);c.emplace_back(i%3==0?Eigen::Vector3d(a,b,0):i%3==1?Eigen::Vector3d(0,a,b):Eigen::Vector3d(a,2,b));}return c;}
void exercise(Registration& reg){auto p=std::make_shared<Cloud>(scene());Target map{p,1,1};
 Eigen::Isometry3d truth=Eigen::Isometry3d::Identity();truth.translation()<<0.05,-0.03,0.04;truth.linear()=Eigen::AngleAxisd(0.01,Eigen::Vector3d::UnitZ()).toRotationMatrix();
 Cloud src;for(const auto& q:*p)src.push_back(truth.inverse()*q);
 ScanHeader h{1234567,42,"base_link"};auto a=reg.align(map,src,h,Eigen::Isometry3d::Identity());
 EXPECT_TRUE(a.valid)<<a.termination;
 EXPECT_EQ(a.header.observation_id,42u);
 EXPECT_EQ(a.header.stamp_ns,1234567);
 EXPECT_LT((a.T_map_base.translation()-truth.translation()).norm(),0.025);
 EXPECT_FALSE(a.target_cache_hit);
 auto b=reg.align(map,src,h,truth);
 EXPECT_TRUE(b.target_cache_hit);
 EXPECT_TRUE(b.valid)<<b.termination;
 map.generation=2;auto d=reg.align(map,src,h,truth);
 EXPECT_FALSE(d.target_cache_hit);
 auto bad=truth;bad.translation().x()=NAN;
 EXPECT_FALSE(reg.align(map,src,h,bad).valid);
 EXPECT_FALSE(reg.align(map,{},h,truth).valid);
 src[0].x()=NAN;
 EXPECT_FALSE(reg.align(map,src,h,truth).valid);
}
}
TEST(Registration,Config){Config c;c.threads=0;
 EXPECT_THROW(makeSmallGicp(c),std::invalid_argument);c=Config{};c.source_leaf_m=NAN;
 EXPECT_THROW(makeSmallGicp(c),std::invalid_argument);}
TEST(Registration,SmallRigidCacheAndInvalid){Config c;c.source_leaf_m=c.target_leaf_m=0.1;c.max_iterations=50;auto r=makeSmallGicp(c);exercise(*r);}
TEST(Registration,NoSupportAndBadHeader){auto r=makeSmallGicp(Config{});auto map=std::make_shared<Cloud>(scene());Cloud src=*map;for(auto& p:src)p.x()+=1000;
 EXPECT_FALSE(r->align({map,1,1},src,{1,1,"base_link"},Eigen::Isometry3d::Identity()).valid);
 EXPECT_FALSE(r->align({map,1,1},*map,{},Eigen::Isometry3d::Identity()).valid);}
TEST(Registration,ParallelConsistency){Config c;c.source_leaf_m=c.target_leaf_m=0.1;c.threads=1;auto one=makeSmallGicp(c);c.threads=4;auto four=makeSmallGicp(c);
 auto map=std::make_shared<Cloud>(scene());ScanHeader h{1,1,"base_link"};auto seed=Eigen::Isometry3d::Identity();seed.translation().z()=0.01;
 auto a=one->align({map,1,1},*map,h,seed);auto b=four->align({map,1,1},*map,h,seed);
 ASSERT_TRUE(a.valid);
 ASSERT_TRUE(b.valid);
 EXPECT_LT((a.T_map_base.matrix()-b.T_map_base.matrix()).norm(),1e-3);}
#ifdef ESKF_LIDAR_TEST_FAR
TEST(Registration,FarCudaRigidAndLifecycle){Config c;c.max_iterations=50;c.far_step_epsilon=0.0001;auto r=makeFarGicp(c);exercise(*r);}
#endif

TEST(Registration,ExistingTbbAndImmutableReplacement){Config c;c.parallelism="tbb";c.threads=2;c.source_leaf_m=c.target_leaf_m=0.1;auto r=makeSmallGicp(c);exercise(*r);
 auto map=std::make_shared<Cloud>(scene());ScanHeader h{1,1,"base_link"};auto a=r->align({map,1,1},*map,h,Eigen::Isometry3d::Identity());ASSERT_TRUE(a.valid);
 auto replacement=std::make_shared<Cloud>(*map);auto b=r->align({replacement,1,1},*map,h,Eigen::Isometry3d::Identity());EXPECT_FALSE(b.target_cache_hit);EXPECT_TRUE(b.valid);
 auto few=std::make_shared<Cloud>(1,Eigen::Vector3d::Zero());EXPECT_FALSE(r->align({few,1,2},*map,h,Eigen::Isometry3d::Identity()).valid);
 auto restored=r->align({replacement,1,1},*map,h,Eigen::Isometry3d::Identity());EXPECT_TRUE(restored.valid);}
#ifdef ESKF_LIDAR_TEST_FAR
TEST(Registration,CudaResourceLifetime){Config c;
 {auto warm=makeFarGicp(c);}
 ASSERT_EQ(cudaDeviceSynchronize(),cudaSuccess);size_t before=0,total=0;ASSERT_EQ(cudaMemGetInfo(&before,&total),cudaSuccess);
 for(int i=0;i<3;++i){auto instance=makeFarGicp(c);}
 ASSERT_EQ(cudaDeviceSynchronize(),cudaSuccess);size_t after=0;ASSERT_EQ(cudaMemGetInfo(&after,&total),cudaSuccess);
 EXPECT_LE(before>after?before-after:0u,4u*1024*1024);}
#endif

#ifndef ESKF_LIDAR_TEST_FAR
TEST(Registration,UnavailableCudaIsExplicit){EXPECT_THROW(makeFarGicp(Config{}),std::runtime_error);}
#endif
