#include "eskf_lidar/point_plane.hpp"
#include "eskf_lidar/point_plane_map.hpp"
#include <gtest/gtest.h>
#include <Eigen/Eigenvalues>
using namespace eskf_lidar;
TEST(PointPlane,PlaneAndDegenerate){Cloud c;for(int i=-3;i<=3;++i)for(int j=-3;j<=3;++j)c.emplace_back(i,j,2);Plane p;
 ASSERT_TRUE(fitPlane(c,0.01,0.01,p));
 EXPECT_NEAR(std::abs(p.normal.z()),1,1e-12);
 c.clear();for(int i=0;i<10;++i)c.emplace_back(i,0,0);
 EXPECT_FALSE(fitPlane(c,0.1,0.1,p));c[0].z()=NAN;
 EXPECT_FALSE(fitPlane(c,0.1,0.1,p));}
TEST(PointPlane,RightJacobianFiniteDifference){EskfState x;x.p<<2,-3,1;x.R=eskf_localizer::so3Exp({0.2,-0.1,0.3});
 Eigen::Isometry3d ext=Eigen::Isometry3d::Identity();ext.translation()<<1.3,0.2,-0.1;ext.linear()=eskf_localizer::so3Exp({-0.1,0.4,0.2});
 Plane p{Eigen::Vector3d(0.2,0.4,0.8).normalized(),-1.2};Eigen::Vector3d q(2,3,-1);auto a=linearize(x,q,ext,p);
 for(int j=0;j<15;++j){Vector15 d=Vector15::Zero();d[j]=1e-6;auto plus=x;eskf_localizer::inject(plus,d);auto minus=x;eskf_localizer::inject(minus,-d);
 double fd=(linearize(plus,q,ext,p).residual_m-linearize(minus,q,ext,p).residual_m)/2e-6;
 EXPECT_NEAR(fd,a.J[j],1e-8);}}
TEST(PointPlane,InformationPSDAndNoFictitiousConstraint){Information info;EskfState x;Plane p{Eigen::Vector3d::UnitZ(),0};auto row=linearize(x,{2,1,0},Eigen::Isometry3d::Identity(),p);info.add(row,0.01);
 EXPECT_TRUE(info.H.isApprox(info.H.transpose()));Eigen::SelfAdjointEigenSolver<Matrix15> eig(info.H);
 EXPECT_GE(eig.eigenvalues().minCoeff(),-1e-10);
 EXPECT_DOUBLE_EQ(info.H(0,0),0);
 EXPECT_DOUBLE_EQ(info.H(1,1),0);
 EXPECT_DOUBLE_EQ(info.H(8,8),0);
 EXPECT_THROW(info.add(row,-1),std::invalid_argument);}
TEST(PointPlane,OnePriorIterationsAndSingleCommit){eskf_localizer::Estimate prior;prior.x.stamp_ns=123;prior.x.p.z()=1;prior.P=Matrix15::Identity();
 prior.P(5,2)=prior.P(2,5)=0.2;
 auto model=[](const EskfState& x){Information i;Plane p{Eigen::Vector3d::UnitZ(),0};i.add(linearize(x,{0,0,0},Eigen::Isometry3d::Identity(),p),0.25);return i;};
 auto u=iterate(prior,model,10);
 ASSERT_TRUE(u.valid)<<u.reason;
 EXPECT_NEAR(u.posterior.x.p.z(),0.2,1e-10);
 EXPECT_NEAR(u.posterior.P(2,2),0.2,1e-10);
 EXPECT_NEAR(u.posterior.x.v.z(),-0.16,1e-10);
 EXPECT_DOUBLE_EQ(u.posterior.P(0,0),1);
 auto live=prior;ScanTransaction tx{{123,7,"lidar"},10,false};
 ScanFusionReceipt receipt;uint64_t rev=11;
 EXPECT_FALSE(tx.commit(live,u,rev,receipt));rev=10;
 EXPECT_TRUE(tx.commit(live,u,rev,receipt));auto P=live.P;
 EXPECT_FALSE(tx.commit(live,u,rev,receipt));
 EXPECT_TRUE(P==live.P);
 auto bad=prior;bad.P(0,0)=-1;
 EXPECT_FALSE(iterate(bad,model).valid);
 auto again=iterate(prior,model,20);
 EXPECT_TRUE(again.posterior.P.isApprox(u.posterior.P,1e-12));}

TEST(PointPlane,MapSearchAndFiltering){auto points=std::make_shared<Cloud>();for(int i=-10;i<=10;++i)for(int j=-10;j<=10;++j)points->emplace_back(i*0.1,j*0.1,0);
 PlaneMap map({points,1,1},PlaneConfig{});Cloud scan{{0.05,0.05,0.1},{100,0,0},{0,0,NAN}};PlaneDiagnostics d;
 auto info=map.build(EskfState{},scan,Eigen::Isometry3d::Identity(),d);
 EXPECT_EQ(info.rows,1u);EXPECT_EQ(d.support_rejected,2u);
 EXPECT_NEAR(info.H(2,2),100,1e-10);
}
TEST(PointPlane,RejectInvalidInformationAndStaleCopies){eskf_localizer::Estimate prior;prior.x.stamp_ns=1;
 auto bad=[](const EskfState&){Information i;i.rows=1;i.H(0,0)=-2;return i;};EXPECT_FALSE(iterate(prior,bad).valid);
 auto good=[](const EskfState& x){Information i;Plane p{Eigen::Vector3d::UnitZ(),0};i.add(linearize(x,{0,0,0},Eigen::Isometry3d::Identity(),p),1);return i;};
 auto u=iterate(prior,good);ASSERT_TRUE(u.valid);ScanTransaction first{{1,4,"base"},9,false};auto duplicate=first;ScanFusionReceipt receipt;uint64_t revision=9;
 EXPECT_TRUE(first.commit(prior,u,revision,receipt));EXPECT_FALSE(duplicate.commit(prior,u,revision,receipt));
 ScanTransaction rebuilt{{1,4,"base"},revision,false};
 EXPECT_FALSE(rebuilt.commit(prior,u,revision,receipt));
 auto clean=ScanFusionReceipt{};clean.route=ScanFusionRoute::Pose;
 EXPECT_FALSE(rebuilt.commit(prior,u,revision,clean));
}
