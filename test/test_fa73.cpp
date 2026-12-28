#include <gtest/gtest.h>
#include "eskf_localizer/estimation/delayed_replay.hpp"
#include "eskf_localizer/kalman_filter/parked.hpp"
using namespace eskf_localizer;
namespace {
const Eigen::Vector3d lever(1.465,-.172,.353);
Estimate initial()
{
  Estimate e;
  e.x.stamp_ns = 1000000000;
  e.x.R = so3Exp({.13,-.24,.64});
  e.x.v << .1,.03,.01;
  e.P = initialCovariance();
  return e;
}
ImuSample sample()
{
  ImuSample u;
  u.stamp_ns = initial().x.stamp_ns;
  u.force = -initial().x.R.transpose()*ImuNoise{}.gravity_map_m_s2;
  u.omega << .02,-.03,.01;
  return u;
}
Vector15 diff(const EskfState& a,const EskfState& b)
{
  Vector15 x;
  x << a.p-b.p,a.v-b.v,so3Log(b.R.transpose()*a.R),a.bg-b.bg,a.ba-b.ba;
  return x;
}
TEST(Park, Linearization)
{
  const double h=1e-6,dt=.01;
  auto e=initial();
  auto u=sample();
  ImuNoise n;
  PropagationMatrices m,tmp;
  auto obs=parked::likelihood(e.x,u,n,dt);
  ASSERT_TRUE(parked::predict(e,u,n,dt,lever,m));
  for(int i=0;i<15;++i){
    auto a=initial(),b=a;
    Vector15 d=Vector15::Zero();
    d[i]=h;
    inject(a.x,d);
    inject(b.x,-d);
    const auto x=parked::likelihood(a.x,u,n,dt);
    const auto y=parked::likelihood(b.x,u,n,dt);
    EXPECT_LT(((y.residual-x.residual)/(2*h)-obs.H.col(i)).norm(),1e-7);
    ASSERT_TRUE(parked::predict(a,u,n,dt,lever,tmp));
    ASSERT_TRUE(parked::predict(b,u,n,dt,lever,tmp));
    EXPECT_LT((diff(a.x,b.x)/(2*h)-m.F.col(i)).norm(),1e-7);
  }
  for(int i=0;i<12;++i){
    auto perturb=[&](double s){
      auto a=initial();
      auto z=u;
      Eigen::Vector3d v=Eigen::Vector3d::Unit(i%3)*s;
      if(i<3) z.omega+=v*(1.+parked::gyroVariance(n,dt)/parked::rate_variance);
      EXPECT_TRUE(parked::predict(a,z,n,dt,lever,tmp));
      if(i>=3 && i<6){a.x.p+=dt*v;a.x.v+=v;}
      if(i>=6 && i<9) a.x.bg+=v;
      if(i>=9) a.x.ba+=v;
      return a.x;
    };
    EXPECT_LT((diff(perturb(h),perturb(-h))/(2*h)-m.G.col(i)).norm(),1e-7);
  }
  EXPECT_LT((e.P-m.F*initial().P*m.F.transpose()-m.G*m.Q*m.G.transpose()).norm(),1e-12);
  EXPECT_LT((e.x.p-e.x.R*lever+initial().x.R*lever).norm(),1e-12);
}
TEST(Park, Replay)
{
  auto e=initial();
  auto u=sample();
  DelayedReplay a(e,u,{},lever,{},{},Eigen::Matrix3d::Identity());
  auto b=a;
  WheelVelocityMeasurement w;
  w.valid=true;
  w.stamp_ns=1025000000;
  for(int i=1;i<=9;++i){
    u.stamp_ns+=10000000;
    if(i==3) { ASSERT_TRUE(a.ingest({w.stamp_ns,99,w}).accepted); }
    ASSERT_TRUE(a.ingest({u.stamp_ns,uint64_t(i),u}).accepted);
    ASSERT_TRUE(b.ingest({u.stamp_ns,uint64_t(i),u}).accepted);
    if(i==2) { EXPECT_LT(a.current().x.v.norm(),.01); }
  }
  ASSERT_TRUE(b.ingest({w.stamp_ns,99,w}).accepted);
  EXPECT_LT(diff(a.current().x,b.current().x).norm(),1e-12);
  EXPECT_LT((a.current().P-b.current().P).norm(),1e-12);
  Estimate past;
  EXPECT_TRUE(b.at(1035000000,past));
  EXPECT_TRUE(validCovariance(past.P));
  u.stamp_ns+=100000000;
  EXPECT_FALSE(b.ingest({u.stamp_ns,109,u}).accepted);
  b.reset(e,sample());
  EXPECT_EQ(b.current().x.stamp_ns,e.x.stamp_ns);
}
}
