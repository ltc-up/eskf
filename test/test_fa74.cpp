#include "eskf_localizer/estimation/rear_tracker.hpp"
#include <gtest/gtest.h>
#include <Eigen/Eigenvalues>
#include "historical_directional.hpp"
#include "eskf_localizer/estimation/delayed_replay.hpp"
#include "eskf_localizer/kalman_filter/covariance.hpp"
#include "eskf_localizer/measurements/low_speed.hpp"
using namespace eskf_localizer;
TEST(Directional, LinearizationAndCovariance)
{
  Estimate x;
  x.x.stamp_ns=1000000000;
  x.x.R=so3Exp({.12,-.21,.5});
  x.x.v={.3,-.1,.02};
  x.P=initialCovariance();
  ImuSample u;u.stamp_ns=x.x.stamp_ns;u.omega={.01,.02,-.03};
  u.force={.1,.2,9.8};
  Eigen::Vector3d l(1.465,-.172,.353);
  PropagationMatrices m;Matrix15 q;
  auto z=x;
  ASSERT_TRUE(directional::predict(z,u,.01,{},l,m,q));
  EXPECT_LT((z.P-m.F*x.P*m.F.transpose()-m.G*m.Q*m.G.transpose()-q).norm(),1e-10);
  EXPECT_TRUE(validCovariance(z.P));
  for(int j=0;j<15;++j){
    Vector15 d=Vector15::Zero();d[j]=1e-5;
    auto a=x,b=x;inject(a.x,d);inject(b.x,-d);
    PropagationMatrices tmp;Matrix15 v;
    ASSERT_TRUE(directional::predict(a,u,.01,{},l,tmp,v));
    ASSERT_TRUE(directional::predict(b,u,.01,{},l,tmp,v));
    EXPECT_LT((directional::difference(a.x,b.x)/2e-5-m.F.col(j)).norm(),2e-5);
  }
}
TEST(Directional, ReverseAndExpiry)
{
  LowSpeedGate g;
  for(int i=1;i<80;++i){
    auto t=1000000000LL+i*10000000LL;
    g.longitudinal(t,-.002);g.directionalTick(t,0.);
  }
  EXPECT_TRUE(g.directionalActive(1790000000));
  EXPECT_FALSE(g.directionalActive(1900000000));
  g.directionalTick(1800000000,.5);
  EXPECT_FALSE(g.directionalActive(1800000000));
}

TEST(Directional, ContactReactionPreservesLongitudinalMotion)
{
  Estimate x;
  x.x.stamp_ns=1000000000;
  x.x.R=so3Exp({.1,-.12,.7});
  x.x.v=x.x.R*Eigen::Vector3d(-.002,.03,.01);
  x.P=initialCovariance();
  ImuSample u;u.stamp_ns=x.x.stamp_ns;u.omega.setZero();
  ImuNoise noise;
  u.force=-x.x.R.transpose()*noise.gravity_map_m_s2+Eigen::Vector3d(0.,2.,0.);
  const auto before=x;
  PropagationMatrices m;Matrix15 q;
  ASSERT_TRUE(directional::predict(x,u,.01,noise,Eigen::Vector3d::Zero(),m,q));
  EXPECT_NEAR(directional::rearY(x.x,u,Eigen::Vector3d::Zero()),.03*std::exp(-.01/directional::tau),1e-10);
  EXPECT_NEAR((before.x.R.transpose()*x.x.v).x(),-.002,1e-10);
  EXPECT_LT((q-q.transpose()).norm(),1e-12);
  EXPECT_GE(Eigen::SelfAdjointEigenSolver<Matrix15>(q).eigenvalues().minCoeff(),-1e-12);
}
TEST(Directional, ContinuousNoiseComposition)
{
  const double h=.01,t=directional::tau,s=directional::lateral_std;
  auto Q=[&](double dt) {
    double d=-std::expm1(-dt/t),d2=-std::expm1(-2*dt/t);
    Eigen::Matrix2d q;
    q<<2*s*s*t*(dt-2*t*d+.5*t*d2),s*s*t*d*d,
       s*s*t*d*d,s*s*d2;
    return q;
  };
  double d=-std::expm1(-h/t);
  Eigen::Matrix2d F;F<<1,t*d,0,1-d;
  EXPECT_LT((Q(2*h)-F*Q(h)*F.transpose()-Q(h)).norm(),1e-15);
}

#include "eskf_localizer/manager/imu_input_manager.hpp"
TEST(Directional, CalibratedImuHandoffAndEvidenceExpiry)
{
  ImuInputManager::Config cfg;
  cfg.vectornav_fallback=true;
  cfg.calibration_min_pairs=3;
  cfg.bosch_timeout_ns=30000000;
  ImuInputManager manager(cfg);
  LowSpeedGate gate;
  ImuSample primary,backup;
  primary.force={0.,0.,9.80665};
  primary.omega={.01,.02,.03};
  backup=primary;
  backup.omega.x()+=.02;
  backup.force.y()+=.1;
  for(int i=1;i<=10;++i){
    primary.stamp_ns=backup.stamp_ns=1000000000LL+i*10000000LL;
    auto p=manager.ingestBosch(primary);
    ASSERT_EQ(p.samples.size(),1u);
    manager.confirmCommitted(primary.stamp_ns);
    manager.ingestVectorNav(backup);
  }
  ASSERT_GE(manager.calibrationPairs(),3);
  ImuSelection selected;
  for(int i=11;i<=15;++i){
    backup.stamp_ns=1000000000LL+i*10000000LL;
    selected=manager.ingestVectorNav(backup);
    for(const auto& sample:selected.samples){
      EXPECT_NEAR(sample.omega.x(),primary.omega.x(),1e-12);
      EXPECT_NEAR(sample.force.y(),primary.force.y(),1e-12);
      manager.confirmCommitted(sample.stamp_ns);
    }
  }
  EXPECT_EQ(manager.source(),ImuSource::VECTORNAV);
  EXPECT_TRUE(manager.ingestVectorNav(backup).samples.empty());
  primary.stamp_ns=1160000000LL;
  auto recovered=manager.ingestBosch(primary);
  ASSERT_EQ(recovered.samples.size(),1u);
  EXPECT_EQ(manager.source(),ImuSource::BOSCH);
  manager.confirmCommitted(primary.stamp_ns);
  EXPECT_TRUE(manager.bothUnavailable(1300000000LL));
  for(int i=0;i<40;++i){
    auto t=2000000000LL+i*10000000LL;
    gate.longitudinal(t,-.002);gate.directionalTick(t,0.);
  }
  EXPECT_TRUE(gate.directionalActive(2390000000LL));
  gate.directionalTick(2500000000LL,0.);
  EXPECT_FALSE(gate.directionalActive(2500000000LL));
}

TEST(Directional, LateVelocityReplaysAcrossContactEntry)
{
  Estimate e;
  e.x.stamp_ns=1000000000LL;
  e.x.R=so3Exp({.08,-.1,.4});
  e.x.v=e.x.R*Eigen::Vector3d(-.002,.01,0.);
  e.P=initialCovariance();
  ImuSample imu;
  imu.stamp_ns=e.x.stamp_ns;
  imu.force=-e.x.R.transpose()*ImuNoise{}.gravity_map_m_s2;
  DelayedReplay a(e,imu,{},Eigen::Vector3d(1.465,-.172,.353),{},{},Eigen::Matrix3d::Identity());
  a.configureRearModel(DelayedReplay::RearModel::DirectionalContact);
  auto b=a;
  WheelVelocityMeasurement first;
  first.valid=true;first.speed_m_s=-.002;first.stamp_ns=1025000000LL;
  for(int i=1;i<=40;++i){
    imu.stamp_ns+=10000000LL;
    if(i==3) { ASSERT_TRUE(a.ingest({first.stamp_ns,99,first}).accepted); }
    ASSERT_TRUE(a.ingest({imu.stamp_ns,uint64_t(i),imu}).accepted);
    ASSERT_TRUE(b.ingest({imu.stamp_ns,uint64_t(i),imu}).accepted);
    if(i%5==0){
      auto w=first;w.stamp_ns=imu.stamp_ns;
      ASSERT_TRUE(a.ingest({w.stamp_ns,uint64_t(100+i),w}).accepted);
      ASSERT_TRUE(b.ingest({w.stamp_ns,uint64_t(100+i),w}).accepted);
    }
  }
  ASSERT_TRUE(b.ingest({first.stamp_ns,99,first}).accepted);
  ASSERT_TRUE(b.rearStatus().directionalActive(imu.stamp_ns));
  EXPECT_EQ(a.rearStatus().ready, b.rearStatus().ready);
  EXPECT_LT(directional::difference(a.current().x,b.current().x).norm(),1e-10);
  EXPECT_LT((a.current().P-b.current().P).norm(),1e-10);
}

TEST(Directional, InputAndBiasNoiseJacobians)
{
  Estimate x;
  x.x.stamp_ns=1000000000LL;
  x.x.R=so3Exp({.12,-.21,.5});
  x.x.v={.3,-.1,.02};x.P=initialCovariance();
  ImuSample u;u.stamp_ns=x.x.stamp_ns;u.omega={.01,.02,-.03};u.force={.1,.2,9.8};
  const Eigen::Vector3d l(1.465,-.172,.353);
  PropagationMatrices m;Matrix15 q;auto z=x;
  ASSERT_TRUE(directional::predict(z,u,.01,{},l,m,q));
  constexpr double h=1e-5;
  for(int j=0;j<12;++j){
    auto evaluate=[&](double d){
      auto input=u;auto b=x;
      if(j<3)input.omega[j]+=d;
      else if(j<6)input.force[j-3]+=d;
      EXPECT_TRUE(propagate(b,input,.01,{}));
      if(j>=6 && j<9)b.x.bg[j-6]+=d;
      if(j>=9)b.x.ba[j-9]+=d;
      return directional::contact(x.x,b.x,input,l,.01);
    };
    EXPECT_LT((directional::difference(evaluate(h),evaluate(-h))/(2*h)-m.G.col(j)).norm(),2e-6);
  }
}

TEST(Directional, RateAndEventSubdivision)
{
  auto run=[](int hz){
    Estimate e;e.x.stamp_ns=1000000000LL;e.x.R=so3Exp({.1,-.2,.5});
    e.x.v=e.x.R*Eigen::Vector3d(-.002,.01,0.);
    e.P=initialCovariance();
    ImuSample u;u.stamp_ns=e.x.stamp_ns;
    u.omega={.01,.02,.01};u.force=-e.x.R.transpose()*ImuNoise{}.gravity_map_m_s2;
    PropagationMatrices m;Matrix15 q;
    for(int i=0;i<hz;++i)
      EXPECT_TRUE(directional::predict(e,u,1./hz,{},Eigen::Vector3d(1.465,-.172,.353),m,q));
    return e;
  };
  const auto a=run(100),b=run(200),c=run(400);
  std::cout<<"Rate 100/400 state "<<directional::difference(a.x,c.x).norm()
           <<" covariance "<<(a.P-c.P).norm()<<" 200/400 state "
           <<directional::difference(b.x,c.x).norm()<<" covariance "<<(b.P-c.P).norm()<<std::endl;
  EXPECT_LT(directional::difference(a.x,c.x).norm(),1e-4);
  // Midpoint native INS and the rotating contact frame converge under
  // refinement. The exact OU sub-block is tested separately.
  EXPECT_LT((b.P-c.P).norm(),.5*(a.P-c.P).norm());
}

TEST(Directional, SlipVetoAndForcedModeRisk)
{
  LowSpeedGate gate;
  int64_t t=1000000000LL;
  auto tick=[&](double vx,double vy,double yaw) {
    t+=10000000LL;
    gate.longitudinal(t,vx);
    gate.lateral(t,vy);
    gate.directionalTick(t,yaw);
  };
  for(int i=0;i<40;++i) tick(-.002,0.,0.);
  ASSERT_TRUE(gate.directionalActive(t));
  for(int i=0;i<20;++i) tick(-.002,.8,0.);
  EXPECT_FALSE(gate.directionalActive(t));
  for(int i=0;i<120;++i) tick(-.002,0.,0.);
  EXPECT_TRUE(gate.directionalActive(t));
  tick(9.,0.,0.);
  EXPECT_FALSE(gate.directionalActive(t));
  for(int i=0;i<40;++i) tick(1.,0.,0.);
  ASSERT_TRUE(gate.directionalActive(t));
  tick(1.,0.,.2);
  EXPECT_FALSE(gate.directionalActive(t));

  // Deliberately force the contact model during an unobserved sustained slip.
  // The resulting bias illustrates why qualification is necessary.
  Estimate e;e.x.stamp_ns=1000000000LL;e.x.v={1.,.5,0.};
  e.P=initialCovariance();
  ImuSample u;u.stamp_ns=e.x.stamp_ns;u.omega.setZero();
  u.force=-ImuNoise{}.gravity_map_m_s2;
  PropagationMatrices m;Matrix15 q;
  for(int i=0;i<100;++i)
    ASSERT_TRUE(directional::predict(e,u,.01,{},Eigen::Vector3d::Zero(),m,q));
  std::cout<<"Forced contact slip displacement "<<e.x.p.y()<<" m; true 0.5 m"<<std::endl;
  EXPECT_GT(.5-e.x.p.y(),.3);
}

TEST(Directional, InstanceOwnership)
{
  Estimate e;
  e.x.stamp_ns=1000000000LL;
  e.x.v={1., .01, 0.};
  e.P=initialCovariance();
  ImuSample imu; imu.stamp_ns=e.x.stamp_ns; imu.force={0.,0.,9.80665};
  const auto z=Eigen::Vector3d::Zero();
  auto make=[&]{ return DelayedReplay(e,imu,{},z,z,z,Eigen::Matrix3d::Identity()); };
  auto native=make(), native_ref=make(), soft=make(), directional=make();
  using Mode=DelayedReplay::RearModel;
  soft.configureRearConstraint(.175,true);
  directional.configureRearModel(Mode::DirectionalContact);
  EXPECT_EQ(native.rearModel(),Mode::Inertial);
  EXPECT_EQ(soft.rearModel(),Mode::SoftNHC);
  EXPECT_EQ(directional.rearModel(),Mode::DirectionalContact);
  EXPECT_THROW(directional.configureRearModel(Mode::DirectionalContact,.175),std::invalid_argument);
  for(int i=1;i<=80;++i){
    imu.stamp_ns+=10000000LL;
    WheelVelocityMeasurement w{1.,.01,imu.stamp_ns,true};
    for(auto *r:{&native,&soft,&directional,&native_ref}){
      ASSERT_TRUE(r->ingest({imu.stamp_ns,uint64_t(2*i),imu}).accepted);
      ASSERT_TRUE(r->ingest({imu.stamp_ns,uint64_t(2*i+1),w}).accepted);
    }
  }
  EXPECT_EQ(native.rearStatus().applied,0u);
  EXPECT_GT(soft.rearStatus().applied,0u);
  EXPECT_GT(directional.rearStatus().applied,0u);
  ASSERT_TRUE(directional.rearStatus().directionalActive(imu.stamp_ns));
  EXPECT_LT(std::abs(directional.current().x.v.y()),std::abs(native.current().x.v.y()));
  EXPECT_TRUE(native.current().P.isApprox(native_ref.current().P,0.));
  EXPECT_TRUE(native.current().x.v.isApprox(native_ref.current().x.v,0.));
  EXPECT_THROW(directional.configureRearModel(Mode::Inertial),std::logic_error);
  Estimate n,d;
  ASSERT_TRUE(native.at(imu.stamp_ns-5000000LL,n));
  ASSERT_TRUE(directional.at(imu.stamp_ns-5000000LL,d));
  EXPECT_LT(std::abs(d.x.v.y()),std::abs(n.x.v.y()));
}

#include "eskf_localizer/manager/output_trust.hpp"
#include "eskf_localizer/manager/state_machine.hpp"
#include "eskf_localizer/manager/imu_input_manager.hpp"

TEST(OutputTrust, EachAxisAndEpoch)
{
  for (int mask = 0; mask < 4; ++mask) {
    OutputTrust trust;
    trust.observe(24., false, false, false, false, 1);
    EXPECT_EQ(trust.reason(), nullptr);
    trust.observe(25., true, true, false, false, 2);
    trust.observe(21., mask & 1, mask & 2, false, false, 3);
    trust.observe(0., true, true, false, false, 4, 3);
    EXPECT_EQ(trust.reason() != nullptr, mask != 3);
    trust.observe(0., true, true, false, false, 5, 6); // future evidence
    EXPECT_EQ(trust.reason() != nullptr, mask != 3);
    trust.observe(0., true, true, false, false, 6, 5);
    EXPECT_EQ(trust.reason(), nullptr);
  }
  OutputTrust trust;
  trust.markLost(10);
  EXPECT_NE(trust.reason(), nullptr);
  trust.observe(0., true, true, false, false, 11, 9);
  EXPECT_NE(trust.reason(), nullptr);
  trust.observe(0., true, true, false, false, 12, 11);
  EXPECT_EQ(trust.reason(), nullptr);
  trust.observe(0., true, true, true, false, 13);
  trust.observe(0., true, true, false, false, 14, 14);
  EXPECT_STREQ(trust.reason(), "IMU_DISAGREEMENT_RELOCALIZE");
  trust = {};
  EXPECT_EQ(trust.reason(), nullptr);
}

TEST(OutputTrust, HeaderBoundaryAndRevocation)
{
  StateMachine health;
  health.record("KISTLER_VY", true, 1000000000, "OK");
  EXPECT_FALSE(health.recentAxisStamp("KISTLER_VY", 999999999));
  EXPECT_TRUE(health.recentAxisStamp("KISTLER_VY", 1100000000));
  EXPECT_FALSE(health.recentAxisStamp("KISTLER_VY", 1100000001));
  health.record("KISTLER_VY", true, 1100000001, "OK");
  EXPECT_TRUE(health.recentAxisStamp("KISTLER_VY", 1100000000));
  health.revise("KISTLER_VY", true, false, 1000000000, "REPLAY");
  EXPECT_FALSE(health.recentAxisStamp("KISTLER_VY", 1100000000));
}

TEST(OutputTrust, SustainedGyroConflictButNotLeverArmAcceleration)
{
  ImuInputManager manager;
  ImuSample u;
  for (int i = 0; i <= 40; ++i) {
    u.stamp_ns = 1000000000LL + i * 5000000LL;
    ImuSample peer = u;
    peer.force.x() = 6.;
    if (i >= 20) peer.omega.z() = .6;
    manager.ingestVectorNav(peer);
    manager.ingestBosch(u);
    EXPECT_EQ(manager.disagreement(), i == 40);
  }
}

TEST(StateMachine, VelocityDiagnosticsUseLatestAcceptedPrefixAcrossAxes)
{
  StateMachine health;
  StateMachine::StatusInputs in;
  in.tracking.now_ns = 1000000000;
  health.record("WHEEL_VX", true, 980000000, "OK");
  health.record("KISTLER_VX", true, 990000000, "OK");
  health.record("KISTLER_VY", true, 990000000, "OK");
  health.record("WHEEL_VX", true, 1000000001, "OK");
  health.record("KISTLER_VY", true, 1000000001, "OK");
  EXPECT_EQ(health.status(in).vx_source, "Kistler");
  EXPECT_EQ(health.status(in).vy_source, "Kistler");
  health.revise("KISTLER_VX", true, false, 990000000, "REPLAY");
  EXPECT_EQ(health.status(in).vx_source, "Wheel");
  in.tracking.now_ns += 100000002;
  EXPECT_EQ(health.status(in).vx_source, "none");
  EXPECT_EQ(health.status(in).vy_source, "none");
}

TEST(RearTracker, RejectsUnexplainedStepsBeforeCommit)
{
  using T = eskf_localizer::RearTracker;
  for (int ms : {10, 20, 25, 30, 50}) {
    for (double speed : {0., .1, 55.}) {
      const double dt = ms * .001;
      for (double yaw : {0., .04}) {
        T d;
        const T::V start(speed, 0.);
        const T::V end = std::max(0., speed - 12. * dt) * T::V(std::cos(yaw), std::sin(yaw));
        const T::V displacement = .5 * dt * (start + end);
        const int64_t step = ms * 1000000;
        ASSERT_EQ(d.update(1, true, true, T::V::Zero(), start, 0.), T::Valid);
        ASSERT_EQ(d.update(1 + step, false, true, displacement, end, yaw), T::Valid);
        const auto before = d;
        const T::V jump = displacement + dt * end + T::V(0., 1.);
        EXPECT_EQ(d.update(1 + 2 * step, false, true, jump, end, yaw), T::Excess);
        EXPECT_EQ(d.p, before.p);
        EXPECT_EQ(d.velocity, before.velocity);
        EXPECT_EQ(d.last, before.last);
        EXPECT_EQ(d.integral, before.integral);
        EXPECT_EQ(d.correction, before.correction);
        EXPECT_EQ(d.update(1 + 3 * step, true, true, jump, end, yaw), T::Valid);
      }
    }
  }
}
