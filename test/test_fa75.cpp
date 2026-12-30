#include <gtest/gtest.h>
#include "eskf_localizer/estimation/delayed_replay.hpp"
#include "eskf_localizer/kalman_filter/eskf_state.hpp"
#include <random>

namespace eskf_localizer {
namespace {
using V = Eigen::Vector3d;
constexpr int64_t start = 1000000000LL;
struct Scenario {
  double vx, ax, ay;
  int optical_from;
  bool quantized = false;
  double roll_error = 0., bias = 0., noise = 0.;
  bool slow = false;
};
// Straight motion on a fixed grade. A held acceleration starts at 0.5 s
// and ends at 0.7 s. Samples at the right endpoint describe the next cell.
Estimate straight(Scenario cfg, int hz = 100, bool split = false) {
  const Eigen::Matrix3d R = so3Exp({.04,-.08,.3});
  const V l(1.465,-.172,.353), optical(3.157,0.,.497);
  Estimate e;
  e.x.stamp_ns=start;
  e.x.p=R*l;
  e.x.v=R*V(cfg.vx,0,0);
  e.x.R=R*so3Exp({cfg.roll_error,0,0});
  e.P=initialCovariance();
  ImuSample u;
  u.stamp_ns=start;
  u.force=-R.transpose()*ImuNoise{}.gravity_map_m_s2;
  const V gravity=u.force;
  DelayedReplay r(e,u,{},l,V::Zero(),optical-l,Eigen::Matrix3d::Identity());
  r.configureRearModel(DelayedReplay::RearModel::DirectionalContact);
  std::mt19937 gen(75);
  std::normal_distribution<double> normal;
  const int64_t dt=1000000000LL/hz;
  const int64_t end = start + (cfg.slow ? 1500000000LL : 700000000LL);
  const double duration = cfg.slow ? 1. : .2;
  for(int i=1;i<=(cfg.slow?25:17)*hz/10;++i) {
    const int64_t t=start+i*dt;
    const double elapsed=std::clamp((t-start-500000000LL)*1e-9,0.,duration);
    const double vx=cfg.vx+cfg.ax*elapsed,vy=cfg.ay*elapsed;
    const bool ramp=t>=start+500000000LL && t<end;
    u.stamp_ns=t;
    u.force=gravity+V(ramp?cfg.ax:0.,(ramp?cfg.ay:0.)+cfg.bias+normal(gen)*cfg.noise,0.);
    if(split) {
      auto mid=u; mid.stamp_ns-=dt/2;
      mid.force=gravity+((mid.stamp_ns>=start+500000000LL && mid.stamp_ns<end)?
          V(cfg.ax,cfg.ay,0.):V::Zero());
      EXPECT_TRUE(r.ingest({mid.stamp_ns,uint64_t(4*i-1),mid}).accepted);
    }
    EXPECT_TRUE(r.ingest({t,uint64_t(4*i),u}).accepted);
    if(i%(hz/100)) continue;
    WheelVelocityMeasurement w{cfg.quantized?std::trunc(std::abs(vx)/.00775)*.00775:vx,.01,t,true};
    EXPECT_TRUE(r.ingest({t,uint64_t(4*i+1),w}).accepted);
    if(cfg.optical_from<2000000000 && t-start>=cfg.optical_from) {
      OpticalVelocityMeasurement z;
      z.stamp_ns=t; z.status_good=true; z.use_x=false; z.use_y=true;
      z.xy={vx,vy};
      EXPECT_TRUE(r.ingest({t,uint64_t(4*i+2),z}).update.accepted);
    }
  }
  e=r.current();
  EXPECT_TRUE(validCovariance(e.P));
  const V rear=R.transpose()*(e.x.p-e.x.R*l);
  const double gain=duration*(1.+duration/2);
  const V truth((1.5+duration)*cfg.vx+gain*cfg.ax,gain*cfg.ay,0.);
  const double tolerance=cfg.quantized?.004:(cfg.bias||cfg.roll_error||cfg.noise?.025:1e-6);
  EXPECT_LT((rear-truth).norm(),tolerance);
  if(cfg.quantized) EXPECT_GT(e.P(3,3),cfg.vx*cfg.vx);
  if(cfg.ay) EXPECT_NEAR((R.transpose()*e.x.v).y(),duration*cfg.ay,1e-6);
  return e;
}
TEST(Physics, RestTiltBiasAndNoise) {
  straight({0,0,0,0});
  straight({0,0,0,0,false,.002});
  straight({0,0,0,0,false,0,.01,.015});
}
TEST(Physics, RollingReverseLaunchBrakeAndBlindBin) {
  for(double v:{-.002,.002,-.2,.2}) straight({v,0,0,0});
  straight({0.,2.,0.,0}); straight({.4,-2.,0.,0});
  straight({-.002,0.,0.,0,true});
}
TEST(Physics, TrueSlipWithWithoutAndRecoveringOptical) {
  for(double v:{.05,.15,.5,-.15})
    for(int from:{0,2000000000,850000000}) straight({1.,0.,v/.2,from});
}
TEST(Physics, SlowOnsetWithAndWithoutOptical) {
  for(double v:{.05,.15,.5,-.15})
    for(int from:{0,2000000000}) straight({1.,0.,v,from,false,0.,0.,0.,true});
}
TEST(Physics, RatesAndSubdivision) {
  Scenario s{1.,0.,.75,0};
  auto a=straight(s),b=straight(s,200),c=straight(s,100,true);
  EXPECT_LT((a.x.p-b.x.p).norm(),1e-6);
  EXPECT_LT((b.x.p-c.x.p).norm(),1e-6);
  EXPECT_LT((b.P-c.P).norm(),1e-8);
}
TEST(Physics, TurningRigidBody) {
  const V l(1.465,-.172,.353),opt(3.157,0.,.497),w(0,0,.25);
  const V v=V(2,0,0)+w.cross(l);
  Estimate e; e.x.stamp_ns=start; e.x.p=l; e.x.v=v; e.P=initialCovariance();
  ImuSample u;u.omega=w;u.force=w.cross(v)-ImuNoise{}.gravity_map_m_s2;u.stamp_ns=start;
  DelayedReplay r(e,u,{},l,V::Zero(),opt-l,Eigen::Matrix3d::Identity());
  r.configureRearModel(DelayedReplay::RearModel::DirectionalContact);
  for(int i=1;i<=100;++i){
    u.stamp_ns+=10000000;
    ASSERT_TRUE(r.ingest({u.stamp_ns,uint64_t(3*i),u}).accepted);
    WheelVelocityMeasurement m{2,.01,u.stamp_ns,true};
    ASSERT_TRUE(r.ingest({u.stamp_ns,uint64_t(3*i+1),m}).accepted);
    OpticalVelocityMeasurement z;z.stamp_ns=u.stamp_ns; z.use_y=true;z.use_x=false;z.status_good=true;
    z.xy=(V(2,0,0)+w.cross(opt)).head<2>();
    ASSERT_TRUE(r.ingest({u.stamp_ns,uint64_t(3*i+2),z}).update.accepted);
  }
  const auto& x=r.current().x;
  EXPECT_LT((x.p-x.R*l-V(8*std::sin(.25),8*(1-std::cos(.25)),0)).norm(),1e-5);
  EXPECT_EQ(r.rearStatus().applied,0u);
}
TEST(Physics, SmoothSlipRamp) {
  for (double target : {.05, .15, .50, -.15}) {
    for (bool optical : {false, true}) {
      Estimate e;
      e.x.stamp_ns = start;
      e.x.v = {1., 0., 0.};
      e.P = initialCovariance();
      ImuSample u;
      u.stamp_ns = start;
      u.force = -ImuNoise{}.gravity_map_m_s2;
      DelayedReplay r(e, u, {}, V::Zero(), V::Zero(), V::Zero(), Eigen::Matrix3d::Identity());
      r.configureRearModel(DelayedReplay::RearModel::DirectionalContact);
      auto speed = [target](int i) {
        const double phase = std::clamp((i - 50) / 100., 0., 1.);
        return target * .5 * (1. - std::cos(M_PI * phase));
      };
      for (int i = 1; i <= 250; ++i) {
        u.stamp_ns += 10000000;
        u.force.y() = (speed(i + 1) - speed(i)) / .01;
        ASSERT_TRUE(r.ingest({u.stamp_ns, uint64_t(3*i), u}).accepted);
        WheelVelocityMeasurement w{1., .01, u.stamp_ns, true};
        ASSERT_TRUE(r.ingest({u.stamp_ns, uint64_t(3*i+1), w}).accepted);
        if (optical) {
          OpticalVelocityMeasurement z;
          z.stamp_ns = u.stamp_ns;
          z.xy = {1., speed(i)};
          z.use_x = false;
          z.use_y = z.status_good = true;
          ASSERT_TRUE(r.ingest({u.stamp_ns, uint64_t(3*i+2), z}).update.accepted);
        }
      }
      EXPECT_NEAR(r.current().x.p.y(), 1.5 * target, optical ? .004 : .015);
      EXPECT_TRUE(validCovariance(r.current().P));
    }
  }
}

// A stationary wheel does not exclude slow lateral motion. A one-second
// acceleration followed by a one-second coast stays below the scan veto.
TEST(DirectionalMap, LateralMotionWithQuietWheelsAndConsistentScans) {
  for (double speed : {.05, .15, -.15}) {
    for (bool optical : {false, true}) {
      Estimate e;
      e.x.stamp_ns = start;
      e.P = initialCovariance();
      ImuSample u;
      u.stamp_ns = start;
      u.force = -ImuNoise{}.gravity_map_m_s2;
      DelayedReplay r(e, u, {}, V::Zero(), V::Zero(), V::Zero(), Eigen::Matrix3d::Identity());
      r.configureRearModel(DelayedReplay::RearModel::DirectionalContact);
      r.configureDirectionalMap(true, false);
      for (int i = 1; i <= 300; ++i) {
        u.stamp_ns += 10000000;
        const auto t = u.stamp_ns;
        u.force.y() = (i >= 100 && i < 200) ? speed : 0.;
        ASSERT_TRUE(r.ingest({t, uint64_t(4*i), u}).accepted);
        WheelVelocityMeasurement w{0., .01, t, true};
        w.raw_max_mps = w.raw_median_mps = 0.;
        ASSERT_TRUE(r.ingest({t, uint64_t(4*i+1), w}).update.accepted);
        const double a = std::clamp((i-100) / 100., 0., 1.);
        if (optical) {
          OpticalVelocityMeasurement z;
          z.stamp_ns = t;
          z.xy = {0., a * speed};
          z.use_x = false;
          z.use_y = z.status_good = true;
          ASSERT_TRUE(r.ingest({t, uint64_t(4*i+2), z}).update.accepted);
        }
        if (i % 5 == 0) {
          LidarPoseMeasurement p;
          p.stamp_ns = t;
          p.p_base = {0., speed * (.5*a*a + std::max(0., (i-200) / 100.)), 0.};
          ASSERT_TRUE(r.ingest({t, uint64_t(4*i+3), p}).update.accepted);
        }
      }
      EXPECT_NEAR(r.current().x.p.y(), 1.5 * speed, .003);
      EXPECT_NEAR(r.current().x.v.y(), speed, .003);
      EXPECT_TRUE(validCovariance(r.current().P));
    }
  }
}

TEST(DirectionalMap, RadarSupportExpiresIndependentlyOfVelocityOwnership) {
  DirectionalMapGate g;
  auto sample = [&](int ms, double vx) {
    const auto t = start + ms * 1000000LL;
    g.observeWheel(t, vx, std::abs(vx));
    g.tick(t, V::Zero(), V(0,0,9.80665), 9.80665, false);
    const double f = g.factor(t);
    g.observeScan(t, {0,0}, 0.);
    return f;
  };
  g.observeRadar(start, 0., false);
  EXPECT_EQ(sample(0,0.), 1.);
  EXPECT_EQ(sample(50,0.), 1.);
  g.observeRadar(start+60000000, .01, true);
  EXPECT_EQ(sample(100,-.1), 0.);
  EXPECT_TRUE(g.horizontal);
  for(int ms=150; ms<=350; ms+=50) EXPECT_EQ(sample(ms,0.), 0.);
  EXPECT_GT(sample(400,0.), 0.);
  EXPECT_LT(sample(450,0.), .001);
  g.observeRadar(start+490000000, .01, true);
  EXPECT_EQ(sample(500,0.), 0.);
  g.observeSide(start+540000000, .12);
  EXPECT_GT(sample(550,0.), 0.);
  EXPECT_EQ(sample(700,-10.), 1.);
  EXPECT_FALSE(g.horizontal);
}

TEST(DirectionalMap, CausalQualificationRecoveryAndWheelFault) {
  DirectionalMapGate g;
  const V quiet(0,0,9.80665);
  for(int i=1;i<=100;++i){
    auto t=start+i*10000000LL;
    g.observeWheel(t,0,0);g.observeSide(t,0);
    g.tick(t,V::Zero(),quiet,9.80665,false);
    if(i%10==0){double f=g.factor(t);if(i<50)EXPECT_EQ(f,1.);g.observeScan(t,{0,0},0);}
  }
  const auto t=start+1000000000LL;
  EXPECT_EQ(g.factor(t),0.);
  g.observeWheel(t+10000000,0,.8); // derived zero, raw wheels moving
  EXPECT_FALSE(g.qualified(t+10000000));
  EXPECT_GT(g.factor(t+10000000),0.);
  EXPECT_GT(g.factor(t+1000000000),.6);
  EXPECT_EQ(g.factor(t+6000000000LL),1.);
  g.rejectScan();EXPECT_FALSE(g.qualified(t+6000000000LL));
}
TEST(DirectionalMap, BoundedRecoveringInformationIsNotMissingPosition)
{
  DelayedReplay::MapHealth m;
  m.full_ns = start;
  m.rows = 5;
  m.forward = 1.;
  EXPECT_TRUE(m.limited(.2,.05));
  EXPECT_FALSE(m.limited(0.,.05));
  m.rows = 6;
  m.lateral = .01;
  EXPECT_TRUE(m.horizontalObserved());
  EXPECT_FALSE(m.limited(.2,.05));
  EXPECT_FALSE(m.limited(9.,.05));
  EXPECT_TRUE(m.limited(.2,.51));
  EXPECT_TRUE(m.limited(0., std::numeric_limits<double>::quiet_NaN()));
  m.full_ns=0;
  EXPECT_TRUE(m.limited(.2,.05));
}
TEST(DirectionalMap, ReplayProjectsOnlyMapLateralRowAndIsOrderInvariant) {
  Estimate e;e.x.stamp_ns=start;e.P=initialCovariance();
  ImuSample u;u.stamp_ns=start;u.force={0,0,9.80665};
  auto make=[&](){DelayedReplay r(e,u,{},V::Zero(),V::Zero(),V::Zero(),Eigen::Matrix3d::Identity());
    r.configureRearModel(DelayedReplay::RearModel::DirectionalContact);
    r.configureDirectionalMap(true);return r;};
  auto a=make(),b=make();uint64_t id=0;
  SensorEvent last;bool projected=false;
  for(int i=1;i<=120;i++){
    auto t=start+i*10000000LL;u.stamp_ns=t;
    SensorEvent imu(t,++id,u);
    WheelVelocityMeasurement z{0.,.01,t,true};z.raw_max_mps=0;z.raw_median_mps=0;
    SensorEvent wheel(t,++id,z);
    OpticalVelocityMeasurement o;o.stamp_ns=t;o.status_good=true;o.use_x=false;o.use_y=true;
    SensorEvent optical(t,++id,o);
    for(auto* r:{&a,&b}){ASSERT_TRUE(r->ingest(imu).accepted);ASSERT_TRUE(r->ingest(wheel).accepted);ASSERT_TRUE(r->ingest(optical).accepted);}
    if(i%10==0){
      LidarPoseMeasurement p;p.stamp_ns=t;p.p_base={.002,.01,0};
      SensorEvent scan(t,++id,p);ObservationUpdateTrace tr;
      auto ret=a.ingest(scan,&tr);ASSERT_TRUE(ret.accepted);ASSERT_TRUE(ret.update.accepted);
      EXPECT_EQ(a.mapHealth().rows, ret.update.observation_dimension);
      if(ret.update.observation_dimension==5){
        EXPECT_LT(a.mapHealth().full_ns, t);
        EXPECT_EQ(a.mapHealth().lateral, 0.);
        projected=true;EXPECT_EQ(tr.observation.H.rows(),5);
        EXPECT_NEAR(tr.observation.H(0,1),0.,1e-12);
        EXPECT_NEAR(ret.update.reliable_projection(0,0),1.,1e-12);
      }
      if(i==20)last=scan;else ASSERT_TRUE(b.ingest(scan).accepted);
    }
    if(i==25)ASSERT_TRUE(b.ingest(last).accepted);
  }
  EXPECT_TRUE(projected);
  EXPECT_EQ(a.mapHealth().full_ns, b.mapHealth().full_ns);
  EXPECT_EQ(a.mapHealth().rows, b.mapHealth().rows);
  EXPECT_TRUE(a.current().P.isApprox(b.current().P,1e-12));
  EXPECT_TRUE(a.current().x.p.isApprox(b.current().x.p,1e-12));
}
TEST(DirectionalMap, RejectInvalidRadarVariance) {
  Estimate e;e.x.stamp_ns=start;e.P=initialCovariance();
  ImuSample u;u.stamp_ns=start;u.force={0,0,9.80665};
  DelayedReplay r(e,u,{},V::Zero(),V::Zero(),V::Zero(),Eigen::Matrix3d::Identity());
  RadarHandoffConfig h;h.mode=RadarHandoffMode::Decoupled;
  r.configureDirectionalMap(true);
  EXPECT_NO_THROW(r.configureHandoff(h));
  h.strong_variance = -1.;
  EXPECT_THROW(r.configureHandoff(h),std::invalid_argument);
}
} // namespace
} // namespace eskf_localizer
