#include <gtest/gtest.h>
#include <Eigen/Cholesky>
#include <cstring>
#include "eskf_localizer/adapters/radar_adapter.hpp"
#include "eskf_localizer/estimation/causal_observation_queue.hpp"
#include "eskf_localizer/estimation/delayed_replay.hpp"
#include "eskf_localizer/kalman_filter/covariance.hpp"
using namespace eskf_localizer;
namespace {
std::vector<RadarAdapter::Point> rays(const Eigen::Vector3d& v,const Eigen::Vector3d& omega,
                                      bool gross=false)
{
  std::vector<RadarAdapter::Point> p;
  for(size_t k=0;k<4;++k) {
    Eigen::Vector3d lever((k&1)?1.5:-.7,(k&2)?.3:-.3,.6);
    for(int i=0;i<100;++i) {
      const double a=(i*.17+k)*.7, b=((i%7)-3)*.1;
      Eigen::Vector3d u(std::cos(a),std::sin(a),b);u.normalize();
      auto c=lever.cross(u).eval();
      p.push_back({u,c,u.dot(v)+omega.dot(c)+(gross&&i%5==0?3.:0.),40.,k});
    }
  }
  return p;
}
sensor_msgs::msg::PointCloud2::SharedPtr cloud(size_t i,int32_t nsec)
{
  auto p=std::make_shared<sensor_msgs::msg::PointCloud2>();
  p->header.stamp.sec=1;p->header.stamp.nanosec=nsec;p->header.frame_id=RadarAdapter::frames[i];
  p->width=30;p->height=1;p->point_step=20;p->row_step=600;p->data.resize(600);
  const char* names[]={"x","y","z","velocity","velocity_interval"};
  for(unsigned k=0;k<5;++k){sensor_msgs::msg::PointField f;f.name=names[k];f.offset=4*k;
    f.datatype=f.FLOAT32;f.count=1;p->fields.push_back(f);}
  for(unsigned j=0;j<30;++j){float a[]={2.f,1.f,.2f,-.123f,40.f};std::memcpy(p->data.data()+j*20,a,sizeof a);}
  return p;
}
std::vector<RadarAdapter::Point> diagRays(const Eigen::Vector3d& v)
{
  std::vector<RadarAdapter::Point> p;
  for (size_t k = 0; k < 4; ++k) {
    const Eigen::Vector3d lever = k < 3 ? Eigen::Vector3d(0.5, 0., 0.6)
                                        : Eigen::Vector3d(0.5, 0.6, 0.6);
    for (int i = 0; i < 100; ++i) {
      const double a = (i * .17 + k) * .7, b = ((i % 7) - 3) * .1;
      Eigen::Vector3d u(std::cos(a), std::sin(a), b);
      u.normalize();
      auto c = lever.cross(u).eval();
      p.push_back({u, c, u.dot(v), 40., k});
    }
  }
  return p;
}
ImuSample testStillImu(int64_t t)
{
  ImuSample s;
  s.stamp_ns = t;
  s.force = Eigen::Vector3d(0, 0, 9.80665);
  return s;
}
RadarLateralMeasurement handoffRadar(int64_t t, const std::vector<RadarPoint>& pts)
{
  RadarLateralMeasurement z;
  z.stamp_ns = t;
  z.variance_m2s2 = .01;
  z.planar_evidence_valid = true;
  z.suppress_vy_while_stopped = true;
  auto fit = fitRadarFa24R0(pts);
  z.vy_mps = fit.motion.y();
  z.planar_evidence_mps = fit.motion.head<2>();
  z.quality_points = std::make_shared<const std::vector<RadarPoint>>(pts);
  return z;
}
struct HandoffHarness
{
  int64_t t0 = 1000000000LL;
  DelayedReplay replay;
  int64_t next_imu;
  int64_t next_wheel;
  uint64_t id = 1;
  HandoffHarness(RadarHandoffMode mode, bool continuous, bool soft = false,
                 Eigen::Vector3d v0 = Eigen::Vector3d(.2, .05, 0))
      : replay(makeEstimate(v0), makeHeld(t0), ImuNoise{}, Eigen::Vector3d::Zero(),
               Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity())
  {
    next_imu = t0 + 10000000LL;
    next_wheel = t0 + 50000000LL;
    StationaryConfig sc;
    sc.enabled = true;
    sc.strict_radar_stop = true;
    sc.min_stop_sources = 2;
    sc.radar_freshness_ns = 300000000LL;
    sc.wheel_freshness_ns = 150000000LL;
    sc.soft_zupt = soft;
    replay.configureStationary(sc);
    RadarHandoffConfig hc;
    hc.mode = mode;
    hc.continuous_weight = continuous;
    hc.conservative_variance = .01;
    hc.strong_variance = .0025;
    replay.configureHandoff(hc);
  }
  static Estimate makeEstimate(const Eigen::Vector3d& v0)
  {
    Estimate e;
    e.x.stamp_ns = 1000000000LL;
    e.x.v = v0;
    e.P = initialCovariance();
    return e;
  }
  static ImuSample makeHeld(int64_t t, double wz = 0.)
  {
    ImuSample s;
    s.stamp_ns = t;
    s.force = Eigen::Vector3d(0, 0, 9.80665);
    s.omega = Eigen::Vector3d(0, 0, wz);
    return s;
  }
  void imu(int64_t t, double wz = 0.)
  {
    SensorEvent e(t, id++, makeHeld(t, wz));
    replay.ingest(e);
  }
  void wheel(int64_t t, double v = .2)
  {
    WheelVelocityMeasurement z;
    z.stamp_ns = t;
    z.speed_m_s = v;
    z.variance = .01;
    z.valid = true;
    z.raw_median_mps = v;
    z.raw_max_mps = v;
    SensorEvent e(t, id++, z);
    replay.ingest(e);
  }
  void advance(int64_t t, double wz = 0.)
  {
    while (next_imu <= t || next_wheel <= t) {
      if (next_imu <= t && (next_wheel > t || next_imu <= next_wheel)) {
        imu(next_imu, wz);
        next_imu += 10000000LL;
      } else {
        wheel(next_wheel);
        next_wheel += 50000000LL;
      }
    }
  }
  ReplayResult radar(int64_t t, const std::vector<RadarPoint>& pts)
  {
    SensorEvent e(t, id++, handoffRadar(t, pts));
    return replay.ingest(e);
  }
};
}
TEST(Radar, RobustSignedVelocityWithGyroLeverAndOutliers)
{
  std::string why;
  Eigen::Vector3d v(-.18,.04,.015),w(.01,-.02,.03);
  auto r=RadarAdapter::estimate(rays(v,w,true),w,.2,why);
  ASSERT_TRUE(r.has_value())<<why;
  EXPECT_LT((r->velocity-v).norm(),1e-8);
  EXPECT_NEAR(r->inlier_fraction,.8,1e-9);
  auto stationary=RadarAdapter::estimate(rays(Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero()),
     Eigen::Vector3d::Zero(),0.,why);
  ASSERT_TRUE(stationary.has_value());EXPECT_LT(stationary->velocity.norm(),1e-9);
  EXPECT_FALSE(RadarAdapter::estimate(rays({6.,.2,0.},w),w,0.,why));
  auto bad=rays(v,w);
  for(auto& a:bad)a.ray=Eigen::Vector3d::UnitX();
  EXPECT_FALSE(RadarAdapter::estimate(bad,w,0.,why));
}
TEST(Radar, IndependentMotionGateRejectsWheelFaultAndKistlerPriority)
{
  EXPECT_TRUE(RadarAdapter::eligible(.2,{-0.2,.02,0.},.04,.2,false));
  EXPECT_FALSE(RadarAdapter::eligible(0.,{50.,0.,0.},10.,.2,false));
  EXPECT_FALSE(RadarAdapter::eligible(0.,{0.,0.,0.},10.,.2,false));
  EXPECT_FALSE(RadarAdapter::eligible(2.,{0.,0.,0.},.01,.2,false));
  EXPECT_FALSE(RadarAdapter::eligible(0.,{0.,0.,0.},.001,.2,true));
  EXPECT_FALSE(RadarAdapter::eligible(NAN,{0.,0.,0.},0.,.2,false));
}
TEST(Radar, UniqueFrameSyncStaticTFAndDopplerSign)
{
  RadarAdapter a;std::string why;tf2_msgs::msg::TFMessage m;
  for(int i=0;i<4;++i){
    geometry_msgs::msg::TransformStamped t;t.header.frame_id="base_link";t.child_frame_id=RadarAdapter::frames[i];
    t.transform.rotation.w=1.;t.transform.translation.x=.1*i;m.transforms.push_back(t);
  }
  a.staticTransforms(m);
  for(int i=0;i<3;++i)EXPECT_FALSE(a.ingest(i,cloud(i,1000000*i),why));
  auto b=a.ingest(3,cloud(3,3000000),why);ASSERT_TRUE(b.has_value())<<why;
  EXPECT_EQ(b->stamp_ns,1003000000);ASSERT_EQ(b->points.size(),120U);
  EXPECT_NEAR(b->points[0].radial,.123,1e-7);
  EXPECT_FALSE(a.ingest(0,cloud(0,0),why));EXPECT_EQ(why,"DUPLICATE_OR_OLD");
  for(int i=0;i<3;++i)EXPECT_FALSE(a.ingest(i,cloud(i,10000000),why));
  EXPECT_FALSE(a.ingest(3,cloud(3,20000000),why));EXPECT_EQ(why,"SYNC_GAP");
  // Fresh complete group after an unsynchronized/dropout group; nothing reused.
  for(int i=0;i<2;++i)EXPECT_FALSE(a.ingest(i,cloud(i,20000000),why));
  b=a.ingest(2,cloud(2,20000000),why);ASSERT_TRUE(b);EXPECT_EQ(b->stamp_ns,1020000000);
  RadarAdapter no_tf;
  for(int i=0;i<3;++i)EXPECT_FALSE(no_tf.ingest(i,cloud(i,0),why));
  EXPECT_FALSE(no_tf.ingest(3,cloud(3,0),why));EXPECT_EQ(why,"STATIC_TF_MISSING");
}
TEST(Radar, LateralMeasurementFullJacobianAndNoDirectLongitudinalRow)
{
  EskfState x;x.v=Eigen::Vector3d(.2,.1,.05);x.R=so3Exp({.12,-.18,.5});
  x.bg={.005,-.002,.01};Eigen::Vector3d w(.02,.04,.06),l(1.465,.172,.0403);
  RadarLateralMeasurement z{.02,.01,1000000000};
  auto o=radarLateralObservation(x,w,l,z);ASSERT_EQ(o.H.rows(),1);
  for(int j=0;j<15;++j){
    Vector15 d=Vector15::Zero();d[j]=1e-6;
    auto a=x,b=x;inject(a,d);inject(b,-d);
    auto ap=radarLateralObservation(a,w,l,z),bp=radarLateralObservation(b,w,l,z);
    EXPECT_NEAR(-(ap.residual[0]-bp.residual[0])/2e-6,o.H(0,j),1e-8);
  }
}
TEST(Radar, DelayedHeaderKistlerPriorityAndIndependentWheel)
{
  Estimate e;e.x.stamp_ns=1000000000;e.P=initialCovariance();
  ImuSample imu;imu.stamp_ns=e.x.stamp_ns;imu.force={0.,0.,9.80665};
  using V=Eigen::Vector3d;
  DelayedReplay replay(e,imu,{},V::Zero(),V::Zero(),V::Zero(),Eigen::Matrix3d::Identity());
  for(int i=1;i<=12;++i){auto s=imu;s.stamp_ns+=10000000LL*i;ASSERT_TRUE(replay.ingest({s.stamp_ns,uint64_t(i),s}).accepted);}
  RadarLateralMeasurement z{.02,.01,1085000000};
  auto result=replay.ingest({z.stamp_ns,100,z});ASSERT_TRUE(result.accepted)<<result.reason;
  EXPECT_TRUE(result.update.accepted);
  EXPECT_EQ(replay.current().x.stamp_ns,1120000000);
  EXPECT_FALSE(replay.ingest({z.stamp_ns,101,z}).accepted);
  WheelVelocityMeasurement wheel;wheel.stamp_ns=1090000000;wheel.valid=true;
  auto w=replay.ingest({wheel.stamp_ns,102,wheel});ASSERT_TRUE(w.accepted);EXPECT_TRUE(w.update.accepted);
  OpticalVelocityMeasurement opt;opt.stamp_ns=1080000000;opt.status_good=true;opt.use_x=false;
  opt.use_y=true;opt.xy=Eigen::Vector2d(0.,.01);
  auto k=replay.ingest({opt.stamp_ns,103,opt});ASSERT_TRUE(k.accepted);ASSERT_TRUE(k.update.accepted);
  auto decision=replay.finalDecision(100);ASSERT_TRUE(decision);EXPECT_FALSE(decision->measurement_accepted);
  RadarLateralMeasurement later{.01,.01,1100000000};
  EXPECT_FALSE(replay.ingest({later.stamp_ns,104,later}).accepted);
  EXPECT_EQ(replay.current().P.llt().info(),Eigen::Success);
}

TEST(RadarMotion, SignedPlanarAndSensorVelocity)
{
  using V = Eigen::Vector3d;
  for (V v : {V(0, 0, 0), V(.25, 0, 0), V(-.2, 0, 0), V(0, -.2, 0), V(.2, .1, 0), V(9, .3, 0)}) {
    for (double rate : {0., .18}) {
      V w(0, 0, rate);
      auto p = rays(v, w, true);
      for (int mask : {15, 14, 13, 11, 7}) {
        auto z = fitRadarMotion(p, mask);
        ASSERT_EQ(z.axes, 3) << z.reason;
        EXPECT_LT((z.motion - V(v.x(), v.y(), rate)).norm(), 1e-8);
        EXPECT_EQ(z.inliers, mask == 15 ? 320 : 240);
      }
      for (int i = 0; i < 4; ++i) {
        V l((i & 1) ? 1.5 : -.7, (i & 2) ? .3 : -.3, .6);
        auto z = fitRadarMotion(p, 1 << i);
        ASSERT_EQ(z.axes, 3);
        EXPECT_LT((z.motion - v - w.cross(l)).norm(), 1e-8);
      }
    }
  }
}

TEST(RadarMotion, GeometrySourceAndAliasing)
{
  auto p = rays({.1, .05, 0}, {0, 0, .1});
  p[0].interval = 1;
  EXPECT_EQ(fitRadarMotion(p, 15).reason, "ALIAS_RISK");
  p[0].interval = 40;
  p[0].stamp_ns = 6000000;
  EXPECT_EQ(fitRadarMotion(p, 15).reason, "SYNC_GAP");
  p.erase(p.begin(), p.begin() + 100);
  EXPECT_EQ(fitRadarMotion(p, 15).reason, "MISSING_SOURCE");
  EXPECT_EQ(fitRadarMotion(p, 14).axes, 3);
  for (int j = 0; j < 2; ++j) {
    for (auto& q : p) {
      q.ray = Eigen::Vector3d::Unit(j);
      q.lever_cross_ray = Eigen::Vector3d(0, 0, double(q.radar));
      q.radial = -.2 + .01 * q.radar;
    }
    auto z = fitRadarMotion(p, 14);
    ASSERT_EQ(z.axes, 1 << j) << z.reason;
    EXPECT_NEAR(z.motion[j], -.2, 1e-8);
    EXPECT_TRUE(std::isnan(z.motion[1 - j]));
  }
  for (auto& q : p) {
    q.ray = {.6, .8, 0};
  }
  EXPECT_EQ(fitRadarMotion(p, 14).axes, 0);
}

TEST(RadarMotion, MajorityMovingClusterIsAmbiguousAndNeedsIndependentGuards)
{
  auto p = rays({0, 0, 0}, {0, 0, 0});
  for (size_t i = 0; i < p.size(); ++i) {
    if (i % 100 < 80) {
      p[i].radial = p[i].ray.x() * 2.;
    }
  }
  auto z = fitRadarMotion(p, 15);
  ASSERT_EQ(z.axes, 3);
  EXPECT_GT(z.motion.x(), 1.8);
  RadarGate g;
  RadarPolicy policy;
  policy.mode = "F";
  std::string why;
  EXPECT_FALSE(g.select(policy, z, 1, .09, 0, {0, 0, 0}, 0, {0, 0, 0}, 0, false, why).research);
  EXPECT_EQ(why, "RADAR_EXIT_SPEED");
  for (int i = 0; i < 100; ++i) {
    p[i].radial = 5.;
  }
  EXPECT_EQ(fitRadarMotion(p, 15).axes, 0);
}

TEST(RadarMotion, MarginalCovarianceAndIndependentGates)
{
  auto p = rays({-.1, .02, 0}, {0, 0, .03});
  for (size_t i = 0; i < p.size(); ++i) {
    p[i].radial += .01 * std::sin(double(i));
  }
  auto z = fitRadarMotion(p, 15);
  ASSERT_EQ(z.axes, 3);
  Eigen::Matrix3d M = Eigen::Matrix3d::Zero();
  for (auto& s : z.support) {
    M += s.information;
  }
  EXPECT_TRUE(z.covariance.isApprox(M.inverse() * (400 * z.rms * z.rms / 397), 1e-9));
  EXPECT_EQ(z.covariance.llt().info(), Eigen::Success);
  RadarGate g;
  RadarPolicy policy;
  policy.mode = "F";
  policy.max_x = policy.max_y = .8;
  policy.frames = 2;
  policy.rho = .3;
  policy.add_fit = true;
  std::string why;
  int64_t t = 0;
  auto run = [&](double prior, bool k = false) {
    return g.select(policy, z, t += 60000000, .09, 0, {prior, 0, 0}, 0, {0, 0, 0}, 0, k, why)
        .research;
  };
  EXPECT_FALSE(run(4));
  EXPECT_FALSE(run(0));
  auto u = run(0);
  ASSERT_TRUE(u);
  EXPECT_EQ(u->axes, 3);
  EXPECT_NEAR(u->covariance(0, 1), .003 + z.covariance(0, 1), 1e-10);
  EXPECT_TRUE(run(.6));
  EXPECT_FALSE(run(0, true));
  EXPECT_FALSE(run(.6));
  policy.frames = 1;
  for (int bit : {1, 2}) {
    z.axes = bit;
    u = run(0);
    ASSERT_TRUE(u);
    EXPECT_EQ(u->axes, bit);
  }
  policy.mode = "D";
  EXPECT_FALSE(run(0));
  policy.exit = 10;
  EXPECT_FALSE(policy.valid());
}

TEST(RadarMotion, FullInnovationAndRefittedBiasDerivative)
{
  using V = Eigen::Vector3d;
  EskfState x;
  x.R = so3Exp({.2, -.15, .45});
  x.bg = {.02, -.01, .03};
  x.v = {.21, -.12, .08};
  V l(1.465, .172, .0403), w(.07, .06, .11), omega = w + x.bg, v(-.15, .08, .01);
  auto p = rays(v, w, true);
  std::string why;
  double worst = 0;
  for (int scene = 0; scene < 3; ++scene) {
    if (scene) {
      V a = scene == 1 ? V(.5, -.4, .3) : l;
      for (auto& q : p) {
        q.lever_cross_ray = a.cross(q.ray);
        q.radial = q.ray.dot(v) + q.lever_cross_ray.dot(w);
      }
    }
    auto fit = RadarAdapter::estimate(p, w, .6, why);
    ASSERT_TRUE(fit) << why;
    EXPECT_LT((fit->velocity - v).norm(), 1e-8);
    RadarUpdate z;
    z.reference_rate = w;
    z.velocity = v.head<2>();
    z.sensitivity = fit->dz_dbg.topRows<2>();
    for (int axes : {1, 2, 3}) {
      z.axes = axes;
      auto o = radarObservation(x, omega, l, z);
      EXPECT_DOUBLE_EQ(o.nis_limit, axes == 3 ? 13.815511 : 10.827566);
      if (scene == 2) {
        EXPECT_LT(o.H.middleCols(9, 3).norm(), 1e-10);
      }
      for (int j = 0; j < 15; ++j) {
        Vector15 d = Vector15::Zero();
        d[j] = 1e-6;
        auto a = x, b = x;
        inject(a, d);
        inject(b, -d);
        auto residual = [&](const EskfState& state, bool refit) {
          RadarUpdate r = z;
          if (refit) {
            auto fit2 = RadarAdapter::estimate(p, omega - state.bg, .6, why);
            r.velocity = fit2.value().velocity.head<2>();
            r.sensitivity.setZero();
          }
          return radarObservation(state, omega, l, r).residual;
        };
        for (bool refit : {true, false}) {
          double err = ((residual(b, refit) - residual(a, refit)) / 2e-6 - o.H.col(j)).norm();
          worst = std::max(worst, err);
          EXPECT_LT(err, 1e-7);
        }
      }
    }
  }
  std::cout << "maximum H error " << worst << "\n";
}

TEST(RadarMotion, ReplayBiasKistlerWheelAndFrontier)
{
  using V = Eigen::Vector3d;
  Estimate e;
  e.x.stamp_ns = 1000000000;
  e.P = initialCovariance();
  ImuSample imu;
  imu.stamp_ns = e.x.stamp_ns;
  imu.force = {0, 0, 9.80665};
  DelayedReplay a(e, imu, {}, V(1, .1, 0), V::Zero(), V::Zero(), Eigen::Matrix3d::Identity());
  for (int i = 1; i <= 40; ++i) {
    auto u = imu;
    u.stamp_ns += 10000000LL * i;
    ASSERT_TRUE(a.ingest({u.stamp_ns, uint64_t(i), u}).accepted);
  }
  auto b = a;
  auto reference = a;
  auto z = std::make_shared<RadarUpdate>();
  z->policy.mode = "E";
  z->axes = 3;
  z->velocity = {.03, .02};
  z->sensitivity(1, 2) = .7;
  z->covariance *= .01;
  SensorEvent r{1305000000, 101, RadarLateralMeasurement{.02, .01, 1305000000, z}};
  SensorEvent wheel{1250000000, 102, WheelVelocityMeasurement{.1, .01, 1250000000, true}};
  ASSERT_TRUE(a.ingest(r).accepted);
  ASSERT_TRUE(a.ingest(wheel).accepted);
  ASSERT_TRUE(b.ingest(wheel).accepted);
  EXPECT_GT(b.current().x.bg.norm(), 1e-9);
  ObservationUpdateTrace trace;
  auto result = b.ingest(r, &trace);
  ASSERT_TRUE(result.accepted) << result.reason;
  EXPECT_EQ(trace.observation.H.rows(), 2);
  EXPECT_EQ(result.update.kalman_gain.cols(), 2);
  EXPECT_TRUE(a.current().P.isApprox(b.current().P, 1e-12));
  EXPECT_TRUE(a.current().x.v.isApprox(b.current().x.v, 1e-12));
  EXPECT_EQ(a.current().x.stamp_ns, 1400000000);
  auto later = wheel;
  later.id = 103;
  later.stamp_ns = 1320000000;
  std::get<WheelVelocityMeasurement>(later.data).stamp_ns = later.stamp_ns;
  EXPECT_EQ(a.ingest(later).reason, "WHEEL_RADAR_ONLY");
  OpticalVelocityMeasurement k;
  k.stamp_ns = 1290000000;
  k.status_good = true;
  k.use_x = true;
  k.use_y = true;
  k.xy.setZero();
  ASSERT_TRUE(a.ingest({k.stamp_ns, 104, k}).update.accepted);
  EXPECT_FALSE(a.finalDecision(101)->measurement_accepted);
  EXPECT_TRUE(a.finalDecision(103)->measurement_accepted);
  EXPECT_EQ(a.radarStamps().first, 0);
  ASSERT_TRUE(reference.ingest(wheel).accepted);
  ASSERT_TRUE(reference.ingest({k.stamp_ns, 104, k}).accepted);
  ASSERT_TRUE(reference.ingest(later).accepted);
  EXPECT_TRUE(a.current().P.isApprox(reference.current().P, 1e-13));
  Estimate posterior, expected;
  ASSERT_TRUE(a.atAfterEvents(r.stamp_ns, posterior));
  ASSERT_TRUE(reference.at(r.stamp_ns, expected));
  EXPECT_EQ(posterior.x.stamp_ns, r.stamp_ns);
  EXPECT_TRUE(posterior.P.isApprox(expected.P, 1e-13));
  EXPECT_EQ(a.current().P.llt().info(), Eigen::Success);
}

TEST(RadarMotion, DirectionalSpeedEnvelopeAndNumericalNis)
{
  RadarPolicy p;
  p.mode = "F";
  p.max_x = .4;
  p.max_y = .2;
  p.gyro_std = .01;
  RadarGate gate;
  std::string reason;
  auto fit = fitRadarMotion(rays({.3, .01, 0}, {0, 0, .1}), 15);
  auto z = gate.select(p, fit, 100, .09, .3, {.3, 0, 0}, .3, {0, 0, .1}, .1, false, reason);
  ASSERT_TRUE(z.research);
  EXPECT_EQ(z.research->axes, 1);
  for (int mask : {1, 2, 3}) {
    RadarUpdate u = *z.research;
    u.axes = mask;
    u.velocity = {-.05, .02};
    Estimate e;
    e.P = initialCovariance();
    e.x.v = {.1, .02, .01};
    e.x.R = so3Exp({.18, -.12, .3});
    e.x.bg = {.01, -.02, .03};
    Eigen::Vector3d w(.03, .04, .11), l(1, .1, .05);
    auto o = radarObservation(e.x, w, l, u);
    for (int j = 0; j < 15; ++j) {
      Vector15 d = Vector15::Zero();
      d[j] = 1e-6;
      auto a = e.x, b = e.x;
      inject(a, d);
      inject(b, -d);
      EXPECT_LT(
          ((radarObservation(b, w, l, u).residual - radarObservation(a, w, l, u).residual) / 2e-6 -
           o.H.col(j))
              .norm(),
          1e-8);
    }
    auto expect = o.residual.dot((o.H * e.P * o.H.transpose() + o.R).inverse() * o.residual);
    auto result = josephUpdate(e, o);
    ASSERT_TRUE(result.accepted);
    EXPECT_NEAR(result.nis, expect, 1e-10);
    EXPECT_EQ(e.P.llt().info(), Eigen::Success);
  }
}

TEST(Radar, Fa24R0SignedPlanarHuber)
{
  const Eigen::Vector3d motion(-.18, .04, .025);
  auto points = rays(Eigen::Vector3d(motion.x(),motion.y(),0.), Eigen::Vector3d::Zero());
  for (size_t i=0; i<points.size(); ++i)
    points[i].radial += motion.z()*points[i].lever_cross_ray.z() + (i%5==0 ? 2. : 0.);
  const auto fit = fitRadarFa24R0(points);
  ASSERT_EQ(fit.axes,3) << fit.reason;
  EXPECT_LT((fit.motion-motion).norm(),1e-8);
}

TEST(Radar, ResearchSyncTolerancePreservesPhysicalHeaders)
{
  RadarAdapter a, b; std::string why; tf2_msgs::msg::TFMessage m;
  for(int i=0;i<4;++i){
    geometry_msgs::msg::TransformStamped t;t.header.frame_id="base_link";
    t.child_frame_id=RadarAdapter::frames[i];t.transform.rotation.w=1.;m.transforms.push_back(t);
  }
  a.staticTransforms(m);b.staticTransforms(m);
  for(int i=0;i<3;++i){
    EXPECT_FALSE(a.ingest(i,cloud(i,0),why,15,true));
    EXPECT_FALSE(b.ingest(i,cloud(i,0),why,15,true,10000000));
  }
  EXPECT_FALSE(a.ingest(3,cloud(3,8000000),why,15,true));EXPECT_EQ(why,"SYNC_GAP");
  auto r=b.ingest(3,cloud(3,8000000),why,15,true,10000000);
  ASSERT_TRUE(r.has_value())<<why; EXPECT_EQ(r->stamp_ns,1008000000);
  EXPECT_EQ(r->points.front().stamp_ns,1000000000); EXPECT_EQ(r->points.back().stamp_ns,1008000000);
  EXPECT_FALSE(b.ingest(0,cloud(0,20000000),why,15,false,10000000));EXPECT_EQ(why,"SYNC_CONFIG");
}

TEST(CausalObservationQueue, WaitForBothPhysicalClockAndCommittedImu)
{
  using Q = CausalObservationQueue<int>;
  using D = Q::Decision;
  Q q;
  const auto start = Q::Clock::time_point(std::chrono::seconds(1));
  const int64_t t = 1000000000;
  EXPECT_EQ(q.push(t,start,17,t-5000000,t-10000000,start),D::Wait);
  std::vector<int> delivered;
  auto cb = [&](D d, Q::Entry e) {
    EXPECT_EQ(d,D::Ready); EXPECT_EQ(e.stamp_ns,t); delivered.push_back(e.payload);
  };
  q.drain(t,t-1000000,start+std::chrono::milliseconds(10),cb);
  q.drain(t-1000000,t,start+std::chrono::milliseconds(10),cb);
  EXPECT_TRUE(delivered.empty());
  q.drain(t,t,start+std::chrono::milliseconds(10),cb);
  q.drain(t,t,start+std::chrono::milliseconds(20),cb);
  ASSERT_EQ(delivered.size(),1U); EXPECT_EQ(delivered[0],17);
  EXPECT_EQ(q.size(),0U);
}

TEST(CausalObservationQueue, ExpiryDuplicateCapacityAndEpochReset)
{
  using Q = CausalObservationQueue<int>;
  using D = Q::Decision;
  Q q;
  const auto start = Q::Clock::time_point(std::chrono::seconds(1));
  const int64_t t = 1000000000;
  EXPECT_EQ(q.push(t,start,1,t-1,t-1,start),D::Wait);
  EXPECT_EQ(q.push(t,start,2,t-1,t-1,start),D::Duplicate);
  EXPECT_EQ(q.push(t+Q::kWaitNs+1,start,3,t,t,start),D::Future);
  size_t expired=0;
  q.drain(t,t,start+std::chrono::milliseconds(100),[&](D d,Q::Entry e){
    EXPECT_EQ(d,D::Expired); EXPECT_EQ(e.payload,1); ++expired;
  });
  EXPECT_EQ(expired,1U);
  for(size_t i=0;i<Q::kCapacity;++i)
    EXPECT_EQ(q.push(t+i,start,1,t-1,t-1,start),D::Wait);
  EXPECT_EQ(q.push(t+Q::kCapacity,start,1,t-1,t-1,start),D::Capacity);
  q.clear();
  q.drain(t+100,t+100,start,[&](D,Q::Entry){ADD_FAILURE();});
  EXPECT_EQ(q.size(),0U);
}

TEST(Radar, HandoffConflictResetsQualificationNoImmediateStrongRestore)
{
  const auto pts = rays(Eigen::Vector3d(.2, .05, 0), Eigen::Vector3d::Zero());
  const auto diag_pts = diagRays(Eigen::Vector3d(.2, .05, 0));
  {
    HandoffHarness h(RadarHandoffMode::Decoupled, false);
    h.advance(h.t0 + 250000000LL);
    auto r1 = h.radar(h.t0 + 250000000LL, pts);
    h.advance(h.t0 + 300000000LL);
    auto r2 = h.radar(h.t0 + 300000000LL, pts);
    h.advance(h.t0 + 350000000LL);
    auto r3 = h.radar(h.t0 + 350000000LL, pts);
    ASSERT_TRUE(r1.update.accepted) << r1.reason;
    EXPECT_NEAR(r1.update.measurement_covariance(0, 0), .01, 1e-9);
    ASSERT_TRUE(r2.update.accepted) << r2.reason;
    EXPECT_NEAR(r2.update.measurement_covariance(0, 0), .01, 1e-9);
    ASSERT_TRUE(r3.update.accepted) << r3.reason;
    EXPECT_NEAR(r3.update.measurement_covariance(0, 0), .0025, 1e-9);

    // Held gyro disagrees with the frozen R0 cloud diagnostic on this scan.
    h.advance(h.t0 + 400000000LL, .1);
    auto bad = h.radar(h.t0 + 400000000LL, diag_pts);
    ASSERT_TRUE(bad.update.accepted) << bad.reason;
    EXPECT_EQ(bad.reason, "RADAR:ACCEPT");
    EXPECT_NEAR(bad.update.measurement_covariance(0, 0), .01, 1e-9) << bad.reason;
    auto after_bad = h.replay.handoffState();
    EXPECT_EQ(after_bad.consecutive, 0);
    EXPECT_FALSE(after_bad.strong_ready);
    EXPECT_TRUE(after_bad.qualification_invalidated);
    EXPECT_TRUE(after_bad.conflict);

    // Next consistent scan starts fresh at conservative R, never old strong R.
    h.advance(h.t0 + 430000000LL, 0.);
    auto next = h.radar(h.t0 + 430000000LL, pts);
    ASSERT_TRUE(next.update.accepted) << next.reason;
    EXPECT_NEAR(next.update.measurement_covariance(0, 0), .01, 1e-9) << next.reason;
    auto after_next = h.replay.handoffState();
    EXPECT_EQ(after_next.consecutive, 1);
    EXPECT_FALSE(after_next.strong_ready);
  }
  {
    // Historical B0 control keeps old count and restores strong ramp weight.
    HandoffHarness h(RadarHandoffMode::Fa49Control, false);
    h.advance(h.t0 + 250000000LL);
    h.radar(h.t0 + 250000000LL, pts);
    h.advance(h.t0 + 300000000LL);
    h.radar(h.t0 + 300000000LL, pts);
    h.advance(h.t0 + 350000000LL);
    auto p3 = h.radar(h.t0 + 350000000LL, pts);
    ASSERT_TRUE(p3.update.accepted) << p3.reason;
    EXPECT_NEAR(p3.update.measurement_covariance(0, 0), .0125, 1e-9);
    h.advance(h.t0 + 400000000LL, .1);
    auto bad = h.radar(h.t0 + 400000000LL, diag_pts);
    ASSERT_TRUE(bad.update.accepted) << bad.reason;
    EXPECT_EQ(bad.reason, "RADAR:ACCEPT");
    EXPECT_NEAR(bad.update.measurement_covariance(0, 0), .01, 1e-9);
    EXPECT_EQ(h.replay.handoffState().consecutive, 3);
    h.advance(h.t0 + 430000000LL, 0.);
    auto next = h.radar(h.t0 + 430000000LL, pts);
    ASSERT_TRUE(next.update.accepted) << next.reason;
    EXPECT_NEAR(next.update.measurement_covariance(0, 0), .00625, 1e-9);
    EXPECT_EQ(h.replay.handoffState().consecutive, 4);
  }
  {
    // Expiry gap invalidates qualification as well.
    HandoffHarness h(RadarHandoffMode::Decoupled, false);
    h.advance(h.t0 + 250000000LL);
    h.radar(h.t0 + 250000000LL, pts);
    h.advance(h.t0 + 300000000LL);
    h.radar(h.t0 + 300000000LL, pts);
    h.advance(h.t0 + 350000000LL);
    h.radar(h.t0 + 350000000LL, pts);
    h.advance(h.t0 + 600000000LL);
    auto late = h.radar(h.t0 + 600000000LL, pts);
    ASSERT_TRUE(late.update.accepted) << late.reason;
    EXPECT_NEAR(late.update.measurement_covariance(0, 0), .01, 1e-9);
    EXPECT_EQ(h.replay.handoffState().consecutive, 1);
    EXPECT_FALSE(h.replay.handoffState().strong_ready);
  }
}
TEST(Radar, HandoffContinuousWeightHasNoReadyStep)
{
  const auto pts = rays(Eigen::Vector3d(.2, .05, 0), Eigen::Vector3d::Zero());
  HandoffHarness h(RadarHandoffMode::Decoupled, true);
  double previous = .01;
  for (int i = 1; i <= 8; ++i) {
    const int64_t t = h.t0 + 250000000LL + (i - 1) * 60000000LL;
    h.advance(t, 0.);
    auto r = h.radar(t, pts);
    ASSERT_TRUE(r.update.accepted) << i << " " << r.reason;
    const double v = r.update.measurement_covariance(0, 0);
    EXPECT_LE(v, previous + 1e-12) << i;
    EXPECT_GE(v, .0025 - 1e-12) << i;
    previous = v;
  }
  EXPECT_NEAR(previous, .0025, 1e-9);
}
TEST(Radar, HandoffAxisOwnershipAndReplayRollbackConsistency)
{
  const auto pts = rays(Eigen::Vector3d(.2, .05, 0), Eigen::Vector3d::Zero());
  HandoffHarness h(RadarHandoffMode::Decoupled, false);
  h.advance(h.t0 + 250000000LL);
  auto r1 = h.radar(h.t0 + 250000000LL, pts);
  ASSERT_TRUE(r1.update.accepted) << r1.reason;
  EXPECT_EQ(h.replay.ownershipState().vy_owner, VyOwner::Radar);

  OpticalVelocityMeasurement ky;
  ky.stamp_ns = h.t0 + 270000000LL;
  ky.xy = Eigen::Vector2d(0, .05);
  ky.status_good = true;
  ky.use_x = false;
  ky.use_y = true;
  SensorEvent ke(ky.stamp_ns, h.id++, ky);
  auto kr = h.replay.ingest(ke);
  EXPECT_EQ(kr.reason, "KISTLER_Y_RADAR_OWNER");
  EXPECT_FALSE(kr.update.accepted);
  // Same physical time: Radar owns only vy; Wheel vx and Kistler vx still fuse.
  SensorEvent wx(h.t0 + 260000000LL, h.id++, WheelVelocityMeasurement{});
  {
    WheelVelocityMeasurement w;
    w.stamp_ns = h.t0 + 260000000LL;
    w.speed_m_s = .2;
    w.variance = .01;
    w.valid = true;
    w.raw_median_mps = .2;
    w.raw_max_mps = .2;
    wx.data = w;
  }
  auto wr = h.replay.ingest(wx);
  EXPECT_TRUE(wr.update.accepted) << wr.reason;
  EXPECT_EQ(wr.update.measurement_covariance.rows(), 1);
  OpticalVelocityMeasurement kx = ky;
  kx.stamp_ns = h.t0 + 280000000LL;
  kx.use_x = true;
  kx.use_y = false;
  kx.xy = Eigen::Vector2d(.2, 0.);
  auto kxr = h.replay.ingest(SensorEvent(kx.stamp_ns, h.id++, kx));
  EXPECT_TRUE(kxr.update.accepted) << kxr.reason;
  EXPECT_EQ(kxr.update.measurement_covariance.rows(), 1);

  // After the physical-time ownership ticket expires Kistler vy may fuse again.
  h.advance(h.t0 + 380000000LL, 0.);
  ky.stamp_ns = h.t0 + 380000000LL;
  SensorEvent ke2(ky.stamp_ns, h.id++, ky);
  auto kr2 = h.replay.ingest(ke2);
  EXPECT_TRUE(kr2.update.accepted) << kr2.reason;

  // Physical-time sorting with a late earlier Wheel callback must match ordered replay.
  HandoffHarness ordered(RadarHandoffMode::Decoupled, false);
  ordered.advance(ordered.t0 + 250000000LL);
  ordered.radar(ordered.t0 + 250000000LL, pts);
  ordered.advance(ordered.t0 + 400000000LL);

  HandoffHarness late(RadarHandoffMode::Decoupled, false);
  for (int64_t t = late.t0 + 10000000LL; t <= late.t0 + 400000000LL; t += 10000000LL) {
    if (t != late.t0 + 50000000LL) late.imu(t);
  }
  for (int64_t t = late.t0 + 100000000LL; t <= late.t0 + 400000000LL; t += 50000000LL)
    late.wheel(t);
  late.radar(late.t0 + 250000000LL, pts);
  late.wheel(late.t0 + 50000000LL);
  EXPECT_EQ(ordered.replay.current().x.stamp_ns, late.replay.current().x.stamp_ns);
  EXPECT_LT((ordered.replay.current().x.p - late.replay.current().x.p).norm(), 1e-9);
  EXPECT_EQ(ordered.replay.handoffState().consecutive, late.replay.handoffState().consecutive);
  EXPECT_EQ(ordered.replay.handoffState().strong_ready, late.replay.handoffState().strong_ready);
}
TEST(Stationary, SoftZuptRequiresIndependentAgreementAndReleasesImmediately)
{
  StationaryConfig c;
  c.enabled = true;
  c.strict_radar_stop = true;
  c.min_stop_sources = 2;
  c.soft_zupt = true;
  EXPECT_TRUE(c.valid());
  const int64_t t = 100000000LL;
  const int64_t now = t + 100000000LL;
  {
    StationaryDetector d;
    d.observeImu(testStillImu(now), c);
    d.observeRadar(t, true, true, 0., c, 0);
    d.observeWheel(t, 0., true, true, c);
    d.evaluate(now, c, 9.80665);
    EXPECT_TRUE(d.softZuptActive());
    EXPECT_FALSE(d.zuptActive());
    // Single-wheel conflict releases immediately with no lock.
    d.observeImu(testStillImu(now + 10000000LL), c);
    d.observeWheel(now + 10000000LL, .5, true, true, c);
    d.evaluate(now + 10000000LL, c, 9.80665);
    EXPECT_FALSE(d.softZuptActive());
  }
  {
    // Wheel stuck zero while Radar reports motion must never soft-lock.
    StationaryDetector w;
    w.observeImu(testStillImu(now), c);
    w.observeRadar(t, true, true, .2, c, 0);
    w.observeWheel(t, 0., true, true, c);
    w.evaluate(now, c, 9.80665);
    EXPECT_FALSE(w.softZuptActive());
  }
  {
    // Missing Radar cannot soft-lock either.
    StationaryDetector nr;
    nr.observeImu(testStillImu(now), c);
    nr.observeWheel(t, 0., true, true, c);
    nr.evaluate(now, c, 9.80665);
    EXPECT_FALSE(nr.softZuptActive());
  }
}
TEST(Radar, DirectionalDiagnosticDetectsGyroDisagreement)
{
  const auto pts = diagRays(Eigen::Vector3d(.2, .05, 0));
  auto ok = fitRadarFa24R0Gyro(pts, 0.);
  ASSERT_TRUE(ok.ok);
  EXPECT_NEAR(ok.velocity.x(), .2, 1e-6);
  EXPECT_NEAR(ok.velocity.y(), .05, 1e-6);
  auto bad = fitRadarFa24R0Gyro(pts, .1);
  EXPECT_TRUE(bad.ok);
  EXPECT_GT(std::abs(bad.velocity.y() - .05), .025);
}

TEST(Radar, SoftZuptIsFull15DAndReleasesOnSingleWheelConflict)
{
  const auto zero_pts = rays(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
  HandoffHarness r0(RadarHandoffMode::Decoupled, false, true, Eigen::Vector3d::Zero());
  for (int64_t t = r0.t0 + 10000000LL; t <= r0.t0 + 250000000LL; t += 10000000LL) {
    if ((t - r0.t0) % 50000000LL == 0) r0.wheel(t, 0.);
    r0.imu(t);
  }
  auto radar = r0.radar(r0.t0 + 250000000LL, zero_pts);
  ASSERT_TRUE(radar.update.accepted) << radar.reason;
  for (int64_t t = r0.t0 + 260000000LL; t <= r0.t0 + 330000000LL; t += 10000000LL)
    r0.imu(t);
  {
    SensorEvent e(r0.t0 + 340000000LL, r0.id++, HandoffHarness::makeHeld(r0.t0 + 340000000LL, 0.));
    auto r = r0.replay.ingest(e);
    ASSERT_TRUE(r.accepted) << r.reason;
    ASSERT_TRUE(r.update.accepted) << r.reason;
    ASSERT_EQ(r.update.measurement_covariance.rows(), 2);
    ASSERT_EQ(r.update.measurement_covariance.cols(), 2);
    EXPECT_NEAR(r.update.measurement_covariance(0, 0), .0025, 1e-12);
    EXPECT_EQ(r0.replay.handoffState().last_soft_zupt_ns, e.stamp_ns);
  }
  // A single conflicting Wheel sample releases soft ZUPT immediately.
  r0.wheel(r0.t0 + 360000000LL, .5);
  SensorEvent move(r0.t0 + 370000000LL, r0.id++, HandoffHarness::makeHeld(r0.t0 + 370000000LL, 0.));
  auto after = r0.replay.ingest(move);
  ASSERT_TRUE(after.accepted) << after.reason;
  EXPECT_FALSE(after.update.accepted);
  EXPECT_EQ(r0.replay.handoffState().last_soft_zupt_ns, -1);
  // Wheel stuck zero with moving Radar must not apply soft ZUPT either.
  HandoffHarness stuck(RadarHandoffMode::Decoupled, false, true, Eigen::Vector3d::Zero());
  const auto moving_pts = rays(Eigen::Vector3d(.2, 0., 0.), Eigen::Vector3d::Zero());
  for (int64_t t = stuck.t0 + 10000000LL; t <= stuck.t0 + 250000000LL; t += 10000000LL) {
    if ((t - stuck.t0) % 50000000LL == 0) stuck.wheel(t, 0.);
    stuck.imu(t);
  }
  stuck.radar(stuck.t0 + 250000000LL, moving_pts);
  for (int64_t t = stuck.t0 + 260000000LL; t <= stuck.t0 + 360000000LL; t += 10000000LL) {
    if ((t - stuck.t0) % 50000000LL == 0) stuck.wheel(t, 0.);
    SensorEvent e(t, stuck.id++, HandoffHarness::makeHeld(t, 0.));
    auto r = stuck.replay.ingest(e);
    EXPECT_EQ(stuck.replay.handoffState().last_soft_zupt_ns, -1);
    EXPECT_FALSE(r.update.accepted) << t;
  }
}

TEST(DirectionalMap, SustainedForwardAndReverseLeaveRepeatedView)
{
  for (double speed : {.30, -.30, .05, -.05}) {
    DirectionalMapGate gate;
    bool projected = false;
    for (int i = 0; i <= 1500; ++i) {
      const int64_t t = 1000000000LL + i * 10000000LL;
      gate.observeWheel(t, speed, std::abs(speed));
      gate.tick(t, Eigen::Vector3d::Zero(), {0,0,9.80665}, 9.80665, false);
      if (i % 5) continue;
      gate.observeRadar(t, 0., true);
      gate.factor(t);
      projected |= gate.forward.information == 0.;
      if (i >= 1200) { EXPECT_EQ(gate.forward.information, 1.); }
      gate.observeScan(t, {speed*i*.01,0}, 0.);
    }
    EXPECT_TRUE(projected);
  }
}

TEST(DirectionalMap, HandoffRestoresOnlyForwardInformation)
{
  DirectionalMapGate g;
  for (int i = 1; i <= 600; ++i) {
    const int64_t t = 1000000000LL + i * 10000000LL;
    g.observeWheel(t,0.,0.);
    if (i <= 75) g.observeRadar(t,0.,true);
    else g.observeSide(t,0.);
    g.tick(t,Eigen::Vector3d::Zero(),{0,0,9.80665},9.80665,false);
    if (i%5) continue;
    g.factor(t);
    g.observeScan(t,{0.,0.},0.);
    if (i >= 75) { EXPECT_EQ(g.lateral.information,0.); }
    if (i > 75) { EXPECT_GT(g.forward.information,0.); }
  }
  EXPECT_EQ(g.forward.information,1.);
  g.observeRadar(7010000000LL,0.,true);
  g.observeRadar(7020000000LL,.12,false);
  g.observeRadar(7030000000LL,.01,false);
  EXPECT_FALSE(g.repeatedHorizontalView(7030000000LL));
}

TEST(DirectionalMap, DopplerQualifiedSlipAndDelayedInvalidation)
{
  using V = Eigen::Vector3d;
  for (double acceleration : {-.15, .15, -.05, .05, .01}) {
    const int64_t origin = 1000000000LL;
    DelayedReplay a(HandoffHarness::makeEstimate(V::Zero()), testStillImu(origin),
                    {}, V::Zero(), V::Zero(), V::Zero(), Eigen::Matrix3d::Identity());
    a.configureRearModel(DelayedReplay::RearModel::DirectionalContact);
    a.configureDirectionalMap(true);
    RadarHandoffConfig cfg;
    cfg.mode = RadarHandoffMode::Decoupled;
    a.configureHandoff(cfg);
    auto b = a;
    uint64_t id = 0;
    SensorEvent delayed;
    bool four = false;
    for (int i = 1; i <= 300; ++i) {
      const int64_t t = origin + i*10000000LL;
      const double elapsed = std::max(0., i*.01 - 1.);
      const double vy = acceleration * std::min(1.,elapsed);
      auto imu = testStillImu(t);
      if (i >= 100 && i < 200) imu.force.y() = acceleration;
      WheelVelocityMeasurement w{0.,.01,t,true};
      w.raw_median_mps = w.raw_max_mps = 0.;
      SensorEvent u(t,++id,imu), wheel(t,++id,w);
      for (auto* r : {&a,&b}) {
        ASSERT_TRUE(r->ingest(u).accepted);
        ASSERT_TRUE(r->ingest(wheel).accepted);
      }
      if (i%5) continue;
      auto z = handoffRadar(t,rays({0.,vy,0.},V::Zero()));
      if (i == 70) {
        z = {};
        z.stamp_ns = t;
        z.invalid_fit = true;
      }
      SensorEvent radar(t,++id,z);
      auto result = a.ingest(radar);
      if (i == 70) delayed = radar;
      else ASSERT_TRUE(b.ingest(radar).accepted);
      if (i == 75) { ASSERT_TRUE(b.ingest(delayed).accepted); }
      if (i >= 40 && !z.invalid_fit) { ASSERT_TRUE(result.update.accepted) << result.reason; }
      LidarPoseMeasurement p;
      p.stamp_ns = t;
      p.p_base = {0.,vy*(elapsed <= 1. ? elapsed/2 : elapsed-.5),0.};
      SensorEvent map(t,++id,p);
      auto scan = a.ingest(map);
      ASSERT_TRUE(scan.update.accepted) << scan.reason;
      ASSERT_TRUE(b.ingest(map).accepted);
      if (i == 60) four = scan.update.observation_dimension == 4;
      if (i == 75) { EXPECT_NE(scan.update.observation_dimension,4); }
      ASSERT_EQ(a.current().P.llt().info(),Eigen::Success);
    }
    EXPECT_TRUE(four);
    EXPECT_NEAR(a.current().x.p.y(),1.5*acceleration,.004);
    EXPECT_TRUE(a.current().P.isApprox(b.current().P,1e-12));
    EXPECT_TRUE(a.current().x.p.isApprox(b.current().x.p,1e-12));
  }
}
