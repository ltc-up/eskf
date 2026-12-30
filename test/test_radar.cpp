#include <gtest/gtest.h>
#include <Eigen/Cholesky>
#include <cstring>
#include "eskf_localizer/adapters/radar_adapter.hpp"
#include "eskf_localizer/estimation/causal_observation_queue.hpp"
#include "eskf_localizer/estimation/delayed_replay.hpp"
#include "eskf_localizer/kalman_filter/eskf_state.hpp"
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
  HandoffHarness(RadarHandoffMode mode,
                 Eigen::Vector3d v0 = Eigen::Vector3d(.2, .05, 0))
      : replay(makeEstimate(v0), makeHeld(t0), ImuNoise{}, Eigen::Vector3d::Zero(),
               Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity())
  {
    next_imu = t0 + 10000000LL;
    next_wheel = t0 + 50000000LL;
    RadarHandoffConfig hc;
    hc.mode = mode;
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

TEST(Radar, SyncTolerancePreservesPhysicalHeaders)
{
  RadarAdapter a, b; std::string why; tf2_msgs::msg::TFMessage m;
  for(int i=0;i<4;++i){
    geometry_msgs::msg::TransformStamped t;t.header.frame_id="base_link";
    t.child_frame_id=RadarAdapter::frames[i];t.transform.rotation.w=1.;m.transforms.push_back(t);
  }
  a.staticTransforms(m);b.staticTransforms(m);
  for(int i=0;i<3;++i){
    EXPECT_FALSE(a.ingest(i,cloud(i,0),why));
    EXPECT_FALSE(b.ingest(i,cloud(i,0),why,10000000));
  }
  EXPECT_FALSE(a.ingest(3,cloud(3,8000000),why));EXPECT_EQ(why,"SYNC_GAP");
  auto r=b.ingest(3,cloud(3,8000000),why,10000000);
  ASSERT_TRUE(r.has_value())<<why; EXPECT_EQ(r->stamp_ns,1008000000);
  EXPECT_EQ(r->points.front().stamp_ns,1000000000); EXPECT_EQ(r->points.back().stamp_ns,1008000000);
  EXPECT_FALSE(b.ingest(0,cloud(0,20000000),why,11000000));EXPECT_EQ(why,"SYNC_CONFIG");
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
    HandoffHarness h(RadarHandoffMode::Decoupled);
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
    // Expiry gap invalidates qualification as well.
    HandoffHarness h(RadarHandoffMode::Decoupled);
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
TEST(Radar, HandoffAxisOwnershipAndReplayRollbackConsistency)
{
  const auto pts = rays(Eigen::Vector3d(.2, .05, 0), Eigen::Vector3d::Zero());
  HandoffHarness h(RadarHandoffMode::Decoupled);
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
  HandoffHarness ordered(RadarHandoffMode::Decoupled);
  ordered.advance(ordered.t0 + 250000000LL);
  ordered.radar(ordered.t0 + 250000000LL, pts);
  ordered.advance(ordered.t0 + 400000000LL);

  HandoffHarness late(RadarHandoffMode::Decoupled);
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


TEST(RadarAdapter, MeasurementConstructionPreservesFitHeaderAndNegativeEvidence)
{
  RadarAdapter::Bundle b;
  b.stamp_ns = 1234567890LL;
  b.points = rays(Eigen::Vector3d(0.2, 0.05, 0.0), Eigen::Vector3d::Zero());
  const auto fit = fitRadarFa24R0(b.points);
  ASSERT_EQ(fit.axes, 3);
  constexpr int64_t release = 1239567890LL;
  const auto z = RadarAdapter::measurement(b, .1, release);
  EXPECT_EQ(z.stamp_ns, b.stamp_ns);
  EXPECT_EQ(z.evidence_available_ns, release);
  EXPECT_DOUBLE_EQ(z.vy_mps, fit.motion.y());
  EXPECT_DOUBLE_EQ(z.variance_m2s2, .1 * .1);
  EXPECT_TRUE(z.planar_evidence_valid);
  EXPECT_FALSE(z.invalid_fit);
  EXPECT_TRUE(z.planar_evidence_mps.isApprox(fit.motion.head<2>(), 0.0));
  ASSERT_TRUE(z.quality_points);
  EXPECT_EQ(z.quality_points->size(), b.points.size());
  b.points.clear();
  EXPECT_FALSE(z.quality_points->empty());
  const auto invalid = RadarAdapter::measurement(b, .1, release);
  EXPECT_EQ(invalid.stamp_ns, b.stamp_ns);
  EXPECT_TRUE(invalid.invalid_fit);
  EXPECT_FALSE(invalid.planar_evidence_valid);
  EXPECT_TRUE(invalid.hasReplayEvidence());
  EXPECT_EQ(invalid.evidence_available_ns, 0);
  EXPECT_FALSE(invalid.quality_points);
}
