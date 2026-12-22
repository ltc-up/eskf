#include <gtest/gtest.h>
#include <Eigen/Cholesky>
#include <cstring>
#include "eskf_localizer/adapters/radar_adapter.hpp"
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
