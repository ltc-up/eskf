#include <iostream>
#include <fstream>
#include <iomanip>
#include <map>
#include <string>
#include <limits>
#include <Eigen/Dense>
#include "eskf_localizer/estimation/delayed_replay.hpp"
using namespace eskf_localizer;
struct Rec {int64_t h,r;int32_t type,flags;double v[10];};
struct Grid {int64_t h,r;};
static_assert(sizeof(Rec)==104);static_assert(sizeof(Grid)==16);
using V3=Eigen::Vector3d;
const V3 lever(1.465,-.172,.353), optical(3.157,0,.497);
int main(int argc,char**argv) {
 if(argc!=6)return 2;
 std::ifstream seed(argv[1]);Estimate z;ImuSample held;
 seed>>z.x.stamp_ns;held.stamp_ns=z.x.stamp_ns;
 for(auto *vec:{&z.x.p,&z.x.v,&z.x.bg,&z.x.ba})for(int i=0;i<3;i++)seed>>(*vec)[i];
 for(int i=0;i<3;i++)for(int j=0;j<3;j++)seed>>z.x.R(i,j);
 for(int i=0;i<15;i++)for(int j=0;j<15;j++)seed>>z.P(i,j);
 for(auto *vec:{&held.omega,&held.force})for(int i=0;i<3;i++)seed>>(*vec)[i];
 if(!seed)return 3;
 DelayedReplay replay(z,held,ImuNoise{},lever,V3::Zero(),optical-lever,Eigen::Matrix3d::Identity());
 replay.configureRearModel(DelayedReplay::RearModel::DirectionalContact);
 std::ifstream ev(argv[2],std::ios::binary),gr(argv[3],std::ios::binary);
 std::ofstream out(argv[4]);std::string mode=argv[5];out<<std::setprecision(16);
 out<<"h,r,x,y,z,yaw,pitch,roll,vx,vy,vz,world_vx,world_vy,bgz,sigma_x,sigma_y\n";
 std::map<std::string,long> counts;Rec rec;Grid g;
 auto read=[&](){return bool(ev.read(reinterpret_cast<char*>(&rec),sizeof rec));};
 bool has=read();uint64_t id=0;size_t missing=0,rep=0,total=0;
 while(gr.read(reinterpret_cast<char*>(&g),sizeof g)) {
  while(has&&rec.r<=g.r) {
   SensorEvent e;
   if(rec.type==0) {ImuSample u;u.stamp_ns=rec.h;u.omega=V3(rec.v[0],rec.v[1],rec.v[2]);u.force=V3(rec.v[3],rec.v[4],rec.v[5]);e=SensorEvent(rec.h,++id,u);}
   else if(rec.type==1) {WheelVelocityMeasurement w;w.stamp_ns=rec.h;w.valid=true;w.speed_m_s=rec.v[0];w.raw_max_mps=rec.v[1];w.raw_median_mps=rec.v[2];e=SensorEvent(rec.h,++id,w);}
   else if(rec.type==2){OpticalVelocityMeasurement o;o.stamp_ns=rec.h;o.status_good=true;o.use_x=rec.flags&1;o.use_y=rec.flags&2;o.xy=Eigen::Vector2d(rec.v[0],rec.v[1]);e=SensorEvent(rec.h,++id,o);}
   else if(rec.type==3){LidarPoseMeasurement l;l.stamp_ns=rec.h;l.p_base=V3(rec.v[0],rec.v[1],rec.v[2]);l.R_base=Eigen::Quaterniond(rec.v[6],rec.v[3],rec.v[4],rec.v[5]).normalized().toRotationMatrix();e=SensorEvent(rec.h,++id,l);
       if(mode!="native")e.robust_bound_diagonal={rec.v[7],mode=="finite"?-1.:rec.v[8],rec.v[9]};}
   else return 4;
   auto ret=replay.ingest(e);counts[std::to_string(rec.type)+":"+ret.reason]++;rep+=ret.replayed;total++;
   has=read();
  }
  Estimate a;ImuSample u;
  if(!replay.atAfterEvents(g.h,a,&u)){missing++;continue;}
  auto &x=a.x;V3 p=x.p-x.R*lever;V3 vb=x.R.transpose()*x.v-(u.omega-x.bg).cross(lever);V3 vw=x.R*vb;
  double yaw=std::atan2(x.R(1,0),x.R(0,0)),pitch=std::atan2(-x.R(2,0),std::hypot(x.R(0,0),x.R(1,0))),roll=std::atan2(x.R(2,1),x.R(2,2));
  Eigen::Matrix<double,2,15> J=Eigen::Matrix<double,2,15>::Zero();J.block<2,2>(0,0).setIdentity();J.block<2,3>(0,6)=(x.R*skew(lever)).topRows<2>();
  auto P=J*a.P*J.transpose();
  out<<g.h<<","<<g.r<<","<<p.x()<<","<<p.y()<<","<<p.z()<<","<<yaw<<","<<pitch<<","<<roll<<","<<vb.x()<<","<<vb.y()<<","<<vb.z()<<","<<vw.x()<<","<<vw.y()<<","<<x.bg.z()<<","<<std::sqrt(P(0,0))<<","<<std::sqrt(P(1,1))<<"\n";
 }
 std::cerr<<"events="<<total<<" reprop_steps="<<rep<<" missing_outputs="<<missing<<"\n";
 for(auto &[k,n]:counts)std::cerr<<k<<" "<<n<<"\n";
}
