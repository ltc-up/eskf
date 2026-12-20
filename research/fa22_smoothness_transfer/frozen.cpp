#include "eskf_localizer/estimation/delayed_replay.hpp"
#include <fstream>
#include <iostream>
#include <iomanip>
#include <memory>
using namespace eskf_localizer;
using namespace Eigen;
using namespace std;
int main(int argc,char** argv){
 if(argc!=2)return 1;
 ifstream in(argv[1]); Estimate e; ImuSample h; Quaterniond q;
 auto vec=[&](auto &a){for(int j=0;j<a.size();j++)in>>a(j);};
 in>>e.x.stamp_ns;vec(e.x.p);vec(e.x.v);vec(q.coeffs());e.x.R=q.normalized().toRotationMatrix();
 vec(e.x.bg);vec(e.x.ba);h.stamp_ns=e.x.stamp_ns;vec(h.omega);vec(h.force);vec(e.P);
 const Vector3d arm(1.465,.172,.0403);
 auto make=[&](){return make_unique<DelayedReplay>(e,h,ImuNoise{},arm,Vector3d::Zero(),Vector3d(1.601,-.172,.1487),Matrix3d::Identity());};
 auto a=make(), k=make();
 const double beta=.0056;
 ofstream o("frozen.tsv");o<<setprecision(17);
 o<<"t_ns,ref_px,ref_py,ref_vx,ref_vy,ref_yaw,arm_px,arm_py,arm_vx,arm_vy,arm_yaw,ref_body_vx,arm_body_vx\n";
 string ty; int64_t t,id;long f,rr; long n=0,fail_a=0,fail_k=0,d_a=0,d_k=0,rr_a=0,changed=0;
 int64_t slotold=0;
 double mp=0,mv=0;
 Vector3d p,v;
 while(in>>ty>>t>>id>>rr>>f){
  if(t>1763206336800000000LL)break;
  vec(p);vec(v); EventData data;
  if(ty=="IMU"){ImuSample x; x.stamp_ns=t;vec(x.omega);vec(x.force);data=x;}
  else if(ty=="LIDAR"){LidarPoseMeasurement x;x.stamp_ns=t;vec(x.p_base);vec(q.coeffs());x.R_base=q.normalized().toRotationMatrix();x.observation_id=t;data=x;}
  else if(ty=="WHEEL"){WheelVelocityMeasurement x;x.stamp_ns=t;in>>x.speed_m_s>>x.variance;x.valid=true;data=x;}
  else if(ty=="KISTLER"){OpticalVelocityMeasurement x;x.stamp_ns=t;vec(x.xy);x.status_good=true;double y;in>>x.variance>>y>>x.use_x>>x.use_y;data=x;}
  else return 7;
  auto ra=a->ingest(SensorEvent(t,id,data)); const auto& as=a->current().x;
  mp=max(mp,(as.p-p).norm());mv=max(mv,(as.v-v).norm());d_a+=ra.update.accepted!=f;rr_a+=ra.replayed!=rr;fail_a+=!ra.accepted;
  if(auto* m=get_if<OpticalVelocityMeasurement>(&data);m && m->use_x){m->xy.x()*=1+beta;changed++;}
  auto rk=k->ingest(SensorEvent(t,id,data));fail_k+=!rk.accepted;d_k+=ra.update.accepted!=rk.update.accepted;n++;
  const auto &ks=k->current().x;
  if(ty!="IMU"||as.stamp_ns!=ks.stamp_ns||as.stamp_ns<=slotold)continue;
  slotold=as.stamp_ns;o<<slotold;
  auto emit=[&](const EskfState& x,const ImuSample& held){
    const Vector3d p=x.p-x.R*arm, v=x.v-x.R*((held.omega-x.bg).cross(arm));
    o<<","<<p.x()<<","<<p.y()<<","<<v.x()<<","<<v.y()<<","<<atan2(x.R(1,0),x.R(0,0));
    return (x.R.transpose()*v).x();
  };
  double avel=emit(as,a->currentImu()),kvel=emit(ks,k->currentImu()); o<<","<<avel<<","<<kvel<<"\n";
 }
 cout<<"n "<<n<<" baseline_max_p "<<mp<<" baseline_max_v "<<mv<<" baseline_gate_diff "<<d_a<<" baseline_replay_diff "<<rr_a<<" baseline_fail "<<fail_a<<" candidate_fail "<<fail_k<<" candidate_gate_diff "<<d_k<<" changed_vx "<<changed<<endl;
 return n>400000&&mp<5e-9&&mv<5e-9&&!d_a&&!rr_a&&!fail_a&&!fail_k?0:2;
}

