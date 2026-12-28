#include <Eigen/LU>
#include <iostream>
#include <iomanip>
#include "eskf_localizer/estimation/delayed_replay.hpp"
#include "eskf_localizer/kalman_filter/covariance.hpp"
using namespace eskf_localizer;
int main(){
 constexpr int64_t t0=1000000000,dt=10000000;
 std::cout<<std::setprecision(12)<<"slip_mps,optical_available,model,truth_lateral_m,estimated_lateral_m,active_frames,accepted_vy,first_exit_s,max_step_error_mm\n";
 std::cerr<<std::setprecision(14)<<"speed,available,mode,i,ay,truth,vy,imu_y,imu_vy,wheel_y,wheel_vy,prior_Pyv,R,r,Kp,Kv,Kroll,Kbgz,Kbay,post_y,post_vy,roll,bgz,bay,Pvv,active\n";
 for(double v:{.05,.15,.5})for(bool available:{false,true})for(bool mode:{false,true}){
  Estimate e;e.x.stamp_ns=t0;e.x.v={1.,0.,0.};e.P=initialCovariance();
  ImuSample u;u.stamp_ns=t0;u.force={0.,0.,9.80665};
  DelayedReplay replay(e,u,{},Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),Eigen::Matrix3d::Identity());
  if(mode)replay.configureRearModel(DelayedReplay::RearModel::DirectionalContact);
  size_t count=0,accepted=0;double exit=-1.,truth=0.,prev_est=0.,prev_v=0.,maxstep=0.;
  for(int i=1;i<=250;++i){
   // Physical truth is a 0.2 s linear side-speed ramp, then 1 s of constant side velocity.
   // The pre-window qualifies on genuine straight-line motion.
   double t=i*.01;
   double vy=v*std::clamp((t-.5)/1.,0.,1.);
   truth+=(prev_v+vy)*.005;
   u.stamp_ns=t0+i*dt;u.force={0.,(t>=.5&&t<1.5)?v/1.:0.,9.80665};
   if(!replay.ingest({u.stamp_ns,uint64_t(3*i),u}).accepted)return 2;
   auto a=replay.current();
   WheelVelocityMeasurement w{1.,.01,u.stamp_ns,true};
   if(!replay.ingest({u.stamp_ns,uint64_t(3*i+1),w}).accepted)return 3;
   auto b=replay.current();
   std::cerr<<v<<","<<available<<","<<mode<<","<<i<<","<<u.force.y()<<","<<truth<<","<<vy<<","<<a.x.p.y()<<","<<a.x.v.y()<<","<<b.x.p.y()<<","<<b.x.v.y()<<","<<b.P(1,4);
   if(available){
    OpticalVelocityMeasurement o;o.stamp_ns=u.stamp_ns;o.xy={1.,vy};o.use_x=false;o.use_y=true;o.status_good=true;
    ObservationUpdateTrace tr;
    auto res=replay.ingest({u.stamp_ns,uint64_t(3*i+2),o},&tr);
    auto& h=tr.observation.H;
    auto K=(b.P*h.transpose()*(h*b.P*h.transpose()+tr.observation.R).inverse()).eval();
    std::cerr<<","<<tr.observation.R(0,0)<<","<<tr.observation.residual(0);
    for(int j:{1,4,6,11,13})std::cerr<<","<<K(j,0);
    if(!res.accepted)return 4;
    if(i>50&&res.update.accepted)++accepted;
   }
   else std::cerr<<",,,,,,,";
   auto c=replay.current();
   std::cerr<<","<<c.x.p.y()<<","<<c.x.v.y()<<","<<so3Log(c.x.R).x()<<","<<c.x.bg.z()<<","<<c.x.ba.y()<<","<<c.P(4,4)<<","<<replay.rearStatus().directionalActive(u.stamp_ns)<<"\n";
   const double est=replay.current().x.p.y();
   if(i>50){
    bool a=replay.rearStatus().directionalActive(u.stamp_ns);
    count+=a;if(!a&&exit<0.)exit=t;
    maxstep=std::max(maxstep,std::abs(est-prev_est-(prev_v+vy)*.005)*1000);
   }
   prev_est=est;prev_v=vy;
  }
  std::cout<<v<<","<<available<<","<<(mode?"directional":"native")<<","<<truth<<","<<replay.current().x.p.y()<<","<<count<<","<<accepted<<","<<exit<<","<<maxstep<<"\n";
 }
}
