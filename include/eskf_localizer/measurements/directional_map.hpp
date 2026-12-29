#pragma once
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
namespace eskf_localizer {
// A replay-owned map information policy, not a physical motion lock.
// Never fabricates a speed/pose observation. Evidence is from physical events
// already in the replay prefix; no receipt-time or future-state dependence.
struct DirectionalMapGate {
  using Time=int64_t;
  struct Force {Time t; double y;};
  struct Scan {Time t; Eigen::Vector2d p; double yaw;};
  std::deque<Force> force;
  std::deque<Scan> scans;
  Time wheel=0, side=0, ready=0, imu=0, last_map=0, last_projected=0;
  double wheel_max=std::numeric_limits<double>::infinity(), speed=0., vy=0., dist=0.;
  bool tapered=false;
  // A consistent multi-scan Doppler fit supports a repeated horizontal view.
  // Expiring this ticket never extends velocity ownership or creates an update.
  Time radar_support=0;
  bool horizontal=false;
  void observeRadar(Time t, double lateral, bool strong) {
    observeSide(t, lateral);
    if (strong) radar_support=t;
  }
  bool repeatedHorizontalView(Time t) const {
    // At 0.35 m/s the footprint moves < 2 cm per 20 Hz scan. Check
    // individual wheels as well as signed axle speed (reverse included).
    return fresh(t,wheel,100000000) && speed<.35 && wheel_max<.45 &&
           fresh(t,imu,25000000) && fresh(t,radar_support,300000000) &&
           fresh(t,side,300000000) && std::abs(vy)<.06 &&
           !scans.empty() && fresh(t,scans.back().t,200000000);
  }
  static bool fresh(Time t,Time h,Time age){return h>0 && t>=h && t-h<=age;}
  void observeWheel(Time t,double vx,double raw_max){
    wheel=t;speed=std::abs(vx);wheel_max=raw_max;
    if(!std::isfinite(raw_max)||raw_max>=.15||speed>=.1) ready=0;
  }
  void observeSide(Time t,double value) {
    side=t;vy=value;
    if(!std::isfinite(vy)||std::abs(vy)>=.02) ready=0;
  }
  // Valid IMU evidence and independent rolling/side-velocity support. A
  // missing side observation alone is not evidence of lateral standstill.
  void tick(Time t,const Eigen::Vector3d& w,const Eigen::Vector3d& a,
            double g,bool rolling){
    if(!fresh(t,imu,25000000)) {ready=0;force.clear();}
    imu=t;force.push_back({t,a.y()});
    while(!force.empty() && force.front().t<t-250000000)force.pop_front();
    double lo=a.y(),hi=a.y();
    for(const auto& q:force){lo=std::min(lo,q.y);hi=std::max(hi,q.y);}
    const bool side_ok=fresh(t,side,100000000)?std::isfinite(vy)&&std::abs(vy)<.02:rolling;
    const bool good=fresh(t,wheel,100000000)&&std::isfinite(wheel_max)&&wheel_max<.15&&speed<.1
      && w.allFinite()&&a.allFinite()&&w.norm()<.09&&std::abs(a.norm()-g)<.25
      && hi-lo<.08&&side_ok;
    if(!good)ready=0;else if(!ready)ready=t;
  }
  // Previous accepted map observation is only a motion veto/axis reference.
  // Current raw map observation cannot establish its own qualification.
  bool qualified(Time t)const{
    if(!ready||t-ready<250000000||!fresh(t,imu,50000000)||!fresh(t,wheel,100000000)
       ||!std::isfinite(wheel_max)||wheel_max>=.15||speed>=.1
       ||scans.empty()||!fresh(t,scans.back().t,200000000))return false;
    const Scan* old=nullptr;
    for(const auto& q:scans) if(q.t<=t-500000000)old=&q;
    return old&&scans.back().t-old->t>=200000000&&
        (scans.back().p-old->p).norm()<=.12;
  }
  double factor(Time t){
    if(last_map && t>last_map && fresh(t,wheel,100000000) && std::isfinite(speed)) dist+=speed*(t-last_map)*1e-9;
    last_map=t;
    if (repeatedHorizontalView(t)) {
      horizontal=true;
      last_projected=t;
      dist=0.;
      tapered=true;
      return 0.;
    }
    if(!horizontal && qualified(t)){last_projected=t;dist=0.;tapered=true;return 0.;}
    if(!tapered)return 1.;
    const double f=std::clamp(1.-std::exp(-std::max(dist/.30,(t-last_projected)*1e-9)),.01,1.);
    if(f>=.99){tapered=false;horizontal=false;return 1.;}
    // Start with zero information slope. A linear information ramp can
    // apply the accumulated position residual before the car has moved.
    return horizontal ? f*f*f*f : f;
  }
  void observeScan(Time t,const Eigen::Vector2d& p,double yaw){
    if(!p.allFinite()||!std::isfinite(yaw))return;
    scans.push_back({t,p,yaw});
    while(scans.size()>1&&scans[1].t<t-600000000)scans.pop_front();
  }
  void rejectScan(){ready=0;scans.clear();radar_support=0;}
};
}
