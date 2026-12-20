#include "eskf_localizer/estimation/output_predictor.hpp"
#include <cmath>
#include <iostream>
using namespace eskf_localizer;
int main(){
  for(auto mode:{OutputPredictor::FeedbackMode::IndependentFirstOrder,OutputPredictor::FeedbackMode::CoupledCritical}){
    ImuNoise n; OutputPredictor o(n,.020,mode); Estimate t,y;
    ImuSample h,held; t.x.stamp_ns=h.stamp_ns=1000000000;h.force=-n.gravity_map_m_s2;t.x.v.x()=40;
    o.reset(t,h);
    double peak_v=0,peak_diff_v=0,overshoot=0,last=0; int recovery=-1;
    for(int j=1;j<=100;j++){
      if(!propagate(t,h,.005,n))return 1;
      h.stamp_ns=t.x.stamp_ns;
      if(j==1)t.x.p.y()+=.1;
      if(!o.advance(h,t)||!o.at(h.stamp_ns,y,held))return 2;
      peak_v=std::max(peak_v,std::abs(y.x.v.y()));peak_diff_v=std::max(peak_diff_v,std::abs((y.x.p.y()-last)/.005));
      overshoot=std::max(overshoot,y.x.p.y()-.1);last=y.x.p.y();
      if(recovery<0&&std::abs(y.x.p.y()-.1)<=.005)recovery=j*5;
    }
    std::cout<<(mode==OutputPredictor::FeedbackMode::CoupledCritical?"D20":"C20")<<" peak_vy_mps "<<peak_v<<" peak_finite_diff_vy_mps "<<peak_diff_v<<" overshoot_mm "<<overshoot*1e3<<" first_95pct_ms "<<recovery<<'\n';
  }
}
