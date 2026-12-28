#include "eskf_localizer/kalman_filter/imu_propagation.hpp"
#include <Eigen/Geometry>
#include <cmath>
#include <iostream>
using namespace eskf_localizer;
static Vector15 difference(const EskfState& ref, const EskfState& x) {
  Vector15 d;
  d << x.p-ref.p, x.v-ref.v, so3Log(ref.R.transpose()*x.R), x.bg-ref.bg, x.ba-ref.ba;
  return d;
}
int main() {
  double maxf=0,maxg=0,maxj=0;
  for (int trial=0;trial<4;++trial) for(double dt:{0.001,0.005,0.01,0.02}) {
    Estimate initial;
    initial.x.p=Eigen::Vector3d(12.,-3.,2.);
    initial.x.v=Eigen::Vector3d(.12,-.08,.03);
    initial.x.R=so3Exp(Eigen::Vector3d(.12+.03*trial,-.19,.8+.4*trial));
    initial.x.bg=Eigen::Vector3d(.01,-.02,.005);
    initial.x.ba=Eigen::Vector3d(.12,-.08,.04);
    initial.x.stamp_ns=1000000000;
    ImuSample u; u.omega=Eigen::Vector3d(.2,-.1,.3);u.force=Eigen::Vector3d(.5,-.4,9.5);
    ImuNoise noise; Estimate nominal=initial; PropagationMatrices m;
    if(!propagate(nominal,u,dt,noise,nullptr,&m))return 2;
    constexpr double eps=1e-6;
    for(int i=0;i<15;++i) {
      Vector15 d=Vector15::Zero();d(i)=eps;
      Estimate a=initial,b=initial;inject(a.x,d);inject(b.x,-d);
      if(!propagate(a,u,dt,noise)||!propagate(b,u,dt,noise))return 3;
      Vector15 fd=(difference(nominal.x,a.x)-difference(nominal.x,b.x))/(2*eps);
      maxf=std::max(maxf,(fd-m.F.col(i)).cwiseAbs().maxCoeff());
    }
    for(int i=0;i<12;++i) {
      ImuSample ua=u,ub=u; if(i<3){ua.omega(i)+=eps;ub.omega(i)-=eps;}
      else if(i<6){ua.force(i-3)+=eps;ub.force(i-3)-=eps;}
      Estimate a=initial,b=initial;
      if(!propagate(a,ua,dt,noise)||!propagate(b,ub,dt,noise))return 4;
      if(i>=6 && i<9){a.x.bg(i-6)+=eps;b.x.bg(i-6)-=eps;}
      if(i>=9){a.x.ba(i-9)+=eps;b.x.ba(i-9)-=eps;}
      Vector15 fd=(difference(nominal.x,a.x)-difference(nominal.x,b.x))/(2*eps);
      maxg=std::max(maxg,(fd-m.G.col(i)).cwiseAbs().maxCoeff());
    }
    for(Eigen::Vector3d l:{Eigen::Vector3d(1.465,-.172,.353),Eigen::Vector3d(1.465,.172,.0403)}) {
      Eigen::Matrix<double,3,15> j=Eigen::Matrix<double,3,15>::Zero();
      j.block<3,3>(0,0).setIdentity();j.block<3,3>(0,6)=initial.x.R*skew(l);
      for(int i=0;i<15;++i){
        Vector15 d=Vector15::Zero();d(i)=eps;auto a=initial.x,b=initial.x;inject(a,d);inject(b,-d);
        Eigen::Vector3d fd=((a.p-a.R*l)-(b.p-b.R*l))/(2*eps);
        maxj=std::max(maxj,(fd-j.col(i)).cwiseAbs().maxCoeff());
      }
    }
  }
  std::cout<<"max_abs_F "<<maxf<<"\nmax_abs_G "<<maxg<<"\nmax_abs_J_rear "<<maxj<<"\n";
  return maxf<2e-8 && maxg<2e-8 && maxj<2e-8 ? 0:1;
}
