#pragma once
#include "eskf_localizer/kalman_filter/imu_propagation.hpp"
#include "eskf_localizer/kalman_filter/nominal_validity.hpp"

namespace eskf_localizer::directional {
// Lateral rear velocity follows an Ornstein–Uhlenbeck process under rolling
// contact. Longitudinal and vertical motion retain the inertial transition.
constexpr double tau = .30;
constexpr double lateral_std = .05;

inline double rearY(const EskfState& x, const ImuSample& u, const Eigen::Vector3d& l)
{
  return (x.R.transpose()*x.v-(u.omega-x.bg).cross(l)).y();
}
inline EskfState contact(const EskfState& a, EskfState b, const ImuSample& u,
                         const Eigen::Vector3d& l, double h)
{
  const double y0=rearY(a,u,l), y1=rearY(b,u,l);
  const double e=std::exp(-h/tau), d=-std::expm1(-h/tau);
  const double k=tau*d/h;
  // Constant inertial forcing over the interval. Integrate the damped
  // velocity analytically and subtract the undamped trapezoid.
  const double dy=(e-1)*y0+(k-1)*(y1-y0);
  const double dp=(tau*d-h)*y0+(tau*(1-k)-.5*h)*(y1-y0);
  b.p+=a.R*so3Exp(so3Log(a.R.transpose()*b.R)*.5)*Eigen::Vector3d::UnitY()*dp;
  b.v+=b.R.col(1)*dy;
  return b;
}
inline Vector15 difference(const EskfState& a,const EskfState& b)
{
  Vector15 d;
  d<<a.p-b.p,a.v-b.v,so3Log(b.R.transpose()*a.R),a.bg-b.bg,a.ba-b.ba;
  return d;
}
inline bool predict(Estimate& x,const ImuSample& u,double h,const ImuNoise& n,
                    const Eigen::Vector3d& l,PropagationMatrices& m,Matrix15& extra)
{
  Estimate base=x;
  PropagationMatrices native;
  if(!l.allFinite() || !propagate(base,u,h,n,nullptr,&native)) return false;
  const auto z=contact(x.x,base.x,u,l,h);
  // Differentiate the contact map with respect to its two state arguments
  // and the directly used held angular rate. Chain through native F and G.
  constexpr double eps=1e-6;
  Matrix15 A,B;
  for(int j=0;j<15;++j){
    Vector15 d=Vector15::Zero();d[j]=eps;
    auto a=x.x,b=x.x;inject(a,d);inject(b,-d);
    A.col(j)=(difference(contact(a,base.x,u,l,h),z)-difference(contact(b,base.x,u,l,h),z))/(2*eps);
    a=base.x;b=base.x;inject(a,d);inject(b,-d);
    B.col(j)=(difference(contact(x.x,a,u,l,h),z)-difference(contact(x.x,b,u,l,h),z))/(2*eps);
  }
  Eigen::Matrix<double,15,3> D;
  for(int j=0;j<3;++j){
    auto a=u,b=u;a.omega[j]+=eps;b.omega[j]-=eps;
    D.col(j)=(difference(contact(x.x,base.x,a,l,h),z)-difference(contact(x.x,base.x,b,l,h),z))/(2*eps);
  }
  m.F=A+B*native.F;
  m.G=B*native.G;
  m.G.leftCols<3>()+=D;
  m.Q=native.Q;
  const double d=-std::expm1(-h/tau), d2=-std::expm1(-2*h/tau);
  const double qvv=lateral_std*lateral_std*d2;
  const double qpv=lateral_std*lateral_std*tau*d*d;
  const double qpp=2*lateral_std*lateral_std*tau*(h-2*tau*d+.5*tau*d2);
  Vector15 p=Vector15::Zero(),v=Vector15::Zero();
  p.head<3>()=(x.x.R*so3Exp(so3Log(x.x.R.transpose()*z.R)*.5)).col(1);
  v.segment<3>(3)=z.R.col(1);
  extra=qpp*p*p.transpose()+qpv*(p*v.transpose()+v*p.transpose())+qvv*v*v.transpose();
  Estimate next;next.x=z;
  next.P=m.F*x.P*m.F.transpose()+m.G*m.Q*m.G.transpose()+extra;
  next.P=(.5*(next.P+next.P.transpose())).eval();
  if(!validNominal(next.x)||!next.P.allFinite())return false;
  x=next;return true;
}
} // namespace eskf_localizer::directional
