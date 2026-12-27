#pragma once
#include "eskf_localizer/kalman_filter/eskf_state.hpp"
#include <algorithm>
#include <cmath>

namespace eskf_localizer {
// Research-only causal rear-axle odometry. No global position feedback after initialization.
struct LocalMotion {
  Eigen::Vector3d p = Eigen::Vector3d::Zero(), last_v = Eigen::Vector3d::Zero();
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector2d translation = Eigen::Vector2d::Zero();
  double yaw_offset = 0;
  int64_t last = 0;
  bool valid = false;
  static double yaw(const Eigen::Matrix3d& r) { return std::atan2(r(1,0),r(0,0)); }
  static double wrap(double a) { return std::atan2(std::sin(a),std::cos(a)); }
  static Eigen::Matrix2d rot(double a) { return Eigen::Rotation2Dd(a).toRotationMatrix(); }
  Eigen::Isometry3d exactMap(const Eigen::Vector3d& global, const Eigen::Matrix3d& attitude) const {
    Eigen::Isometry3d t=Eigen::Isometry3d::Identity();
    t.linear()=attitude*R.transpose();
    t.translation()=global-t.linear()*p;
    return t;
  }
  // rear position in map, body velocity and bias-corrected angular rate at the same Header.
  bool step(int64_t t, const Eigen::Vector3d& global, const Eigen::Matrix3d& attitude,
            const Eigen::Vector3d& body_v, const Eigen::Vector3d& omega) {
    if (t<=0 || !global.allFinite() || !attitude.allFinite() || !body_v.allFinite() ||
        !omega.allFinite()) { valid=false; return false; }
    if (!last) {
      p=global; R=attitude; last_v=R*body_v; last=t;
      translation.setZero(); yaw_offset=0; return valid=true;
    }
    if (!valid || t<=last || t-last>50000000LL) { valid=false; return false; }
    double dt=(t-last)*1e-9;
    Eigen::Matrix3d next=R*so3Exp(omega*dt);
    Eigen::Vector3d v=next*body_v;
    p+=0.5*dt*(last_v+v); R=next; last_v=v;
    // Exact map<-odom transform is global.xy - Rot(dyaw)*local.xy.
    Eigen::Vector2d current=rot(yaw_offset)*p.head<2>()+translation;
    double exact_yaw=wrap(yaw(attitude)-yaw(R));
    Eigen::Vector2d exact=global.head<2>()-rot(exact_yaw)*p.head<2>();
    double dy=wrap(exact_yaw-yaw_offset);
    yaw_offset=wrap(yaw_offset+std::clamp(dy,-0.1*dt,0.1*dt));
    // Limit displacement of the reference at the current local position.
    Eigen::Vector2d error=global.head<2>()-current;
    if(error.norm()>0.3*dt) error*=0.3*dt/error.norm();
    translation=current+error-rot(yaw_offset)*p.head<2>();
    (void)exact;
    last=t; return true;
  }
  double residual(const Eigen::Vector3d& global) const {
    return (global.head<2>()-rot(yaw_offset)*p.head<2>()-translation).norm();
  }
};
}
