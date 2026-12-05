#include "eskf_lidar/point_plane.hpp"
#include <Eigen/Eigenvalues>
#include <Eigen/Cholesky>
#include <cmath>
#include <stdexcept>
namespace eskf_lidar {
bool fitPlane(const Cloud& points,double distance,double ratio,Plane& out) {
  if (points.size()<5 || !std::isfinite(distance) || distance<=0 || !std::isfinite(ratio) || ratio<=0 || ratio>=1) return false;
  Eigen::Vector3d mean=Eigen::Vector3d::Zero();
  for (const auto& p:points) {if(!p.allFinite())return false;mean+=p;}
  mean/=points.size(); Eigen::Matrix3d cov=Eigen::Matrix3d::Zero();
  for (const auto& p:points) {Eigen::Vector3d d=p-mean;cov.noalias()+=d*d.transpose();}
  cov/=points.size(); Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
  if (eig.info()!=Eigen::Success || eig.eigenvalues()[1]<1e-10 ||
      eig.eigenvalues()[0]>ratio*eig.eigenvalues()[1]) return false;
  Plane plane;plane.normal=eig.eigenvectors().col(0);plane.offset=-plane.normal.dot(mean);
  for (const auto& p:points) if(std::abs(plane.normal.dot(p)+plane.offset)>distance)return false;
  out=plane;return true;
}
Row linearize(const EskfState& x,const Eigen::Vector3d& q,const Eigen::Isometry3d& ext,const Plane& plane) {
  validateSeed(ext);
  if (!q.allFinite() || !x.p.allFinite() || !x.R.allFinite() || !plane.normal.allFinite() ||
      !std::isfinite(plane.offset) || std::abs(plane.normal.norm()-1)>1e-6) throw std::invalid_argument("INVALID_POINT_PLANE");
  const Eigen::Vector3d v=ext*q;
  Row row; row.residual_m=plane.normal.dot(x.p+x.R*v)+plane.offset;
  row.J.block<1,3>(0,0)=plane.normal.transpose();
  row.J.block<1,3>(0,6)=-plane.normal.transpose()*x.R*eskf_localizer::skew(v);
  return row;
}
void Information::add(const Row& r,double variance) {
  if (!std::isfinite(variance) || variance<=0 || !std::isfinite(r.residual_m) || !r.J.allFinite())
    throw std::invalid_argument("INVALID_RESIDUAL_NOISE");
  H.noalias()+=r.J.transpose()*r.J/variance;b.noalias()+=r.J.transpose()*r.residual_m/variance;
  cost+=0.5*r.residual_m*r.residual_m/variance;++rows;
}
IterationResult iterate(const eskf_localizer::Estimate& prior,
 const std::function<Information(const EskfState&)>& model,int max_iterations,double tol) {
  IterationResult result;result.posterior=prior;
  try {
    if (max_iterations<1 || !std::isfinite(tol) || tol<=0 || !prior.P.allFinite() ||
        !prior.P.isApprox(prior.P.transpose(),1e-10)) throw std::invalid_argument("INVALID_PRIOR_OR_CONFIG");
    Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();pose.linear()=prior.x.R;pose.translation()=prior.x.p;validateSeed(pose);
    if(!prior.x.v.allFinite() || !prior.x.bg.allFinite() || !prior.x.ba.allFinite())throw std::invalid_argument("NONFINITE_PRIOR");
    const auto valid_info=[](const Information& i){
      if(i.rows==0 || !i.H.allFinite() || !i.b.allFinite() || !std::isfinite(i.cost) ||
          !i.H.isApprox(i.H.transpose(),1e-10))return false;
      Eigen::SelfAdjointEigenSolver<Matrix15> eig(i.H);
      return eig.info()==Eigen::Success && eig.eigenvalues().minCoeff()>=-1e-10;
    };
    Eigen::LLT<Matrix15> prior_llt(prior.P);
    if(prior_llt.info()!=Eigen::Success)throw std::invalid_argument("PRIOR_NOT_SPD");
    const Matrix15 pinv=prior_llt.solve(Matrix15::Identity());
    Vector15 delta=Vector15::Zero(); Matrix15 local=Matrix15::Identity();
    bool converged=false;
    for(int i=0;i<max_iterations;++i) {
      EskfState x=prior.x;eskf_localizer::inject(x,delta);
      auto info=model(x);
      if (!valid_info(info))throw std::invalid_argument("INVALID_INFORMATION");
      local.setIdentity(); local.block<3,3>(6,6)=eskf_localizer::rightJacobian(delta.segment<3>(6));
      Matrix15 A=pinv+local.transpose()*info.H*local;
      Eigen::LLT<Matrix15> solve(A);
      if (solve.info()!=Eigen::Success)throw std::runtime_error("POSTERIOR_NOT_SPD");
      Vector15 step=solve.solve(-pinv*delta-local.transpose()*info.b);
      if (!step.allFinite())throw std::runtime_error("NONFINITE_STEP");
      delta+=step; result.iterations=i+1;
      if (step.norm()<tol) {converged=true;break;}
    }
    if(!converged) {result.reason="MAX_ITERATIONS";return result;}
    EskfState final=prior.x;eskf_localizer::inject(final,delta);
    auto info=model(final); // final covariance uses final linearization, once
    if(!valid_info(info))throw std::runtime_error("FINAL_INFORMATION_INVALID");
    local.setIdentity();local.block<3,3>(6,6)=eskf_localizer::rightJacobian(delta.segment<3>(6));
    Matrix15 A=pinv+local.transpose()*info.H*local;
    Eigen::LLT<Matrix15> solve(A);
    if(solve.info()!=Eigen::Success || info.rows==0)throw std::runtime_error("FINAL_INFORMATION_INVALID");
    result.posterior.x=final;
    result.posterior.P=local*solve.solve(Matrix15::Identity())*local.transpose();
    result.posterior.P=(result.posterior.P+result.posterior.P.transpose()).eval()*0.5;
    result.valid=result.posterior.P.allFinite();result.reason=result.valid?"CONVERGED":"NONFINITE_POSTERIOR";
  } catch (const std::exception& e) {result.reason=e.what();}
  return result;
}
bool ScanTransaction::commit(eskf_localizer::Estimate& live,const IterationResult& update,uint64_t& revision, ScanFusionReceipt& receipt) {
  if(receipt.route!=ScanFusionRoute::PointPlane || header.stamp_ns<=receipt.last_stamp_ns ||
     (receipt.last_stamp_ns>0 && header.observation_id==receipt.last_observation_id))return false;
  if(consumed || !update.valid || revision!=prior_revision || header.stamp_ns!=live.x.stamp_ns ||
     update.posterior.x.stamp_ns!=header.stamp_ns || header.frame_id.empty())return false;
  live=update.posterior;consumed=true;++revision;
  receipt.last_stamp_ns=header.stamp_ns;receipt.last_observation_id=header.observation_id;return true;
}
}  // namespace eskf_lidar
