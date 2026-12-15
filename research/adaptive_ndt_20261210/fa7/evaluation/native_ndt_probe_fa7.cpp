// Research-only probe using the exact installed PCL-OMP NDT DIRECT7 implementation.
#include <pclomp/ndt_omp.h>
#include <pclomp/ndt_omp_impl.hpp>
#include <pclomp/voxel_grid_covariance_omp_impl.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl/common/transforms.h>
#include <Eigen/Geometry>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <array>
#include <unordered_map>
#include <vector>

using Point=pcl::PointXYZI; using Cloud=pcl::PointCloud<Point>;
using V6=Eigen::Matrix<double,6,1>; using M6=Eigen::Matrix<double,6,6>;
class Native final: public pclomp::NormalDistributionsTransform<Point,Point> {
 public:
  using Base=pclomp::NormalDistributionsTransform<Point,Point>;
  using Base::target_cells_; using Base::gauss_d1_; using Base::gauss_d2_; using Base::computeDerivatives;
  struct Pair{Eigen::Vector3d mean;double q;double response;int map_points;std::array<int,3> key;};
  Native(){setNumThreads(4);setNeighborhoodSearchMethod(pclomp::DIRECT7);setResolution(1.5f);setStepSize(.2);setTransformationEpsilon(.01);setMaximumIterations(35);}
  double eval(const Cloud::Ptr& src,const Eigen::Matrix4f&T,V6&g,M6&H){setInputSource(src);Cloud x;pcl::transformPointCloud(*src,x,T);const auto a=T.block<3,3>(0,0).eulerAngles(0,1,2);V6 p;p<<T(0,3),T(1,3),T(2,3),a[0],a[1],a[2];g.setZero();H.setZero();return computeDerivatives(g,H,x,p,true);}
  const auto& leaves(){return target_cells_.getLeaves();}
  std::array<int,3> leafKey(size_t idx){const auto center=target_cells_.getLeafCenter(idx);return {{static_cast<int>(std::floor(center[0]/1.5)),static_cast<int>(std::floor(center[1]/1.5)),static_cast<int>(std::floor(center[2]/1.5))}};}
  void indexLeafKeys(){leaf_key_.clear();for(const auto&kv:target_cells_.getLeaves())leaf_key_[static_cast<const void*>(&kv.second)]=leafKey(kv.first);}
  int pointSupport(const Point&p,double&response,Eigen::Vector3d&grad,std::vector<Pair>&pairs)const{std::vector<TargetGridLeafConstPtr> cells;target_cells_.getNeighborhoodAtPoint7(p,cells);response=0;grad.setZero();pairs.clear();for(const auto*c:cells){const Eigen::Vector3d d(Eigen::Vector3d(p.x,p.y,p.z)-c->getMean());const Eigen::Vector3d b=c->getInverseCov()*d;const double q=d.dot(b);const double r=-gauss_d1_*std::exp(-.5*gauss_d2_*q);response+=r;grad+=gauss_d2_*r*b;pairs.push_back({c->getMean(),q,r,c->getPointCount(),leaf_key_.at(static_cast<const void*>(c))});}return static_cast<int>(cells.size());}
 private:
  std::unordered_map<const void*,std::array<int,3>> leaf_key_;
};
static void vec3(std::ostream&o,const Eigen::Vector3d&v){o<<'['<<v[0]<<','<<v[1]<<','<<v[2]<<']';}
int main(int argc,char**argv){
 if(argc!=12&&argc!=13){std::cerr<<"usage: native_ndt_probe map.pcd source.pcd output.json tx ty tz qx qy qz qw frame [summary]\n";return 2;}const bool summary_only=argc==13&&std::string(argv[12])=="summary";
 Cloud::Ptr target(new Cloud),source(new Cloud);if(pcl::io::loadPCDFile<Point>(argv[1],*target)<0||pcl::io::loadPCDFile<Point>(argv[2],*source)<0)return 3;
 Eigen::Quaternionf q(std::stof(argv[10]),std::stof(argv[7]),std::stof(argv[8]),std::stof(argv[9]));q.normalize();Eigen::Matrix4f seed=Eigen::Matrix4f::Identity();seed.block<3,3>(0,0)=q.toRotationMatrix();seed(0,3)=std::stof(argv[4]);seed(1,3)=std::stof(argv[5]);seed(2,3)=std::stof(argv[6]);
 Native n;n.setInputTarget(target);n.indexLeafKeys();n.setInputSource(source);Cloud aligned;n.align(aligned,seed);const Eigen::Matrix4f T=n.getFinalTransformation();V6 g;M6 H;const double score=n.eval(source,T,g,H);
 Cloud transformed;pcl::transformPointCloud(*source,transformed,T);size_t covered=0,pairs=0;double respSum=0;std::vector<double> per_resp(source->size());std::vector<Eigen::Vector3d> per_grad(source->size(),Eigen::Vector3d::Zero());std::vector<int> per_n(source->size());std::vector<std::vector<Native::Pair>> per_pairs(source->size());
 std::ofstream out(argv[3]);if(!out)return 4;out<<std::setprecision(17);
 for(size_t i=0;i<source->size();++i){const auto&x=transformed[i];per_n[i]=n.pointSupport(x,per_resp[i],per_grad[i],per_pairs[i]);if(per_n[i]>0)++covered;pairs+=per_n[i];respSum+=per_resp[i];}
 Eigen::Vector3d centroid=Eigen::Vector3d::Zero();for(const auto&p:*source)centroid+=Eigen::Vector3d(p.x,p.y,p.z);centroid/=std::max<size_t>(1,source->size());double rms2=0;for(const auto&p:*source)rms2+=(Eigen::Vector3d(p.x,p.y,p.z)-centroid).squaredNorm();const double lever=std::sqrt(rms2/std::max<size_t>(1,source->size()));
 Eigen::Quaternionf qf(T.block<3,3>(0,0));
 out<<"{\"frame\":"<<argv[11]<<",\"source_n\":"<<source->size()<<",\"target_n\":"<<target->size()<<",\"native_cells\":"<<n.leaves().size()<<",\"converged\":"<<(n.hasConverged()?"true":"false")<<",\"iterations\":"<<n.getFinalNumIteration()<<",\"fitness\":"<<n.getFitnessScore()<<",\"score\":"<<score<<",\"gauss_d1\":"<<n.gauss_d1_<<",\"gauss_d2\":"<<n.gauss_d2_<<",\"seed_pose\":{\"xyz\":["<<seed(0,3)<<','<<seed(1,3)<<','<<seed(2,3)<<"],\"qxyzw\":["<<q.x()<<','<<q.y()<<','<<q.z()<<','<<q.w()<<"]},\"native_pose\":{\"xyz\":["<<T(0,3)<<','<<T(1,3)<<','<<T(2,3)<<"],\"qxyzw\":["<<qf.x()<<','<<qf.y()<<','<<qf.z()<<','<<qf.w()<<"]},\"rms_lever_arm_m\":"<<lever<<",\"support\":{\"covered_points\":"<<covered<<",\"coverage_fraction\":"<<double(covered)/source->size()<<",\"pairs\":"<<pairs<<",\"mean_pairs_per_source\":"<<double(pairs)/source->size()<<",\"mean_native_response_over_all_source\":"<<respSum/source->size()<<",\"gradient_native_coordinates\":[";for(int i=0;i<6;++i)out<<(i?",":"")<<g[i];out<<"],\"hessian_native_coordinates_row_major\":[";for(int i=0;i<6;++i)for(int j=0;j<6;++j)out<<((i||j)?",":"")<<H(i,j);out<<"]},\"gaussian_cells\":[";
 if(!summary_only){bool first=true;for(const auto&kv:n.leaves()){const auto&c=kv.second;if(c.getPointCount()<6)continue;const auto m=c.getMean();const auto C=c.getCov();const auto I=c.getInverseCov();const auto e=c.getEvals();const auto key=n.leafKey(kv.first);if(!first)out<<',';first=false;out<<"{\"key\":["<<key[0]<<','<<key[1]<<','<<key[2]<<"],\"leaf_index\":"<<kv.first<<",\"mean\":";vec3(out,m);out<<",\"point_count\":"<<c.getPointCount()<<",\"eigenvalues_regularized\":["<<e[0]<<','<<e[1]<<','<<e[2]<<"],\"covariance_row_major\":[";for(int i=0;i<3;++i)for(int j=0;j<3;++j)out<<((i||j)?",":"")<<C(i,j);out<<"],\"inverse_covariance_row_major\":[";for(int i=0;i<3;++i)for(int j=0;j<3;++j)out<<((i||j)?",":"")<<I(i,j);out<<"]}";}}
 out<<"],\"point_support\":[";
 if(!summary_only){for(size_t i=0;i<source->size();++i){if(i)out<<',';const auto&p=(*source)[i];const auto&x=transformed[i];out<<"{\"i\":"<<i<<",\"source\":["<<p.x<<','<<p.y<<','<<p.z<<"],\"world\":["<<x.x<<','<<x.y<<','<<x.z<<"],\"direct7_count\":"<<per_n[i]<<",\"response_sum\":"<<per_resp[i]<<",\"translation_gradient\":";vec3(out,per_grad[i]);out<<",\"associations\":[";for(size_t j=0;j<per_pairs[i].size();++j){if(j)out<<',';const auto&a=per_pairs[i][j];out<<"{\"key\":["<<a.key[0]<<','<<a.key[1]<<','<<a.key[2]<<"],\"mean\":";vec3(out,a.mean);out<<",\"mahalanobis_q\":"<<a.q<<",\"response\":"<<a.response<<",\"map_points\":"<<a.map_points<<"}";}out<<"]}";}}
 out<<"]}\n";
 std::cerr<<"frame="<<argv[11]<<" converged="<<n.hasConverged()<<" iterations="<<n.getFinalNumIteration()<<" coverage="<<double(covered)/source->size()<<" pairs="<<pairs<<" score="<<score<<"\n";return out?0:5;
}
