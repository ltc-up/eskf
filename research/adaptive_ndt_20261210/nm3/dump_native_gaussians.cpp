// NM3 research-only exact native NDT-OMP Gaussian exporter and fixed-seed score probe.
#include <pclomp/ndt_omp.h>
#include <pclomp/ndt_omp_impl.hpp>
#include <pclomp/voxel_grid_covariance_omp_impl.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl/common/transforms.h>
#include <Eigen/Geometry>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <cmath>
#include <cstdint>
using P=pcl::PointXYZI;using Cloud=pcl::PointCloud<P>;using V6=Eigen::Matrix<double,6,1>;using M6=Eigen::Matrix<double,6,6>;
struct Native: pclomp::NormalDistributionsTransform<P,P>{
  using pclomp::NormalDistributionsTransform<P,P>::target_cells_;
  using pclomp::NormalDistributionsTransform<P,P>::computeDerivatives;
  using pclomp::NormalDistributionsTransform<P,P>::gauss_d1_;
  using pclomp::NormalDistributionsTransform<P,P>::gauss_d2_;
  double score(const Cloud::Ptr& source,const Eigen::Matrix4f& T,V6& g){
    setInputSource(source);Cloud x;pcl::transformPointCloud(*source,x,T);
    Eigen::Vector3f a=T.block<3,3>(0,0).eulerAngles(0,1,2);
    V6 p;p<<T(0,3),T(1,3),T(2,3),a.x(),a.y(),a.z();M6 h;g.setZero();h.setZero();return computeDerivatives(g,h,x,p,true);
  }
};
int main(int argc,char**argv){
 if(argc!=11){std::cerr<<"usage: dump map.pcd source.pcd output.bin x y z qx qy qz qw\n";return 2;}
 Cloud::Ptr target(new Cloud),source(new Cloud);
 if(pcl::io::loadPCDFile<P>(argv[1],*target)<0||pcl::io::loadPCDFile<P>(argv[2],*source)<0)return 3;
 Native n;n.setNumThreads(1);n.setNeighborhoodSearchMethod(pclomp::DIRECT7);n.setResolution(1.5);n.setStepSize(.2);n.setTransformationEpsilon(.01);n.setMaximumIterations(35);n.setInputTarget(target);
 std::ofstream out(argv[3],std::ios::binary);if(!out)return 4;
 const auto& leaves=n.target_cells_.getLeaves();uint64_t count=0;for(auto& kv:leaves)if(kv.second.getPointCount()>=6)count++;
 out.write(reinterpret_cast<const char*>(&count),sizeof(count));int failkey=0;
 for(auto& kv:leaves){const auto& c=kv.second;if(c.getPointCount()<6)continue;
   auto mean=c.getMean();auto cov=c.getCov();int32_t k[4]={(int32_t)std::floor(mean.x()/1.5),(int32_t)std::floor(mean.y()/1.5),(int32_t)std::floor(mean.z()/1.5),(int32_t)c.getPointCount()};
   P q;q.x=mean.x();q.y=mean.y();q.z=mean.z();std::vector<pclomp::VoxelGridCovariance<P>::LeafConstPtr> found;n.target_cells_.getNeighborhoodAtPoint1(q,found);if(found.size()!=1||found[0]!=&c)failkey++;
   out.write(reinterpret_cast<const char*>(k),sizeof(k));for(int i=0;i<3;i++){double x=mean[i];out.write(reinterpret_cast<const char*>(&x),sizeof(x));}
   for(int i=0;i<3;i++)for(int j=0;j<3;j++){double x=cov(i,j);out.write(reinterpret_cast<const char*>(&x),sizeof(x));}
 }
 Eigen::Quaternionf q(std::stof(argv[10]),std::stof(argv[7]),std::stof(argv[8]),std::stof(argv[9]));q.normalize();Eigen::Matrix4f T=Eigen::Matrix4f::Identity();T.block<3,3>(0,0)=q.toRotationMatrix();T(0,3)=std::stof(argv[4]);T(1,3)=std::stof(argv[5]);T(2,3)=std::stof(argv[6]);Cloud aligned;n.setInputSource(source);n.align(aligned,T);V6 g;double s=n.score(source,T,g);
 std::cout<<std::setprecision(17)<<"{\"cells\":"<<count<<",\"source\":"<<source->size()<<",\"target\":"<<target->size()<<",\"key_mismatch\":"<<failkey<<",\"score\":"<<s<<",\"gradient\":[";for(int i=0;i<6;i++)std::cout<<(i?",":"")<<g[i];std::cout<<"],\"gauss_d1\":"<<n.gauss_d1_<<",\"gauss_d2\":"<<n.gauss_d2_<<"}\n";
 return failkey?5:0;
}
