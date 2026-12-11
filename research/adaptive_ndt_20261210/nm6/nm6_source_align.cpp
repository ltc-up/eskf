// NM6 research-only frozen-input source fidelity test; no production mutation.
#include <pclomp/ndt_omp.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/voxel_grid.h>
#include <Eigen/Geometry>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <vector>
#include <cmath>
using P=pcl::PointXYZI;using C=pcl::PointCloud<P>;
std::vector<std::string> split(const std::string&s){std::stringstream z(s);std::string x;std::vector<std::string>v;while(std::getline(z,x,','))v.push_back(x);return v;}
std::map<std::string,std::string> row(const std::vector<std::string>&h,const std::string&s){auto a=split(s);std::map<std::string,std::string>r;for(size_t i=0;i<h.size()&&i<a.size();++i)r[h[i]]=a[i];return r;}
Eigen::Matrix4f pose(const std::map<std::string,std::string>&r){Eigen::Matrix4f T=Eigen::Matrix4f::Identity();Eigen::Quaternionf q(std::stof(r.at("seed_qw")),std::stof(r.at("seed_qx")),std::stof(r.at("seed_qy")),std::stof(r.at("seed_qz")));q.normalize();T.block<3,3>(0,0)=q.toRotationMatrix();T.block<3,1>(0,3)<<std::stof(r.at("seed_x")),std::stof(r.at("seed_y")),std::stof(r.at("seed_z"));return T;}
double ms(std::chrono::steady_clock::time_point a){return std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-a).count();}
int main(int argc,char**argv){if(argc!=3){std::cerr<<"usage: runner manifest.csv result.csv\n";return 2;}std::ifstream in(argv[1]);std::ofstream out(argv[2]);std::string s;std::getline(in,s);auto h=split(s);out<<std::setprecision(12)<<"frame,arm,raw_n,cropped_n,source_n,archived_n,voxel08_count_equal,voxel08_rms_m,prepare_ms,map_prepare_ms,align_ms,total_ms,converged,iterations,fitness,final_x,final_y,final_z,final_qx,final_qy,final_qz,final_qw\n";
 while(std::getline(in,s)){if(s.empty())continue;auto r=row(h,s);int frame=std::stoi(r.at("physical_frame_id"));C::Ptr raw(new C),target(new C),arch(new C),crop(new C);if(pcl::io::loadPCDFile<P>(r.at("fused_pcd"),*raw)<0||pcl::io::loadPCDFile<P>(r.at("map_file"),*target)<0||pcl::io::loadPCDFile<P>(r.at("source_file"),*arch)<0)return 3;
 for(const auto&p:*raw)if(p.x>=-100&&p.x<=100&&p.y>=-35&&p.y<=35&&p.z>=1&&p.z<=15)crop->push_back(p);
 const auto T0=pose(r);for(auto arm:{std::string("archive08"),std::string("regen08"),std::string("voxel04"),std::string("voxel02"),std::string("raw_crop")}){
  auto start=std::chrono::steady_clock::now();C::Ptr src(new C);if(arm=="archive08")*src=*arch;else if(arm=="raw_crop")*src=*crop;else{float leaf=arm=="regen08"?.8f:(arm=="voxel04"?.4f:.2f);pcl::VoxelGrid<P>v;v.setLeafSize(leaf,leaf,leaf);v.setInputCloud(crop);v.filter(*src);}double prep=ms(start);
  double rms=-1;int same=-1;if(arm=="regen08"){same=src->size()==arch->size();if(same){double ss=0;for(size_t i=0;i<src->size();++i){auto d=src->points[i].getVector3fMap()-arch->points[i].getVector3fMap();ss+=d.squaredNorm();}rms=std::sqrt(ss/src->size());}}
  pclomp::NormalDistributionsTransform<P,P>n;n.setNumThreads(4);n.setNeighborhoodSearchMethod(pclomp::DIRECT7);n.setResolution(1.5);n.setStepSize(.2);n.setTransformationEpsilon(.01);n.setMaximumIterations(35);start=std::chrono::steady_clock::now();n.setInputTarget(target);double mapms=ms(start);n.setInputSource(src);C aligned;start=std::chrono::steady_clock::now();n.align(aligned,T0);double alignms=ms(start);auto T=n.getFinalTransformation();Eigen::Quaternionf q(T.block<3,3>(0,0));out<<frame<<','<<arm<<','<<raw->size()<<','<<crop->size()<<','<<src->size()<<','<<arch->size()<<','<<same<<','<<rms<<','<<prep<<','<<mapms<<','<<alignms<<','<<(prep+mapms+alignms)<<','<<n.hasConverged()<<','<<n.getFinalNumIteration()<<','<<n.getFitnessScore()<<','<<T(0,3)<<','<<T(1,3)<<','<<T(2,3)<<','<<q.x()<<','<<q.y()<<','<<q.z()<<','<<q.w()<<'\n';out.flush();std::cerr<<frame<<' '<<arm<<' '<<src->size()<<' '<<n.hasConverged()<<' '<<alignms<<"ms\n";
 }
 }
}
