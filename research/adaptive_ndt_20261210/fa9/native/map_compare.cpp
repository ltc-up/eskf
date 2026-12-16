#include <pclomp/ndt_omp.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/voxel_grid.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
using Point=pcl::PointXYZI; using Cloud=pcl::PointCloud<Point>;
std::vector<std::string> split(const std::string&s){std::stringstream x(s);std::vector<std::string>v;std::string t;while(std::getline(x,t,','))v.push_back(t);return v;}
Cloud::Ptr voxel(const Cloud::ConstPtr&in,float leaf){Cloud::Ptr o(new Cloud);pcl::VoxelGrid<Point> f;f.setLeafSize(leaf,leaf,leaf);f.setInputCloud(in);f.filter(*o);return o;}
Cloud::Ptr roi(const Cloud::ConstPtr&in,const Eigen::Vector3f&c){Cloud::Ptr o(new Cloud);o->reserve(in->size());for(const auto&p:*in){const float dx=p.x-c.x(),dy=p.y-c.y();if(dx*dx+dy*dy<=120.f*120.f&&p.z>-10.f&&p.z<30.f)o->push_back(p);}o->width=o->size();o->height=1;o->is_dense=true;return o;}
Cloud::Ptr make_source(const std::string&path,size_t&raw,size_t&cropn,size_t&voxeln){Cloud::Ptr r(new Cloud);if(pcl::io::loadPCDFile<Point>(path,*r)<0)throw std::runtime_error("source read failed: "+path);raw=r->size();Cloud::Ptr c(new Cloud);c->reserve(raw);for(const auto&p:*r)if(p.x>=-100&&p.x<=100&&p.y>=-35&&p.y<=35&&p.z>=1&&p.z<=15)c->push_back(p);cropn=c->size();auto d=voxel(c,.8f);voxeln=d->size();if(d->size()>5000){std::vector<int>ix(d->size());std::iota(ix.begin(),ix.end(),0);std::mt19937 g(42);std::shuffle(ix.begin(),ix.end(),g);Cloud::Ptr cap(new Cloud);for(size_t i=0;i<5000;i++)cap->push_back((*d)[ix[i]]);cap->width=cap->size();cap->height=1;return cap;}return d;}
int main(int argc,char**argv){if(argc!=5){std::cerr<<"usage: map_compare manifest.csv mapA.pcd mapB_raw.pcd output.csv\n";return 2;}try{
 Cloud::Ptr a0(new Cloud),b0(new Cloud);if(pcl::io::loadPCDFile<Point>(argv[2],*a0)<0||pcl::io::loadPCDFile<Point>(argv[3],*b0)<0)throw std::runtime_error("map PCD load failed");auto a=voxel(a0,.8f),b=voxel(b0,.8f);std::cerr<<"global target points A="<<a->size()<<" B="<<b->size()<<" rawB="<<b0->size()<<"\n";a0.reset();b0.reset();
 std::ifstream in(argv[1]);std::ofstream out(argv[4]);std::string line;if(!std::getline(in,line))throw std::runtime_error("empty manifest");auto h=split(line);out<<"label,header_ns,source_pcd,raw_source_n,cropped_source_n,voxel_source_n,source_n,map_roi_n,arm,converged,iterations,fitness,final_x,final_y,final_z,final_qx,final_qy,final_qz,final_qw,align_ms\n"<<std::setprecision(12);
 while(std::getline(in,line)){if(line.empty())continue;auto v=split(line);if(v.size()!=h.size())continue;auto get=[&](const char*k){auto it=std::find(h.begin(),h.end(),k);if(it==h.end())throw std::runtime_error(std::string("missing column ")+k);return v[std::distance(h.begin(),it)];};const std::string label=get("label"),sp=get("source_pcd");const uint64_t stamp=std::stoull(get("header_ns"));Eigen::Vector3f t(std::stof(get("seed_x")),std::stof(get("seed_y")),std::stof(get("seed_z")));Eigen::Quaternionf q(std::stof(get("seed_qw")),std::stof(get("seed_qx")),std::stof(get("seed_qy")),std::stof(get("seed_qz")));q.normalize();Eigen::Matrix4f guess=Eigen::Matrix4f::Identity();guess.block<3,3>(0,0)=q.toRotationMatrix();guess.block<3,1>(0,3)=t;size_t raw,cropn,voxeln;auto src=make_source(sp,raw,cropn,voxeln);
 for(const auto&item:std::vector<std::pair<std::string,Cloud::Ptr>>{{"MapA",a},{"MapB",b}}){auto target=roi(item.second,t);pclomp::NormalDistributionsTransform<Point,Point> ndt;ndt.setNumThreads(4);ndt.setNeighborhoodSearchMethod(pclomp::DIRECT7);ndt.setResolution(1.5);ndt.setStepSize(.2);ndt.setTransformationEpsilon(.01);ndt.setMaximumIterations(35);ndt.setInputTarget(target);ndt.setInputSource(src);Cloud aligned;auto st=std::chrono::steady_clock::now();ndt.align(aligned,guess);double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-st).count();auto T=ndt.getFinalTransformation();Eigen::Quaternionf fq(T.block<3,3>(0,0));out<<label<<','<<stamp<<','<<sp<<','<<raw<<','<<cropn<<','<<voxeln<<','<<src->size()<<','<<target->size()<<','<<item.first<<','<<ndt.hasConverged()<<','<<ndt.getFinalNumIteration()<<','<<ndt.getFitnessScore()<<','<<T(0,3)<<','<<T(1,3)<<','<<T(2,3)<<','<<fq.x()<<','<<fq.y()<<','<<fq.z()<<','<<fq.w()<<','<<ms<<'\n';out.flush();std::cerr<<label<<' '<<item.first<<" conv="<<ndt.hasConverged()<<" iter="<<ndt.getFinalNumIteration()<<" ms="<<ms<<"\n";}}
 return 0;}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
