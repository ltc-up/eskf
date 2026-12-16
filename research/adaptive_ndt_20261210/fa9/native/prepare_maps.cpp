#include <pcl/io/pcd_io.h>
#include <pcl/filters/voxel_grid.h>
#include <algorithm>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
using P=pcl::PointXYZI;using C=pcl::PointCloud<P>;
std::vector<std::string> split(const std::string&s){std::stringstream z(s);std::vector<std::string>v;std::string x;while(std::getline(z,x,','))v.push_back(x);return v;}
C::Ptr down(const C::ConstPtr&i){C::Ptr o(new C);pcl::VoxelGrid<P>f;f.setLeafSize(.8f,.8f,.8f);f.setInputCloud(i);f.filter(*o);return o;}
C::Ptr crop(const C::ConstPtr&i,const float x,const float y,const float z){C::Ptr o(new C);for(const auto&p:*i){float dx=p.x-x,dy=p.y-y;if(dx*dx+dy*dy<=14400&&p.z>=z-10&&p.z<=z+30)o->push_back(p);}o->width=o->size();o->height=1;o->is_dense=true;return o;}
int main(int argc,char**argv){if(argc!=5){std::cerr<<"usage: prepare_maps mapA_raw mapB_raw manifest outdir\n";return 2;}C::Ptr a0(new C),b0(new C);if(pcl::io::loadPCDFile<P>(argv[1],*a0)<0||pcl::io::loadPCDFile<P>(argv[2],*b0)<0)return 3;auto a=down(a0),b=down(b0);std::cerr<<"PCL voxel map A="<<a->size()<<" B="<<b->size()<<"\n";std::string d=argv[4];pcl::io::savePCDFileBinary(d+"/mapA_voxel08.pcd",*a);pcl::io::savePCDFileBinary(d+"/mapB_voxel08.pcd",*b);std::ifstream in(argv[3]);std::string line;std::getline(in,line);auto h=split(line);auto idx=[&](const char*k){return std::distance(h.begin(),std::find(h.begin(),h.end(),k));};int il=idx("label"),ix=idx("seed_x"),iy=idx("seed_y"),iz=idx("seed_z");while(std::getline(in,line)){if(line.empty())continue;auto v=split(line);auto t=crop(a,std::stof(v[ix]),std::stof(v[iy]),std::stof(v[iz]));auto u=crop(b,std::stof(v[ix]),std::stof(v[iy]),std::stof(v[iz]));std::string n=v[il];std::replace(n.begin(),n.end(),'.','_');if(t->empty())std::cerr<<v[il]<<" MapA ROI EMPTY\n";else pcl::io::savePCDFileBinary(d+"/mapA_roi_"+n+".pcd",*t);if(u->empty())std::cerr<<v[il]<<" MapB ROI EMPTY\n";else pcl::io::savePCDFileBinary(d+"/mapB_roi_"+n+".pcd",*u);std::cerr<<v[il]<<" ROI A="<<t->size()<<" B="<<u->size()<<"\n";} }
