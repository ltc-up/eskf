#include <pcl/io/pcd_io.h>
#include <pcl/filters/voxel_grid.h>
#include <algorithm>
#include <fstream>
#include <iostream>
#include <numeric>
#include <random>
#include <sstream>
#include <string>
#include <vector>
using P=pcl::PointXYZI;using C=pcl::PointCloud<P>;
std::vector<std::string> split(const std::string&s){std::stringstream z(s);std::vector<std::string>v;std::string x;while(std::getline(z,x,','))v.push_back(x);return v;}
int main(int argc,char**argv){if(argc!=3){std::cerr<<"usage: prepare_sources manifest.csv outdir\n";return 2;}std::ifstream in(argv[1]);std::string line;std::getline(in,line);auto h=split(line);auto col=[&](const char*k){return std::distance(h.begin(),std::find(h.begin(),h.end(),k));};int il=col("label"),ip=col("source_pcd");std::string d=argv[2];while(std::getline(in,line)){auto v=split(line);if(v.empty())continue;C::Ptr raw(new C);if(pcl::io::loadPCDFile<P>(v[ip],*raw)<0)return 3;C::Ptr crop(new C);for(auto&p:*raw)if(p.x>=-100&&p.x<=100&&p.y>=-35&&p.y<=35&&p.z>=1&&p.z<=15)crop->push_back(p);C::Ptr down(new C);pcl::VoxelGrid<P>f;f.setLeafSize(.8f,.8f,.8f);f.setInputCloud(crop);f.filter(*down);if(down->size()>5000){std::vector<int>ix(down->size());std::iota(ix.begin(),ix.end(),0);std::mt19937 rng(42);std::shuffle(ix.begin(),ix.end(),rng);C::Ptr cap(new C);for(size_t i=0;i<5000;i++)cap->push_back((*down)[ix[i]]);cap->width=cap->size();cap->height=1;down=cap;}std::string name=v[il];std::replace(name.begin(),name.end(),'.','_');std::string path=d+"/source08_cap_"+name+".pcd";pcl::io::savePCDFileBinary(path,*down);std::cout<<name<<" raw="<<raw->size()<<" crop="<<crop->size()<<" voxel="<<down->size()<<" saved="<<path<<"\n";}}
