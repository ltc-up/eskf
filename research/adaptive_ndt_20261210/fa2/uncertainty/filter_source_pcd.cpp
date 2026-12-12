// Create a research-only PCD with a fixed set of source point indices omitted.
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <fstream>
#include <iostream>
#include <set>
int main(int argc,char**argv){if(argc!=4){std::cerr<<"usage: filter_source_pcd input.pcd excluded_indices.txt output.pcd\n";return 2;}using P=pcl::PointXYZI;using C=pcl::PointCloud<P>;C::Ptr in(new C);if(pcl::io::loadPCDFile<P>(argv[1],*in)<0)return 3;std::ifstream f(argv[2]);std::set<size_t> omit;size_t i;while(f>>i)omit.insert(i);if(omit.empty())return 4;C out;out.reserve(in->size()-std::min(in->size(),omit.size()));for(size_t j=0;j<in->size();++j)if(!omit.count(j))out.push_back((*in)[j]);if(out.size()<6)return 5;out.width=static_cast<uint32_t>(out.size());out.height=1;out.is_dense=true;const int rc=pcl::io::savePCDFileBinaryCompressed(argv[3],out);if(rc<0)return 6;std::cout<<"input="<<in->size()<<" omitted="<<omit.size()<<" retained="<<out.size()<<"\n";return 0;}
