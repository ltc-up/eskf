#pragma once
#include <Eigen/Core>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <string>
#include <initializer_list>
#include <vector>
namespace fa71 {
inline thread_local uint64_t event_id=0, transaction_id=0;
inline thread_local int64_t event_stamp=0;
inline thread_local bool touched=false, committed=false;
inline bool enabled(int64_t t) {
  const char* a=std::getenv("FA71_BEGIN"); const char* b=std::getenv("FA71_END");
  if (!(std::getenv("FA71_TRACE") && a && b && t>=std::strtoll(a,nullptr,10) && t<=std::strtoll(b,nullptr,10))) return false;
  static const auto ranges=[] {
    std::vector<std::pair<int64_t,int64_t>> v;
    const char* p=std::getenv("FA71_WINDOWS");
    while(p && *p) {
      char* q=nullptr;auto lo=std::strtoll(p,&q,10);if(q==p || *q!=',')break;
      p=q+1;auto hi=std::strtoll(p,&q,10);if(q==p)break;
      v.emplace_back(lo,hi);p=*q==';'?q+1:q;
    }
    return v;
  }();
  if(ranges.empty())return true;
  for(auto r:ranges)if(t>=r.first && t<=r.second)return true;
  return false;
}
inline void str(std::ostream& s,const std::string& v) {
  uint32_t n=v.size();s.write((char*)&n,4);s.write(v.data(),n);
}
inline void record(int64_t t,const std::string& kind,
  std::initializer_list<std::pair<const char*,Eigen::MatrixXd>> fields) {
  if(!enabled(t))return;
  static std::ofstream f(std::getenv("FA71_TRACE"),std::ios::binary|std::ios::app);
  uint32_t n=fields.size();f.write((char*)&t,8);f.write((char*)&event_id,8);f.write((char*)&transaction_id,8);f.write((char*)&event_stamp,8);str(f,kind);f.write((char*)&n,4);
  for(const auto& item:fields) {
    str(f,item.first);int32_t r=item.second.rows(),c=item.second.cols();
    f.write((char*)&r,4);f.write((char*)&c,4);
    for(int i=0;i<r;++i)for(int j=0;j<c;++j){double v=item.second(i,j);f.write((char*)&v,8);}
  }
}
}
