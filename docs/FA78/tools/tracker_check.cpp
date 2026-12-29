#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <iomanip>
#include "eskf_localizer/estimation/rear_tracker.hpp"
int main(int argc,char**argv) {
 if(argc!=2)return 2;
 std::ifstream f(argv[1]); std::string line;std::getline(f,line);
 eskf_localizer::RearTracker t;bool begin=true;
 std::cout<<std::setprecision(17);
 while(std::getline(f,line)) {
    std::stringstream s(line); std::vector<std::string> v;
    for(std::string token;std::getline(s,token,',');)v.push_back(token);
    auto ret=t.update(std::stoll(v[0]),begin,true,{std::stod(v[2]),std::stod(v[3])},{std::stod(v[11]),std::stod(v[12])},std::stod(v[5]));
    begin=false;
    if(ret!=eskf_localizer::RearTracker::Valid)break;
    std::cout<<v[0]<<','<<t.p.x()<<','<<t.p.y()<<'\n';
 }
}
