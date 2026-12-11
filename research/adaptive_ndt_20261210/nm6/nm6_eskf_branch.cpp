// Research-only native DelayedReplay branch from one archived 15D state/P.
#include "eskf_localizer/delayed_replay.hpp"
#include <Eigen/Geometry>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <map>
#include <sstream>
#include <vector>
#include <cmath>
using namespace eskf_localizer;
using Row=std::map<std::string,std::string>;
std::vector<std::string> split(const std::string&s){std::stringstream z(s);std::string x;std::vector<std::string>v;while(std::getline(z,x,',')){if(!x.empty()&&x.back()=='\r')x.pop_back();v.push_back(x);}return v;}
Row make(const std::vector<std::string>&h,const std::string&s){auto a=split(s);Row r;for(size_t i=0;i<h.size()&&i<a.size();++i)r[h[i]]=a[i];return r;}
Row one(const std::string&p){std::ifstream f(p);std::string h,s;std::getline(f,h);std::getline(f,s);return make(split(h),s);}
double num(const Row&r,const std::string&k){auto it=r.find(k);return it==r.end()||it->second.empty()?0.:std::stod(it->second);}
int64_t stamp(const Row&r){return std::stoll(r.at("stamp_ns"));}
ImuSample imu(const Row&r){ImuSample z;z.stamp_ns=stamp(r);z.omega<<num(r,"wx"),num(r,"wy"),num(r,"wz");z.force<<num(r,"fx"),num(r,"fy"),num(r,"fz");return z;}
Estimate initial(const Row&r){Estimate e;e.x.stamp_ns=stamp(r);e.x.p<<num(r,"px"),num(r,"py"),num(r,"pz");e.x.v<<num(r,"vx"),num(r,"vy"),num(r,"vz");Eigen::Quaterniond q(num(r,"qw"),num(r,"qx"),num(r,"qy"),num(r,"qz"));e.x.R=q.normalized().toRotationMatrix();e.x.bg<<num(r,"bgx"),num(r,"bgy"),num(r,"bgz");e.x.ba<<num(r,"bax"),num(r,"bay"),num(r,"baz");for(int i=0;i<15;i++)for(int j=0;j<15;j++)e.P(i,j)=num(r,"P"+std::to_string(i)+"_"+std::to_string(j));return e;}
int main(int argc,char**argv){if(argc!=3){std::cerr<<"usage: branch directory output.csv\n";return 2;}const std::string d=argv[1];auto e0=initial(one(d+"/initial.csv"));auto held=imu(one(d+"/held_imu.csv"));if(e0.x.stamp_ns-held.stamp_ns>30000000LL){std::cerr<<"held IMU stale\n";return 3;}
 std::ifstream in(d+"/events.csv");std::string line;std::getline(in,line);auto h=split(line);std::vector<Row> events;while(std::getline(in,line))if(!line.empty())events.push_back(make(h,line));
 std::ofstream out(argv[2]);out<<std::setprecision(15)<<"branch,horizon_s,stamp_ns,px,py,pz,vx,vy,vz,qx,qy,qz,qw,Pxx,Pyy,Pyaw,imu_events,kistler_events,lidar_events,rejected_events\n";
 const Eigen::Vector3d imu_in_base(1.465,-.172,.353),gnss_in_imu(-.065,.172,1.017),optical_in_imu(1.692,.172,.144);ImuNoise noise;
 for(int arm=0;arm<3;arm++){
  DelayedReplay replay(e0,held,noise,imu_in_base,gnss_in_imu,optical_in_imu,Eigen::Matrix3d::Identity());replay.setHorizon(12000000000LL);
  LidarObservationManager::Config c;c.mode=LidarObservationManager::Mode::CalibratedFixed;replay.configureLidar(c);
  int ni=0,nk=0,nl=0,nr=0;uint64_t id=1;
  for(const auto&r:events){std::string topic=r.at("topic");SensorEvent ev;ev.stamp_ns=stamp(r);ev.id=id++;
   if(topic=="/sensor/bosch/imu"){ev.data=imu(r);ni++;}
   else if(topic=="/sensor/kistler/measurement"){if(arm==0)continue;OpticalVelocityMeasurement z;z.stamp_ns=ev.stamp_ns;z.xy<<num(r,"vx"),num(r,"vy");z.status_good=true;z.variance=.26;ev.data=z;nk++;}
   else {if(arm<2)continue;LidarPoseMeasurement z;z.stamp_ns=ev.stamp_ns;z.p_base<<num(r,"px"),num(r,"py"),num(r,"pz");Eigen::Quaterniond q(num(r,"qw"),num(r,"qx"),num(r,"qy"),num(r,"qz"));z.R_base=q.normalized().toRotationMatrix();z.frame_id="map";z.backend=r.at("backend");z.matcher_valid=num(r,"matcher_valid")!=0;z.converged=num(r,"converged")!=0;z.observation_id=static_cast<uint64_t>(num(r,"observation_id"));if(num(r,"fitness_available"))z.fitness=num(r,"fitness");if(num(r,"score_available"))z.match_score=num(r,"score");if(num(r,"correspondences_available"))z.correspondences=static_cast<uint64_t>(num(r,"correspondences"));ev.data=z;nl++;}
   auto ret=replay.ingest(ev);if(!ret.accepted)nr++;
  }
  for(double sec:{.1,.5,1.,2.,5.,10.}){int64_t t=e0.x.stamp_ns+static_cast<int64_t>(std::llround(sec*1e9));Estimate e;if(!replay.atAfterEvents(t,e)){std::cerr<<"query failed "<<arm<<" "<<sec<<"\n";return 4;}Eigen::Quaterniond q(e.x.R);Eigen::Vector3d base=e.x.p-e.x.R*imu_in_base;out<<arm<<','<<sec<<','<<t<<','<<base.x()<<','<<base.y()<<','<<base.z()<<','<<e.x.v.x()<<','<<e.x.v.y()<<','<<e.x.v.z()<<','<<q.x()<<','<<q.y()<<','<<q.z()<<','<<q.w()<<','<<e.P(0,0)<<','<<e.P(1,1)<<','<<e.P(8,8)<<','<<ni<<','<<nk<<','<<nl<<','<<nr<<'\n';}
  std::cerr<<"arm "<<arm<<" events "<<ni<<' '<<nk<<' '<<nl<<" rejected "<<nr<<"\n";
 }
}
