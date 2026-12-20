#include "eskf_localizer/estimation/output_predictor.hpp"
#include <fstream>
#include <iostream>
#include <iomanip>
#include <chrono>
#include <map>
using namespace std;
using namespace Eigen;
using namespace eskf_localizer;
using Clock=chrono::steady_clock;
using ns=int64_t;
struct O{Quaterniond q;Vector3d rate;};
template<typename V>void readv(istream& f,V& a){for(int i=0;i<a.size();i++)f>>a(i);}
int main(int argc,char**argv){
 string w=argv[1],m=argv[2];double tau=stod(argv[3])*.001;
 Vector3d l;ifstream lf(w+".lever");readv(lf,l);
 map<ns,O> od;ifstream f(w+".A");ns t;Vector3d tmp;
 while(f>>t){auto& a=od[t];readv(f,tmp);readv(f,a.q.coeffs());readv(f,tmp);readv(f,a.rate);}
 ifstream in(w+".imu");ofstream out(w+"."+m),cost(w+"."+m+".cost"),slots;
 if(m=="D20")slots.open(w+"."+m+".slots");
 out<<setprecision(17);slots<<setprecision(17);
#ifdef SPLIT
 extern void configure(double); configure(stod(argv[4])*.001);
 #endif
 OutputPredictor pred(ImuNoise{},tau, OutputPredictor::FeedbackMode::CoupledCritical);ImuSample h,prev;Estimate e;map<ns,ImuSample> past;
 auto j=od.begin();ns slot=0;int gaps=0,nonaligned=0;
 auto emit=[&](ns u,ostream& s){
 Estimate x;ImuSample held;auto a=Clock::now();if(!pred.at(u,x,held))throw runtime_error("no history");
 Vector3d p=x.x.p-x.x.R*l,omega=held.omega-x.x.bg,v=x.x.R.transpose()*x.x.v-omega.cross(l);
 Quaterniond q(x.x.R);auto b=Clock::now();
 cost<<"o "<<u<<" "<<chrono::duration_cast<chrono::nanoseconds>(b-a).count()<<"\n";
 s<<u<<" "<<p.transpose()<<" "<<q.coeffs().transpose()<<" "<<v.transpose()<<" "<<omega.transpose()<<"\n";};
 ns front,before;Vector3d v0,p,v;ns last=0;
 while(in>>t>>front){h.stamp_ns=t;readv(in,h.omega);readv(in,h.force);readv(in,p);readv(in,v);in>>before;readv(in,v0);
 if(t<=last)throw runtime_error("nonmonotone IMU");
 if(last && t-last>50000000){last=0;past.clear();gaps++;pred.reset({},{});}
 past[t]=h;
 if(!last){while(j!=od.end()&&j->first<t)++j;slot=((t+9999999)/10000000)*10000000;}
 auto b=od.upper_bound(t);if(b==od.begin())continue;--b;
 auto k=past.upper_bound(b->first);
 if(k==past.begin())continue;
 --k;
 Matrix3d R=b->second.q.normalized().toRotationMatrix();
 Vector3d bg=k->second.omega-b->second.rate;
 ns anchor=b->first;
 for(auto i=next(k);i!=past.end();++i){
 R=R*so3Exp((std::prev(i)->second.omega-bg)*((i->first-anchor)*1e-9));anchor=i->first;
 }
 while(past.size()>100)past.erase(past.begin());
 if(front==t){
 e.x.p=p;e.x.v=v;
 if(last && before>=last && t-before>100000){
 double dt=(t-before)*1e-9;
 Matrix3d Rmid=R*so3Exp(-.5*dt*(prev.omega-bg));
 Vector3d ba=prev.force-Rmid.transpose()*((v-v0)/dt-ImuNoise{}.gravity_map_m_s2);
 if(ba.norm()<3)e.x.ba=ba;
 }
 }else{
 ++nonaligned;
 if(!last)continue;
 if(!propagate(e,prev,(t-last)*1e-9,ImuNoise{}))return 4;
 }
 e.x.R=R;e.x.bg=bg;e.x.stamp_ns=t;
 auto start=Clock::now();if(!pred.advance(h,e))return 3;
 cost<<"i "<<t<<" "<<chrono::duration_cast<chrono::nanoseconds>(Clock::now()-start).count()<<"\n";
 if(pred.ready()){
 while(j!=od.end()&&j->first<=t){emit(j->first,out);++j;}
 if(slots.is_open())while(slot<=t){emit(slot,slots);slot+=10000000;}
 }
 last=t;prev=h;
 }
 cerr<<w<<" "<<m<<" gaps="<<gaps<<" nonaligned="<<nonaligned<<"\n";
}
