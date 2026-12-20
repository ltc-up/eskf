#include "eskf_localizer/estimation/delayed_replay.hpp"
#include <fstream>
#include <iostream>
#include <iomanip>
#include <map>
#include <cstring>
using namespace eskf_localizer;
using namespace Eigen;
using namespace std;
const Vector3d arm(1.465,.172,.0403);
Vector3d base(const EskfState&x){return x.p-x.R*arm;}
struct Sig{uint64_t state=0,cov=0,updates=0;long held=0;bool accepted=false;};
vector<Sig> saved(500000);
int mode=0;long cnt=0,mis[5]={};
void auditStep(const SensorEvent&e,const Estimate&a,const ImuSample&h,const UpdateResult&u){
 if(mode==2)return;
 Sig b;auto mix=[](uint64_t&hash,const auto&m){for(int j=0;j<m.size();++j){uint64_t v;memcpy(&v,m.data()+j,8);hash=hash*1099511628211ULL ^ v;}};
 mix(b.state,a.x.p);mix(b.state,a.x.v);mix(b.state,a.x.R);mix(b.state,a.x.bg);mix(b.state,a.x.ba);mix(b.cov,a.P);
 memcpy(&b.updates,&u.nis,8);mix(b.updates,u.innovation);mix(b.updates,u.kalman_gain);mix(b.updates,u.position_correction);
 b.held=h.stamp_ns;b.accepted=u.accepted;auto&z=saved.at(e.id);
 if(!mode)z=b;else{cnt++;mis[0]+=z.state!=b.state;mis[1]+=z.cov!=b.cov;mis[2]+=z.updates!=b.updates;mis[3]+=z.held!=b.held;mis[4]+=z.accepted!=b.accepted;}
}
#include "replay.inc"
DelayedReplay makeA(Estimate e,ImuSample h){return DelayedReplay(e,h,ImuNoise{},arm,Vector3d::Zero(),{1.601,-.172,.1487},Matrix3d::Identity());}
int main(){
 ifstream in("events.in");Estimate e;ImuSample h;Quaterniond q;auto vec=[&](auto&a){for(int j=0;j<a.size();j++)in>>a(j);};
 in>>e.x.stamp_ns;vec(e.x.p);vec(e.x.v);vec(q.coeffs());e.x.R=q.normalized().toRotationMatrix();vec(e.x.bg);vec(e.x.ba);h.stamp_ns=e.x.stamp_ns;vec(h.omega);vec(h.force);vec(e.P);
 vector<SensorEvent> ev;ev.reserve(410000);string k;long t,id,n,f;Vector3d p,v;auto a=makeA(e,h);
 double maxp=0,maxv=0;long diff=0,dn=0,fail=0,rev=0;ofstream local("local.dat"),pred("pred.dat"),con("contrib.dat");local<<setprecision(15);pred<<setprecision(15);con<<setprecision(15);
 while(in>>k>>t>>id>>n>>f){
 if(t>1763206336800000000LL)break;
 vec(p);vec(v);EventData data;
 if(k=="IMU"){ImuSample z;z.stamp_ns=t;vec(z.omega);vec(z.force);data=z;}
 else if(k=="LIDAR"){LidarPoseMeasurement z;z.stamp_ns=t;vec(z.p_base);vec(q.coeffs());z.R_base=q.normalized().toRotationMatrix();z.observation_id=t;data=z;}
 else if(k=="WHEEL"){WheelVelocityMeasurement z;z.stamp_ns=t;in>>z.speed_m_s>>z.variance;z.valid=true;data=z;}
 else{OpticalVelocityMeasurement z;z.stamp_ns=t;vec(z.xy);z.status_good=true;double y;in>>z.variance>>y>>z.use_x>>z.use_y;data=z;}
 ev.emplace_back(t,id,data);auto old=a.current().x;ObservationUpdateTrace tr;auto r=a.ingest(ev.back(),&tr);auto x=a.current().x;
 maxp=max(maxp,(x.p-p).norm());maxv=max(maxv,(x.v-v).norm());diff+=r.update.accepted!=f;dn+=r.replayed!=n;fail+=!r.accepted;rev+=r.revised_decisions.size();
 if((k=="LIDAR"||k=="KISTLER")&&tr.available&&r.update.accepted){
 auto&b=tr.before.x;auto&z=tr.after.x;Matrix3d R=b.R.transpose();Vector3d d=R*(base(z)-base(b));Vector3d w=R*b.v;
 if(k=="LIDAR"){
 Estimate l=tr.before,u=tr.after;ImuSample held;Estimate unused;a.atAfterEvents(t,unused,&held);
 int j=ev.size()-2;while(j>=0&&ev[j].stamp_ns>t-200000000)--j;
 vector<ImuSample> samples;
 for(j++;j<int(ev.size());++j)if(ev[j].stamp_ns>t&&ev[j].stamp_ns<=x.stamp_ns&&holds_alternative<ImuSample>(ev[j].data))samples.push_back(get<ImuSample>(ev[j].data));
 sort(samples.begin(),samples.end(),[](auto&m,auto&n){return m.stamp_ns<n.stamp_ns;});
 auto go=[&](long time){if(time>l.x.stamp_ns){double dt=(time-l.x.stamp_ns)*1e-9;if(!propagate(l,held,dt,{})||!propagate(u,held,dt,{}))abort();}};
 for(auto&m:samples){go(m.stamp_ns);held=m;}go(x.stamp_ns);
 Vector3d inert=R*(base(u.x)-base(l.x)),total=R*(base(x)-base(old));local<<t<<" "<<w.x()<<" "<<tr.observation.residual.transpose()<<" "<<d.transpose()<<" "<<(inert-d).transpose()<<" "<<(total-inert).transpose()<<" "<<total.transpose()<<" "<<r.update.nis<<" "<<r.replayed<<" "<<old.stamp_ns<<" "<<tr.held_imu_stamp_ns<<"\n";
 }
 if(k=="LIDAR"||get<OpticalVelocityMeasurement>(data).use_y){
 int m=r.update.innovation.size();for(int j=0;j<m;++j){VectorXd y=r.update.kalman_gain.col(j)*r.update.innovation[j];con<<t<<" "<<(k=="LIDAR")<<" "<<j<<" "<<w.x()<<" "<<(R*y.head<3>()).transpose()<<" "<<(R*y.segment<3>(3)).transpose()<<" "<<y.segment<6>(6).transpose()<<"\n";}
 }
 }
 }
 cout<<"R0 "<<ev.size()<<" maxp "<<maxp<<" maxv "<<maxv<<" gate "<<diff<<" replay "<<dn<<" fail "<<fail<<" rev "<<rev<<endl;
 sort(ev.begin(),ev.end(),[](auto&x,auto&y){return make_tuple(x.stamp_ns,!holds_alternative<ImuSample>(x.data),x.id)<make_tuple(y.stamp_ns,!holds_alternative<ImuSample>(y.data),y.id);});
 mode=1;auto b=makeA(e,h);int count=0;
 for(int i=0;i<int(ev.size());i++){
 auto&event=ev[i];auto r=b.ingest(event);if(event.stamp_ns<1763205693365469811LL||event.stamp_ns>1763206232000000000LL||!holds_alternative<LidarPoseMeasurement>(event.data)||count++%20)continue;
 mode=2;Estimate init=b.current();ImuSample held=b.currentImu();auto&l=get<LidarPoseMeasurement>(event.data);
 static ofstream starts("starts.dat");starts<<setprecision(17)<<event.stamp_ns<<" "<<Quaterniond(init.x.R).coeffs().transpose()<<"\n";
 auto p0=makeA(init,held),p1=makeA(init,held),p2=makeA(init,held),p3=makeA(init,held);
 int step=0;
 for(int j=i+1;j<int(ev.size());++j){auto z=ev[j];if(z.stamp_ns-event.stamp_ns>1050000000)break;
 if(holds_alternative<ImuSample>(z.data)){p0.ingest(z);p1.ingest(z);p2.ingest(z);}
 if(auto*m=get_if<OpticalVelocityMeasurement>(&z.data)){p2.ingest(z);if(m->use_x){auto y=z;get<OpticalVelocityMeasurement>(y.data).use_y=false;p1.ingest(y);}}
 if(auto*m=get_if<LidarPoseMeasurement>(&z.data)){
 ++step;if(step==1||step==2||step==4||step==10||step==20){
 auto emit=[&](auto&x){pred<<" "<<x.transpose();};pred<<event.stamp_ns<<" "<<z.stamp_ns<<" "<<step;emit(init.x.R.transpose()*init.x.v);emit(held.omega-init.x.bg);emit(held.force-init.x.ba);emit(l.R_base.transpose()*(m->p_base-l.p_base));emit(Quaterniond(l.R_base.transpose()*m->R_base).coeffs());
 int aidx=0;for(auto*path:{&p0,&p1,&p2,&p3}){Estimate y;ImuSample g;if(aidx++<3){y=path->current();g=path->currentImu();if(y.x.stamp_ns<z.stamp_ns&&!propagate(y,g,(z.stamp_ns-y.x.stamp_ns)*1e-9,{}))abort();}else{path->ingest(z);y=path->current();}
 emit(init.x.R.transpose()*(base(y.x)-base(init.x)));emit(Quaterniond(init.x.R.transpose()*y.x.R).coeffs());emit(y.x.R.transpose()*y.x.v);}
 pred<<"\n";if(step==20)break;continue;}}
 p3.ingest(z);
 }
 mode=1;
 }
 cout<<"R1 "<<cnt;for(auto n:mis)cout<<" "<<n;cout<<endl;
}
