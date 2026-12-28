from pathlib import Path
import os
D=Path(__file__).resolve().parent
R=Path.home()/'flyagle/eskf_localizer'
P=Path.home()/'flyagle/auto-eagle/src/a2rl_localization'
# Only external translation units are instrumented.
s=(R/'src/kalman_filter/imu_propagation.cpp').read_text()
s='#include "trace.hpp"\n'+s
needle='  e = next;\n  if (out)'
assert s.count(needle)==1
s=s.replace(needle,'''  if (fa71::enabled(next.x.stamp_ns)) {
    auto pack=[](const Estimate& z) {
      Eigen::MatrixXd a(5,3);a.row(0)=z.x.p.transpose();a.row(1)=z.x.v.transpose();
      a.row(2)=z.x.bg.transpose();a.row(3)=z.x.ba.transpose();
      a.row(4)=Eigen::Vector3d(z.x.R(0,0),z.x.R(1,0),z.x.R(2,0)).transpose();return a;
    };
    fa71::record(next.x.stamp_ns,"ESKF_PRED",{{"x0",pack(e)},{"x1",pack(next)},
      {"R0",e.x.R},{"R1",next.x.R},{"P0",e.P},{"P1",next.P},{"F",m.F},{"G",m.G},{"Q",m.Q}});
  }
  e = next;
  if (out)''')
(D/'imu_propagation.cpp').write_text(s)
s=(R/'src/kalman_filter/eskf_filter.cpp').read_text()
s='#include "trace.hpp"\n'+s
needle='  UpdateResult out;\n'
assert s.count(needle)==1
s=s.replace(needle,'''  UpdateResult out;
  // Scope exit records each invocation, including probes and rejected updates.
  const bool trace_on=fa71::enabled(e.x.stamp_ns);
  Estimate before;
  if(trace_on)before=e;
  struct TraceExit {
    bool on; const Estimate& before; const Estimate& after;
    const LinearizedObservation& o; const UpdateResult& result;
    ~TraceExit() {
      if(!on)return;
      Eigen::MatrixXd a(4,3),b(4,3);
      a.row(0)=before.x.p.transpose();a.row(1)=before.x.v.transpose();
      a.row(2)=before.x.bg.transpose();a.row(3)=before.x.ba.transpose();
      b.row(0)=after.x.p.transpose();b.row(1)=after.x.v.transpose();
      b.row(2)=after.x.bg.transpose();b.row(3)=after.x.ba.transpose();
      Eigen::MatrixXd status(1,3);status<<result.accepted,result.nis,result.nis_limit;
      fa71::record(before.x.stamp_ns,"ESKF_UPD:"+o.source,{{"x0",a},{"x1",b},
        {"R0",before.x.R},{"R1",after.x.R},{"P0",before.P},{"P1",after.P},
        {"H",o.H},{"R",o.R},{"r",o.residual},{"S",result.innovation_covariance},
        {"K",result.kalman_gain},{"status",status}});
    }
  } trace{trace_on,before,e,o,out};
''')
(D/'eskf_filter.cpp').write_text(s)
s=(P/'kalman_filter/src/time_delay_kalman_filter.cpp').read_text()
s='#include "trace.hpp"\nextern int64_t replay_now;\nextern const char* fa71_kind;\n'+s
needle='  /* slide states in the time direction */'
s=s.replace(needle,'''  const bool tracing=fa71::enabled(replay_now);
  Eigen::MatrixXd oldx,oldp;
  if(tracing){oldx=getLatestX();oldp=getLatestP();}
'''+needle)
needle='  P_ = P_tmp;\n'
assert s.count(needle)==1
s=s.replace(needle,needle+'''  if(tracing)fa71::record(replay_now,"PROD_PRED",{{"x0",oldx},{"x1",getLatestX()},
    {"P0",oldp},{"P1",getLatestP()},{"F",A},{"Q",Q}});
''')
needle='  /* update */\n  if (!update(y, C_ex, R))'
assert needle in s
s=s.replace(needle,'''  const bool tracing=fa71::enabled(replay_now);
  Eigen::MatrixXd oldx,oldp,pc_hist,r,S,K,status;
  if(tracing) {
    oldx=getLatestX();oldp=getLatestP();
    pc_hist=P_.block(0,dim_x_*delay_step,dim_x_,dim_x_);
    r=y-C_ex*x_;
    S=R+C_ex*P_*C_ex.transpose();
    K=pc_hist*C.transpose()*S.inverse();
  }
  const bool ok=update(y, C_ex, R);
  if(tracing) {
    status.resize(1,2);status<<delay_step,ok;
    fa71::record(replay_now,std::string("PROD_UPD:")+fa71_kind,{{"x0",oldx},{"x1",getLatestX()},
      {"P0",oldp},{"P1",getLatestP()},{"Pch",pc_hist},{"H",C},{"R",R},{"r",r},{"S",S},{"K",K},{"status",status}});
  }
  if (!ok)''')
(D/'time_delay_kalman_filter.cpp').write_text(s)
s=(P/'ekf_localizer/src/ekf_module.cpp').read_text()
s='#include "trace.hpp"\nconst char* fa71_kind="unknown";\n'+s
for meth,kind in [('predictWithDelay','predict'),('measurementUpdatePose','pose'),('measurementUpdateTwist','twist')]:
 start=s.index('EKFModule::'+meth+'(');i=s.index('{',start)+1
 s=s[:i]+f'\n  fa71_kind="{kind}";\n'+s[i:]
(D/'ekf_module.cpp').write_text(s)
s=(R/'src/estimation/delayed_replay.cpp').read_text()
s='#include "trace.hpp"\n'+s
needle='  for (size_t i = start; i < events_.size(); ++i) {'
assert s.count(needle)==1
s=s.replace(needle,'''  struct TraceTransaction {
    ~TraceTransaction() {
      if(fa71::touched) {
        fa71::record(std::strtoll(std::getenv("FA71_END"),nullptr,10),
                     fa71::committed?"TX_COMMIT":"TX_ABORT",{});
      }
      fa71::event_id=fa71::transaction_id=0;fa71::event_stamp=0;
      fa71::touched=fa71::committed=false;
    }
  } trace_transaction;
  fa71::transaction_id=e.id;fa71::committed=false;fa71::touched=false;
'''+needle)
needle='    UpdateResult step_update;\n    if (!step(s, events_[i], reason, &step_update, i == index ? update_trace : nullptr)) {'
assert s.count(needle)==1
s=s.replace(needle,'''    fa71::event_id=events_[i].id;fa71::event_stamp=events_[i].stamp_ns;
    const bool trace_step=fa71::enabled(events_[i].stamp_ns);
    Estimate trace_before;
    if(trace_step){trace_before=s.estimate;fa71::touched=true;}
    UpdateResult step_update;
    if (!step(s, events_[i], reason, &step_update, i == index ? update_trace : nullptr)) {''')
needle='    if (i == index) {\n      inserted_reason = reason;'
assert s.count(needle)==1
s=s.replace(needle,'''    if(trace_step) {
      auto pack=[](const Estimate& z) {
        Eigen::MatrixXd a(4,3);a.row(0)=z.x.p.transpose();a.row(1)=z.x.v.transpose();
        a.row(2)=z.x.bg.transpose();a.row(3)=z.x.ba.transpose();return a;
      };
      Eigen::MatrixXd status(1,3);status<<events_[i].data.index(),step_update.accepted,step_update.nis;
      fa71::record(events_[i].stamp_ns,"ESKF_STEP:"+reason,{{"x0",pack(trace_before)},
        {"x1",pack(s.estimate)},{"R0",trace_before.x.R},{"R1",s.estimate.x.R},
        {"P0",trace_before.P},{"P1",s.estimate.P},{"status",status}});
    }
'''+needle)
needle='  // A successful replay commits the inserted event exactly once, then moves'
assert needle in s
s=s.replace(needle,'  fa71::committed=true;\n'+needle)
(D/'delayed_replay.cpp').write_text(s)
s=(D/'ekf_module.cpp').read_text().replace('const char* fa71_kind="unknown";','extern int64_t replay_now;\nconst char* fa71_kind="unknown";')
for meth,kind in [('predictWithDelay','predict'),('measurementUpdatePose','pose'),('measurementUpdateTwist','twist')]:
 start=s.index('EKFModule::'+meth+'(');i=s.index('{',start)+1
 expr='replay_now' if kind=='predict' else f'rclcpp::Time({kind}.header.stamp).nanoseconds()'
 s=s[:i]+f'\n  fa71::event_stamp={expr};\n'+s[i:]
(D/'ekf_module.cpp').write_text(s)

s=(D/'time_delay_kalman_filter.cpp').read_text()
s=s.replace('{"P0",oldp},{"P1",getLatestP()},{"Pch",pc_hist},{"H",C},{"R",R},{"r",r},{"S",S},{"K",K},{"status",status}});',
'''{"P0",oldp},{"P1",getLatestP()},{"Pch",pc_hist},
      {"Phh",P_.block(dim_x_*delay_step,dim_x_*delay_step,dim_x_,dim_x_)},
      {"xh",x_.block(dim_x_*delay_step,0,dim_x_,1)},{"y",y},
      {"H",C},{"R",R},{"r",r},{"S",S},{"K",K},{"status",status}});''')
s=s.replace('Eigen::MatrixXd oldx,oldp,pc_hist,r,S,K,status;', 'Eigen::MatrixXd oldx,oldp,pc_hist,r,S,K,status,oldhistx,oldhistp;')
s=s.replace('    oldx=getLatestX();oldp=getLatestP();','    oldx=getLatestX();oldp=getLatestP();\n    oldhistx=x_.block(dim_x_*delay_step,0,dim_x_,1);\n    oldhistp=P_.block(dim_x_*delay_step,dim_x_*delay_step,dim_x_,dim_x_);')
s=s.replace('P_.block(dim_x_*delay_step,dim_x_*delay_step,dim_x_,dim_x_)},','oldhistp},')
s=s.replace('x_.block(dim_x_*delay_step,0,dim_x_,1)},','oldhistx},')
(D/'time_delay_kalman_filter.cpp').write_text(s)
# Deliberately inconsistent diagnostic counterfactuals, never linked into a deployable target.
s=(D/'imu_propagation.cpp').read_text()
needle='  if (fa71::enabled(next.x.stamp_ns)) {'
assert s.count(needle)==1
s=s.replace(needle,'''  const char* cf=std::getenv("FA71_CF");
  const char* cb=std::getenv("FA71_CF_BEGIN");
  const char* ce=std::getenv("FA71_CF_END");
  if(cf && cb && ce && e.x.stamp_ns>=std::strtoll(cb,nullptr,10) &&
     next.x.stamp_ns<=std::strtoll(ce,nullptr,10)) {
    if(std::string(cf)=="mean") {
      const double lx=std::atof(std::getenv("FA71_LX"));
      const double ly=std::atof(std::getenv("FA71_LY"));
      const double lz=std::atof(std::getenv("FA71_LZ"));
      const Eigen::Vector3d l(lx,ly,lz);
      next.x.p.head<2>()=(e.x.p-e.x.R*l+next.x.R*l).head<2>();
    } else if(std::string(cf)=="cov") {
      next.P=e.P;
    }
  }
'''+needle)
(D/'imu_propagation.cpp').write_text(s)
