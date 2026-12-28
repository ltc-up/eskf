"""Published-pose-matched passive clone diagnostics. All offsets in map metres."""
from pathlib import Path
import sys,csv,json,math,collections,os
import numpy as np
D=Path(os.environ.get("FA72_DIR","/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA72_20261228")).resolve(); E=D.parent
sys.path.insert(0,str(E/'FA70_20261228'))
from analyze import O,ts,gt,gy,interp,prod

def write(name,rows):
 if not rows:return
 with (D/name).open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)));w.writeheader();w.writerows(rows)
def get(z,t):
 i=int(np.searchsorted(z['h'],t))
 return z['x'][i,:2] if i<len(z['h']) and z['h'][i]==t else None
def xy(r,p):return np.array([float(r[p+'_x']),float(r[p+'_y'])])
def main():
 summary=[];motion=[];revision=[];cross=[];ndtstats=[];ndtrows=[];published=[];sources=[]
 ndt=list(csv.DictReader(open(E/'FA71_20261228/NDT_DETAILS.csv')))
 for k,o in O.items():
  raw=dict(np.load(E/'FA69_20261228'/f'{k}_A0.npz'));d=dict(np.load(E/'FA69_20261228'/f'{k}_A1.npz'))
  groups=collections.defaultdict(list)
  for r in csv.DictReader(open(D/f'{k}_clone.csv')):groups[(float(r['start']),float(r['end']))].append(r)
  for (a,b),rs in sorted(groups.items()):
   first=rs[0];t0=int(first['anchor_ns']);p0=xy(first,'origin_online');n=xy(first,'normal');u=np.array([n[1],-n[0]])
   d0=get(d,t0);r0=get(raw,t0);g0=interp(np.array([(t0-o)*1e-9]),ts,gt[:,:2],.15)[0] if k in ('sim_closed','fault') else None
   rows=[];last=None;increments=collections.defaultdict(float);prev=None
   for r in rs:
    t=int(r['t_ns']);p=xy(r,'frontier');c=xy(r,'origin_revised');M=p-c;C=c-p0;Dpos=p-p0
    dp=get(d,t);rp=get(raw,t);ed=(dp-rp)-(d0-r0) if dp is not None and d0 is not None and r0 is not None and rp is not None else np.full(2,np.nan)
    g=interp(np.array([(t-o)*1e-9]),ts,gt[:,:2],.15)[0] if g0 is not None else None
    mg=g-g0 if g is not None else np.full(2,np.nan);em=M-mg;eo=c-g0 if g0 is not None else np.full(2,np.nan)
    dn=dp-d0 if dp is not None and d0 is not None else np.full(2,np.nan)
    ident=dn-M-C-ed
    base=dict(case=k,start=a,end=b,t_ns=t,t_s=(t-o)*1e-9,anchor_ns=t0,tx=int(r['tx']))
    def val(x):return float(x) if np.isfinite(x) else ''
    row=dict(**base,M_lat_mm=float(n@M*1000),M_lon_mm=float(u@M*1000),C_lat_mm=float(n@C*1000),C_lon_mm=float(u@C*1000),GT_motion_lat_mm=val(n@mg*1000),motion_error_lat_mm=val(n@em*1000),origin_error_lat_mm=val(n@eo*1000),D_feedback_lat_mm=val(n@ed*1000),D_net_lat_mm=val(n@dn*1000),identity_error_mm=val(np.linalg.norm(ident)*1000))
    motion.append({key:row[key] for key in ('case','start','end','t_ns','t_s','anchor_ns','M_lat_mm','M_lon_mm','GT_motion_lat_mm','motion_error_lat_mm')})
    revision.append({key:row[key] for key in ('case','start','end','t_ns','t_s','anchor_ns','C_lat_mm','C_lon_mm','origin_error_lat_mm','D_feedback_lat_mm','D_net_lat_mm','identity_error_mm')})
    cross.append(dict(**base,sigma_absolute_m=float(r['sigma_absolute']),sigma_relative_m=float(r['sigma_relative']),P_k0_lat_m2=float(r['cross_lat']),P_00_lat_m2=float(r['P00_lat'])))
    published.append(dict(**row,frontier_x=p[0],frontier_y=p[1],origin_online_x=p0[0],origin_online_y=p0[1],origin_revised_x=c[0],origin_revised_y=c[1]))
    rows.append(row)
   if not rows:continue
   last=rs[-1];sources.append(dict(case=k,start=a,end=b,anchor_s=(t0-o)*1e-9,last_s=(int(last['t_ns'])-o)*1e-9,**{f'{src}_lat_mm':float(last['C_'+src+'_lat'])*1000 for src in ('NDT_XYZ','NDT_RPY','WHEEL','KISTLER','NHC','OTHER','PRE_ANCHOR_REPLAY')}))
   z=rows[-1];v=np.array([[q['M_lat_mm'],q['C_lat_mm']] for q in rows]);ptp=np.ptp(v,axis=0);dd=np.diff(v,axis=0)
   valid=[q for q in rows if q['D_net_lat_mm']!=''];lastd=valid[-1] if valid else None
   expected=int(np.sum((raw['h']>=o+round(a*1e9))&(raw['h']<=o+round(b*1e9))))
   summary.append(dict(case=k,start=a,end=b,anchor_s=(t0-o)*1e-9,last_s=z['t_s'],matched_samples=len(rows),raw_samples_in_requested_window=expected,pose_match_coverage=len(rows)/expected if expected else '',M_lat_mm=z['M_lat_mm'],C_lat_mm=z['C_lat_mm'],M_ptp_mm=ptp[0],C_ptp_mm=ptp[1],M_path_mm=abs(dd[:,0]).sum(),C_path_mm=abs(dd[:,1]).sum(),GT_motion_lat_mm=z['GT_motion_lat_mm'],motion_error_lat_mm=z['motion_error_lat_mm'],origin_error_lat_mm=z['origin_error_lat_mm'],D_last_s=lastd['t_s'] if lastd else '',D_net_lat_mm=lastd['D_net_lat_mm'] if lastd else '',D_feedback_lat_mm=lastd['D_feedback_lat_mm'] if lastd else '',D_identity_max_mm=max([q['identity_error_mm'] for q in valid],default='')))
   # One scan per physical timestamp; fixed axis, GT only where independent.
   scans={float(q['measurement_t_s']):q for q in ndt if q['case']==k and q['model']=='ESKF' and a<=float(q['measurement_t_s'])<=b}
   if k not in ('sim_closed','fault') or len(scans)<4:continue
   tt=np.array(sorted(scans));q=[scans[t] for t in tt];g=interp(tt,ts,gt[:,:2],.15);zxy=np.array([[float(v['ndt_x']),float(v['ndt_y'])] for v in q]);err=(zxy-g)@n;good=np.isfinite(err);err=err[good];tt=tt[good]
   if len(err)<4:continue
   centered=err-err.mean();var=float(centered@centered/len(err));lagmax=min(len(err)//4,20);acf=[float(centered[:-i]@centered[i:]/(len(err)-i)/var) if var>0 else 0 for i in range(1,lagmax+1)]
   # Sensitivity, not a fitted effective sample size. Tapered estimate is descriptive.
   factor=1+2*sum((1-(i+1)/(lagmax+1))*v for i,v in enumerate(acf));neff=len(err)/max(1.,factor)
   dct=dict(case=k,start=a,end=b,n=len(err),mean_lat_mm=err.mean()*1000,std_lat_mm=err.std()*1000,rms_lat_mm=np.sqrt(np.mean(err**2))*1000,lag1_acf=acf[0],taper_lags=lagmax,descriptive_neff=neff)
   for rho in (0,.05,.1,.25,.5):dct[f'neff_rho_{rho}']=len(err)/(1+(len(err)-1)*rho)
   for i,vv in enumerate(acf,1):dct[f'acf_{i}']=vv
   ndtstats.append(dct)
   for tt1,er in zip(tt,err):ndtrows.append(dict(case=k,start=a,end=b,t_s=tt1,ndt_gt_lat_mm=er*1000))
 write('ORIGIN_SOURCE_BUDGET.csv',sources);write('WINDOW_DECOMPOSITION.csv',summary);write('RELATIVE_MOTION.csv',motion);write('ABSOLUTE_REVISION.csv',revision);write('CROSS_COVARIANCE.csv',cross);write('MATCHED_EVENTS.csv',published);write('NDT_ERROR_MODEL.csv',ndtstats);write('NDT_GT_ERRORS.csv',ndtrows)
 print('windows',len(summary),'matched rows',len(published),'NDT windows',len(ndtstats))
if __name__=='__main__':main()
