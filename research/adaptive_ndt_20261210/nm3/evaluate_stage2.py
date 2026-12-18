#!/usr/bin/env python3
"""Evaluate frozen NM3 Stage2b actual alignments against same Header GT, after optimization."""
import csv,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
ROOT=Path(sys.argv[1]);rows=[json.loads(l) for l in (ROOT/'results/stage2b_alignment.jsonl').open()]
if len(rows)!=32 or len({(r['dataset'],r['frame'],r['mode']) for r in rows})!=32:raise ValueError('incomplete Stage2b')
CAP={'T8':Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e2_2026-12-10/eskf_ndt_omp_t8_pass1_retry1/capture/capture_index.csv'),'E1':Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt/capture/capture_index_precise.csv')}
cap={tag:{int(r['physical_frame_id']):r for r in csv.DictReader(path.open())} for tag,path in CAP.items()}
e1gt={int(r['frame']):r for r in csv.DictReader(open('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/analysis/gt_pairs.csv'))}
sys.path.insert(0,'/home/ltc/flyagle/eskf_localizer/research/adaptive_ndt_20261210')
import e1_geometry
t,p,q,_,_=e1_geometry.gt()
t8ids=sorted({r['frame'] for r in rows if r['dataset']=='T8'});qt=np.array([int(cap['T8'][frame]['header_ns'])*1e-9 for frame in t8ids]);idx=np.searchsorted(t,qt).clip(1,len(t)-1)
if np.any(t[idx]-t[idx-1]>.03):raise ValueError('GT interpolation gap')
gp=np.column_stack([np.interp(qt,t,p[:,j]) for j in range(3)]);gq=Slerp(t,Rotation.from_quat(q))(qt)
t8gt={frame:(gp[i],gq[i]) for i,frame in enumerate(t8ids)}

def truth(tag,frame):
 if tag=='T8':return t8gt[frame]
 r=e1gt[frame]
 return np.array([float(r['gt_'+a]) for a in 'xyz']),Rotation.from_quat([float(r['gt_q'+a]) for a in 'xyzw'])

def errors(pos,rot,gtpos,gtrot):
 tangent=gtrot.apply([1,0,0])[:2];tangent/=np.linalg.norm(tangent);lat=np.array([-tangent[1],tangent[0]]);d=pos[:2]-gtpos[:2]
 yaw=(rot*gtrot.inv()).as_euler('xyz',degrees=True)[2]
 return dict(lat_m=float(d@lat),long_m=float(d@tangent),xy_m=float(np.linalg.norm(d)),yaw_deg=float(yaw))
allout=[]
by={(r['dataset'],r['frame'],r['mode']):r for r in rows}
for tag,frame in sorted({(r['dataset'],r['frame']) for r in rows}):
 c=cap[tag][frame];gtpos,gtrot=truth(tag,frame)
 npos=np.array([float(c['match_'+a]) for a in 'xyz']);nrot=Rotation.from_quat([float(c['match_q'+a]) for a in 'xyzw'])
 err_native=errors(npos,nrot,gtpos,gtrot)
 err={}
 for mode in ('pf0','pf1b'):
  r=by[(tag,frame,mode)];err[mode]=errors(np.asarray(r['t']),Rotation.from_quat(r['q']),gtpos,gtrot)
 window='T8' if tag=='T8' else 'E1-'+str(e1gt[frame]['window'])
 d=dict(dataset=tag,frame=frame,window=window,header_ns=int(c['header_ns']),native=err_native,pf0_reference=err['pf0'],pf1b=err['pf1b'],
   a0_minus_pf1b_abs_lat_m=abs(err_native['lat_m'])-abs(err['pf1b']['lat_m']),pf0_minus_pf1b_abs_lat_m=abs(err['pf0']['lat_m'])-abs(err['pf1b']['lat_m']),
   a0_minus_pf1b_xy_m=err_native['xy_m']-err['pf1b']['xy_m'],a0_minus_pf1b_abs_yaw_deg=abs(err_native['yaw_deg'])-abs(err['pf1b']['yaw_deg']),
   pf0_success=by[(tag,frame,'pf0')]['optimizer_success'],pf1b_success=by[(tag,frame,'pf1b')]['optimizer_success'],
   pf0_status=by[(tag,frame,'pf0')]['optimizer_message'],pf1b_status=by[(tag,frame,'pf1b')]['optimizer_message'],
   pf0_time_ms=by[(tag,frame,'pf0')]['time_ms'],pf1b_time_ms=by[(tag,frame,'pf1b')]['time_ms'])
 allout.append(d)
cols=['dataset','frame','window','header_ns','a0_minus_pf1b_abs_lat_m','pf0_minus_pf1b_abs_lat_m','a0_minus_pf1b_xy_m','a0_minus_pf1b_abs_yaw_deg','pf0_success','pf1b_success','pf0_status','pf1b_status','pf0_time_ms','pf1b_time_ms']
for name in ['native','pf0_reference','pf1b']:
 for k in ['lat_m','long_m','xy_m','yaw_deg']:cols.append(name+'_'+k)
with (ROOT/'results/stage2b_gt_paired.csv').open('w') as f:
 w=csv.DictWriter(f,fieldnames=cols);w.writeheader();
 for r in allout:
  v={k:r[k] for k in cols if k in r}
  for name in ['native','pf0_reference','pf1b']:
   for k in ['lat_m','long_m','xy_m','yaw_deg']:v[name+'_'+k]=r[name][k]
  w.writerow(v)
arr=np.array([r['a0_minus_pf1b_abs_lat_m'] for r in allout]);yaw=np.array([r['a0_minus_pf1b_abs_yaw_deg'] for r in allout]);xy=np.array([r['a0_minus_pf1b_xy_m'] for r in allout]);success=sum(r['pf1b_success'] for r in allout)
summary=dict(n=len(allout),pf1b_optimizer_success=success,pf0_reference_optimizer_success=sum(r['pf0_success'] for r in allout),a0_minus_pf1b_abs_lat_median_m=float(np.median(arr)),a0_minus_pf1b_xy_median_m=float(np.median(xy)),a0_minus_pf1b_abs_yaw_median_deg=float(np.median(yaw)),
 improve_5cm=sum(arr>=.05),worsen_10cm=sum(arr<=-.10),improvement_windows_5cm=sorted({r['window'] for r in allout if r['a0_minus_pf1b_abs_lat_m']>=.05}),
 error_spike_xy_over_half_m=sum(r['pf1b']['xy_m']-r['native']['xy_m']>.5 for r in allout),by_frame=allout,
 gate2_pass=bool(success>=15 and np.median(arr)>=.01 and sum(arr<=-.10)==0 and len({r['window'] for r in allout if r['a0_minus_pf1b_abs_lat_m']>=.05})>=2 and np.median(yaw)>-.02 and sum(r['pf1b']['xy_m']-r['native']['xy_m']>.5 for r in allout)==0))
(ROOT/'results/stage2b_summary.json').write_text(json.dumps(summary,indent=2,default=lambda z:z.item() if isinstance(z,np.generic) else str(z))+'\n')
print(json.dumps({k:v for k,v in summary.items() if k!='by_frame'},indent=2,default=lambda z:z.item() if isinstance(z,np.generic) else str(z)))
for r in allout:print(r['dataset'],r['frame'],r['window'],'native_lat',round(r['native']['lat_m']*100,1),'pf1b_lat',round(r['pf1b']['lat_m']*100,1),'gain_cm',round(r['a0_minus_pf1b_abs_lat_m']*100,1),'success',r['pf1b_success'])
