import sys,struct,csv,collections
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
D=Path(__file__).resolve().parent;sys.path.insert(0,str(D.parent/'FA70_20261228'))
from analyze import O,ts,gt,gy,interp,axis,rms,pct
W=dict(sim_closed=(193.22,198.42),fault=(193.22,198.42),l44=(155,182.9),l7=(1001,1168))
def read(path):
 d=collections.defaultdict(list)
 with open(path,'rb') as f:
  while b:=f.read(24):
   r,t,i,n=struct.unpack('<qqii',b);v=f.read(n)
   if i in (0,1):
    d[i].append((t,(*struct.unpack_from('<7d',v,36),*struct.unpack_from('<6d',v,380))))
 return {i:(np.array([z[0] for z in v],dtype='i8'),np.array([z[1] for z in v])) for i,v in d.items()}
out=[];checks=[]
for k,(a,b) in W.items():
 for mode in ['baseline','mean','cov']:
  if mode=='baseline':
   x=np.load(D.parent/'FA69_20261228'/f'{k}_A1.npz');h=x['h'];v=x['x']
   yaw=np.unwrap(Rotation.from_quat(v[:,3:7]).as_euler('ZYX')[:,0]);p=v[:,:2]
  else:
   h,v=read(D/f'{k}_cf_{mode}.cdr')[1];p=v[:,:2]
   yaw=np.unwrap(Rotation.from_quat(v[:,3:7]).as_euler('ZYX')[:,0])
  t=(h-O[k])*1e-9
  if mode=='baseline':base_h=h.copy();base_p=p.copy()
  else:
   common,ii,jj=np.intersect1d(base_h,h,return_indices=True)
   pre=common<O[k]+round(a*1e9)
   checks.append(dict(case=k,mode=mode,common_pre=int(pre.sum()),pre_max_m=float(np.max(abs(base_p[ii[pre]]-p[jj[pre]]))) if pre.any() else ''))
  u,n=axis(float(np.interp(a,t,yaw)))
  for phase,lo,hi in [('entry',a-.1,a),('stop',a,b),('exit_0.1',b,b+.1),('exit_0.5',b,b+.5),('exit_2',b,b+2),('after_10',b+2,b+10)]:
   ix=np.flatnonzero((t>=lo)&(t<=hi))
   if len(ix)<2:continue
   q=p[ix];dt=t[ix];rel=q-q[0];lat=rel@n;lon=rel@u
   g=interp(dt,ts,gt[:,:2],.15) if k in ('sim_closed','fault') else None
   err=q-g if g is not None else None
   e=err@n if err is not None else lat
   out.append(dict(case=k,mode=mode,phase=phase,start=lo,end=hi,n=len(ix),
     lat_ptp_mm=np.ptp(lat)*1000,lat_net_mm=lat[-1]*1000,lon_net_mm=lon[-1]*1000,
     lat_step_max_mm=np.max(abs(np.diff(e)))*1000,
     lat_error_ptp_mm=np.ptp(e)*1000,
     baseline_samples=int(np.sum((base_h>=O[k]+round(lo*1e9))&(base_h<=O[k]+round(hi*1e9)))),
     sample_ratio=len(ix)/max(1,int(np.sum((base_h>=O[k]+round(lo*1e9))&(base_h<=O[k]+round(hi*1e9))))),
     lat_path_mm=np.sum(abs(np.diff(lat)))*1000,
     xy_rms_mm=rms(err)*1000 if err is not None else '',
     reference='SIM GT' if err is not None else 'relative only'))
for fn,rs in [('COUNTERFACTUAL.csv',out),('COUNTERFACTUAL_ENTRY.csv',checks)]:
 with open(D/fn,'w',newline='') as f:w=csv.DictWriter(f,fieldnames=rs[0]);w.writeheader();w.writerows(rs)
