"""Score frozen and live streams on each output's own unmodified Header."""
from score import *
from mcap.reader import make_reader
import struct
rows=[];coverage=[]
for k in ['sim_closed','fault']:
 o=O[k]; streams={}
 for arm,base,tag in [('Soft',D.parent/'FA74B_20261228','REF'),('FA73',D.parent/'FA73','hold'),('FA74B',D.parent/'FA74B_20261228','DIR'),('FA75',D,'C')]:
  for i,name in enumerate(['Raw','D','Seed','C20']):
   p=base/f'{k}_{tag}_pub{i}.npz'
   if not p.exists():continue
   z=np.load(p);streams['frozen_'+arm+'_'+name]=z['h'],z['x'][:,:2],z['x'][:,7:9]
 for arm,base in [('FA74B',D.parent/'FA74B_20261228'),('FA75',D)]:
  topics={'/A/odom':'Raw','/A/shadow/D':'D','/A/seed_odom':'Seed','/A/shadow/C20':'C20'}
  data=collections.defaultdict(list)
  for file in sorted((base/f'closed_v3_{k}/ros_full/bag').glob('*.mcap')):
   with file.open('rb') as f:
    for _,ch,m in make_reader(f,validate_crcs=True).iter_messages(topics=list(topics)):
     sec,ns=struct.unpack_from('<iI',m.data,4)
     data[ch.topic].append((sec*10**9+ns,*struct.unpack_from('<2d',m.data,36),*struct.unpack_from('<2d',m.data,380)))
  for topic,name in topics.items():
   z=data[topic]
   if not z:continue
   h=np.array([r[0] for r in z],dtype='i8');x=np.array([r[1:] for r in z])
   streams['closed_'+arm+'_'+name]=h,x[:,:2],x[:,2:]
 vgt=np.gradient(gt[:,:2],ts,axis=0);speed=np.linalg.norm(vgt,axis=1)
 wins=windows(k)+[('high',a,b) for a,b in runs(ts,speed>=25,.3)]
 for label,(h,p,v) in streams.items():
  t=(h-o)*1e-9
  coverage.append(dict(case=k,stream=label,n=len(t),duplicates=len(h)-len(np.unique(h)),negative=sum(np.diff(h)<0),first=t[0],last=t[-1],max_gap_ms=np.diff(t).max()*1e3))
  if label.endswith(('Seed','C20')):continue
  g=interp(t,ts,gt[:,:2],.15);a=interp(t,ts,np.unwrap(gy),.15);vg=interp(t,ts,vgt,.15)
  U=np.c_[np.cos(a),np.sin(a)];N=np.c_[-np.sin(a),np.cos(a)]
  speed_t=np.linalg.norm(vg,axis=1);e=p-g;lat=(e*N).sum(1)
  ok=np.isfinite(e).all(1)&np.isfinite(a)
  for kind,l,r in [('all',0,412),('low',0,412),('fast',0,412)]+wins:
   m=ok&(t>=l)&(t<=r)
   if kind=='low':m&=speed_t<=8
   if kind=='fast':m&=speed_t>=25
   ix=np.flatnonzero(m)
   if len(ix)<2:continue
   j=np.flatnonzero(m[:-1]&m[1:]&(np.diff(t)<.05)&(np.diff(t)>0))
   if not len(j):continue
   u,n=axis(np.interp(l,ts,gy));rel=p[ix]-p[ix[0]]
   dt=np.diff(t)[j];step=abs(lat[j+1]-lat[j])*1000
   dv=(v[:,0,None]*U+v[:,1,None]*N)
   integral=np.sum((dv[j+1]+dv[j])*.5*dt[:,None],axis=0)
   move=(p[j+1]-p[j]).sum(0)
   rows.append(dict(case=k,stream=label,kind=kind,start=l,end=r,n=len(ix),xy_rms_mm=rms(e[ix])*1000,
     fixed_lat_err_ptp_mm=np.ptp(e[ix]@n)*1000,fixed_lat_ptp_mm=np.ptp(rel@n)*1000,fixed_lon_ptp_mm=np.ptp(rel@u)*1000,
     moving_lat_err_ptp_mm=np.ptp(lat[ix])*1000,lat_step_max_mm=step.max(),lat_step_p99_mm=np.percentile(step,99),
     step_time=t[j[step.argmax()]+1],net_lon_mm=rel[-1]@u*1000,gt_lon_mm=(g[ix[-1]]-g[ix[0]])@u*1000,
     vx_error_rms=rms(v[ix,0]-(vg[ix]*U[ix]).sum(1)),vy_error_rms=rms(v[ix,1]-(vg[ix]*N[ix]).sum(1)),
     velocity_integral_gap_mm=np.linalg.norm(move-integral)*1000,path_m=np.linalg.norm(p[j+1]-p[j],axis=1).sum(),
     excursion_m=np.linalg.norm(rel,axis=1).max(),entry_mm=np.linalg.norm(e[ix[0]])*1000,exit_mm=np.linalg.norm(e[ix[-1]])*1000))
save('UNIFIED',rows);save('COVERAGE',coverage)
