"""Final replay event ledger from native prediction and update probes."""
from score import *
import importlib.util
os.environ['FA72_DIR']=str(Path.cwd())
path=Path(__file__).resolve().parents[2]/'FA72/tools/clone_diag.py'
spec=importlib.util.spec_from_file_location('clone',path);mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
lever=np.array([1.465,-.172,.353])
wins=[(78,97),(123,140.59),(192.72,199.5),(193.22,198.42),(229.15,253.06),(378.47,411.44)]
rows=[];velocity=[]
for k in ['sim_closed','fault']:
 o=O[k];events={}
 with open(f'{k}_C_publish.bin','rb') as f,mod.mmap.mmap(f.fileno(),0,access=mod.mmap.ACCESS_READ) as buf:
  for tx,steps in mod.transactions(buf):
   for eid,et,kind,step,ops in steps:
    t=(et-o)*1e-9
    if not any(a<=t<=b for a,b in wins):continue
    p=step['P0'];items=[]
    for j,(source,m) in enumerate(ops):
     if source=='ESKF_UPD:LIDAR' and j+1<len(ops) and ops[j+1][0]=='ESKF_UPD:LIDAR' and np.max(abs(ops[j+1][1]['P0']-m['P0']))<1e-12:continue
     if np.max(abs(m['P0']-p))>1e-9:continue
     if source.startswith('ESKF_UPD:') and not m['status'][0,0]:continue
     x0,x1=m['x0'],m['x1'];R0,R1=m['R0'],m['R1']
     dp=(x1[0]-R1@lever)-(x0[0]-R0@lever)
     dv=x1[1]-x0[1]
     items.append((source.split(':',1)[-1],dp[:2],dv[:2]));p=m['P1']
    if np.max(abs(p-step['P1']))<1e-8:events[eid]=(t,items)
 for a,b in wins:
  u,n=axis(np.interp(a,ts,gy));groups=collections.defaultdict(list)
  for t,items in events.values():
   if a<=t<=b:
    for src,dp,dv in items:groups[src].append((dp@u,dp@n,dv@u,dv@n))
  for src,v in groups.items():
   v=np.array(v)
   rows.append(dict(case=k,start=a,end=b,source=src,count=len(v),rear_lon_mm=v[:,0].sum()*1000,
    rear_lat_mm=v[:,1].sum()*1000,imu_vel_lon_change=v[:,2].sum(),imu_vel_lat_change=v[:,3].sum(),
    abs_rear_lat_mm=abs(v[:,1]).sum()*1000))
 z=np.load(f'{k}_C_state.npz');s=np.load(f'../FA73/{k}_sensors.npz')['0']
 h=z['t'];t=(h-o)*1e-9;j=np.searchsorted(s[:,1].astype('i8'),h,side='right')-1
 valid=(j>=0)&((h-s[j.clip(0),1])<25000000)
 j=j.clip(0,len(s)-1)
 vr=np.einsum('nji,nj->ni',z['R'],z['x'][:,1])-np.cross(s[j,2:5]-z['x'][:,2],lever)
 for a,b in wins:
  m=valid&(t>=a)&(t<=b)
  if m.any():velocity.append(dict(case=k,start=a,end=b,n=m.sum(),vx_mean_mmps=vr[m,0].mean()*1000,
   vy_median_mmps=np.median(vr[m,1])*1000,vy_rms_mmps=rms(vr[m,1])*1000,vz_rms_mmps=rms(vr[m,2])*1000))
save('EVENT_BUDGET',rows);save('VELOCITY_BUDGET',velocity)
