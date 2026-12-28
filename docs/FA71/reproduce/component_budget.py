import mmap,csv,collections
import numpy as np,yaml
from analyze_full import D,ORIG,records,index,J,rear,setup_axes,axis_at,groups,qgroups,terms
from windows71 import matches
setup_axes()
agg=collections.defaultdict(lambda:collections.defaultdict(float))
for k,o in ORIG.items():
 l=np.array(yaml.safe_load((D/f'{k}.yaml').read_text())['/**']['ros__parameters']['extrinsics']['imu_bosch'][:3])
 with open(D/f'{k}_eskf.bin','rb') as f,mmap.mmap(f.fileno(),0,access=mmap.ACCESS_READ) as buf:
  for et,a,b in index(buf):
   t=(et-o)*1e-9;keys=matches(k,t)
   if not keys:continue
   n=axis_at(k,t)
   for _,_,ts,e,tx,et,kind,m in records(buf,a,b):
    if kind!='ESKF_PRED':continue
    F,G,Q,P0,P1=(m[z] for z in ('F','G','Q','P0','P1'))
    j0=n@J(m['R0'],l);j1=n@J(m['R1'],l);bb=j1@F;bq=j1@G
    dt=F[0,3];x0,x1=m['x0'],m['x1']
    vel=float(n@x0[1]*dt);lever=float(-n@(m['R1']-m['R0'])@l)
    acc=float(n@(x1[0]-x0[0])-vel);dp=vel+acc+lever
    v0=float(j0@P0@j0);v1=float(j1@P1@j1)
    d={'n':1,'mean_velocity_m':vel,'mean_accel_m':acc,'mean_lever_m':lever,
       'mean_total_m':dp,'delta_variance':v1-v0,'inherited_change':-v0}
    for i,ni in enumerate(groups):
     ii=slice(i*3,i*3+3)
     for j in range(i,5):
      jj=slice(j*3,j*3+3);name=ni+'_'+groups[j]
      d[name]=float(bb[ii]@P0[ii,jj]@bb[jj]*(1 if i==j else 2))
    for i,ni in enumerate(qgroups):
     ii=slice(i*3,i*3+3);d['Q_'+ni]=float(bq[ii]@Q[ii,ii]@bq[ii])
    for key in keys:
     for name,val in d.items():agg[key][name]+=val
rows=[dict(case=k,start=a,end=b,**v) for (k,a,b),v in agg.items()]
with (D/'PROP_COMPONENT_SUMMARY.csv').open('w',newline='') as f:
 w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
