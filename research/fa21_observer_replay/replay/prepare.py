import sys,numpy as np,csv
from scipy.spatial.transform import Rotation as R
from pathlib import Path
F=Path(sys.argv[1]);s=np.load(F/'Seed.npz');d=np.load(F/'NDT.npz');nd=dict(zip(d['t'],d['x']))
seed=next(csv.reader(open(F/'seed_trace.csv')));seed=next(iter(list([])),None)
f=csv.reader(open(F/'seed_trace.csv'));next(f);s0=next(f)
it=csv.reader(open(F/'event_trace.csv'));next(it);next(it);a=next(it);b=next(it)
assert int(s0[3])==int(a[1])==s['t'][0]
imu=np.array(a[39:45],float);om=s['x'][0,10:];bg=imu[:3]-om
v=np.array(a[23:26],float);dt=(int(b[1])-int(a[1]))*1e-9
ba=imu[3:]-(R.from_quat(s0[8:12])*R.from_rotvec(.5*dt*om)).inv().apply((np.array(b[23:26],float)-v)/dt+[0,0,9.80665])
print(bg,ba)
import itertools
with open('events.in','w') as out:
 print(a[1],*a[11:14],*v,*s0[8:12],*bg,*ba,*imu,*s0[12:],file=out)
 for r in itertools.chain([b],it):
  u=int(r[1]);k=r[0]
  vals=nd[u] if k=='LIDAR' else r[39:41] if k=='WHEEL' else r[39:45]
  print(k,u,r[48],r[7],r[50],*r[11:14],*r[23:26],*vals,file=out)
