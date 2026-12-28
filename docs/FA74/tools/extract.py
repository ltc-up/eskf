"""Extract published state and native diagnostic probes without altering headers."""
from pathlib import Path
import os,sys,mmap,csv
import numpy as np
D=Path(os.environ['D']);sys.path.insert(0,str(D.parent/'FA71_20261228'))
from analyze_full import records
k=sys.argv[1];states=[];lidar={}
with (D/f'{k}_C_publish.bin').open('rb') as f,mmap.mmap(f.fileno(),0,access=mmap.ACCESS_READ) as buf:
 for a,b,t,e,tx,et,kind,_ in records(buf,decode=False):
  if kind not in ('PUBLISH_RAW','ESKF_UPD:LIDAR'):continue
  m=next(records(buf,a,b))[-1]
  if kind=='PUBLISH_RAW':states.append((t,m['x'],m['R'],m['P']))
  elif m['status'][0,0] and m['r'].size:
   r=m['r'].ravel();S=m['S'];R=m['R']
   lidar[t]=[float(r@np.linalg.solve(S,r)),*np.diag(R),*r]
np.savez(D/f'{k}_C_state.npz',t=np.array([s[0] for s in states],dtype='i8'),
 x=np.array([s[1] for s in states]),R=np.array([s[2] for s in states]),P=np.array([s[3] for s in states]),Pdiag=np.array([np.diag(s[3]) for s in states]))
if lidar:
 t=sorted(lidar);np.savez(D/f'{k}_C_lidar.npz',t=np.array(t,dtype='i8'),v=np.array([lidar[i] for i in t]))
with (D/f'{k}_C_mode.csv').open('w') as f:
 w=csv.writer(f);w.writerow(['t_ns','reason','active','speed','translation'])
 for line in (D/f'{k}.C.log').read_text(errors='replace').splitlines():
  if line.startswith('NHC_STATUS,'):
   a=line.split(',');w.writerow([a[1],a[4],int(a[4]=='5'),a[5],a[6]])
