from pathlib import Path
import sys,numpy as np
sys.path.insert(0,str(Path.cwd().parent/'FA70_20261228'))
from analyze import gt,ts,O
v=np.linalg.norm(np.diff(gt[:,:2],axis=0),axis=1)/np.diff(ts)
with open('strict.txt','w') as f:
 for i,j in np.flatnonzero(np.diff(np.r_[0,(v<.001).astype(int),0])).reshape(-1,2):
  if ts[j]-ts[i]>.3:
   print(ts[i],ts[j])
   print(*(O['fault']+round(ts[h]*1e9) for h in (i,j)),file=f)
