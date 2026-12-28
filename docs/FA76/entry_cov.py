import sys,mmap,math
import numpy as np
from scipy.spatial.transform import Rotation
from pathlib import Path
from real_windows import E,W,O
sys.path.insert(0,str(E))
from analyze_full import records,index
import yaml
from replay import REF
def skew(x):
 a,b,c=x;return np.array([[0.,-c,b],[c,0.,-a],[-b,a,0.]])
for k in W:
 ex=yaml.safe_load((REF/f'{k}.yaml').read_text())['/**']['ros__parameters']['extrinsics'];L=np.asarray(ex['imu_bosch'][:3])
 with (E/f'{k}_eskf.bin').open('rb') as f,mmap.mmap(f.fileno(),0,access=mmap.ACCESS_READ) as b:
  idx=index(b);tt=np.array([a[0] for a in idx],dtype='i8')
  for l,u in W[k]:
   threshold=O[k]+round(l*1e9);j=np.searchsorted(tt,threshold)
   if j==len(idx):continue
   et,a,z=idx[j];step=list(records(b,a,z))[-1][-1]
   R=step['R1'];state=step['x1'];P=step['P1'];yaw,pitch,roll=Rotation.from_matrix(R).as_euler('ZYX')
   J=np.zeros((6,15));J[:2,:2]=np.eye(2);J[:2,6:9]=(R@skew(L))[:2];J[2,6:9]=[0,math.sin(roll)/math.cos(pitch),math.cos(roll)/math.cos(pitch)]
   J[3:5,3:6]=R.T[:2];J[3:5,6:9]=skew(R.T@state[1])[:2];J[3:5,9:12]=-skew(L)[:2];J[5,11]=1
   A=J@P@J.T;A=(A+A.T)*.5
   np.savez(f'{k}_{l:g}_entry_cov.npz',h=et,P=A,bg=state[2],ba=state[3])
   print(k,l,(et-O[k])/1e9,np.sqrt(A.diagonal()),np.linalg.eigvalsh(A)[0],flush=True)
