import os,numpy as np,csv
from pathlib import Path
from scipy.spatial.transform import Rotation as R
from scipy.integrate import cumulative_trapezoid
U=Path(os.environ['U']);F=next(U.parent.glob('fa17_auto*'))
d=np.loadtxt('replay/pred.dat');g=np.load(F/'vectornav_raw.npz');u=g['gps1__timestamp']-.075
v=g['gps1__velned'][:,[1,0,2]]*[1,1,-1];good=np.isin(np.rint(g['gps1__timestamp']*1e9).astype('i8')-75000000,np.load(U/'epochs_all-usable.npz')['t'])
a=np.load(U/'A.npz');t=d[:,0]*1e-9;h=d[:,1]*1e-9
init=np.loadtxt('replay/starts.dat')
idx=np.searchsorted(init[:,0],d[:,0]);assert np.array_equal(init[idx,0],d[:,0])
q=R.from_quat(init[idx,1:5])
nd=np.load(U/'NDT.npz');idx=np.searchsorted(nd['t'].astype(float),d[:,0]);assert np.array_equal(nd['t'][idx].astype(float),d[:,0])
nq=R.from_quat(nd['x'][idx,3:7])
i=np.searchsorted(u,t)-1;j=np.searchsorted(u,h)
ok=np.array([good[l:r+1].all() and np.diff(u[l:r+1]).max()<.3 for l,r in zip(i,j)])&(d[:,3]>30)
p=cumulative_trapezoid(v,u,axis=0,initial=0)
def integral(t,i):
 dt=(t-u[i])[:,None]
 return p[i]+dt*(v[i]+.5*dt*(v[i+1]-v[i])/(u[i+1]-u[i])[:,None])
ref=q.inv().apply(integral(h,j-1)-integral(t,i))
arm=np.array([3.247,0,.583])
w=csv.writer(open('independent.csv','w'),lineterminator='\n');w.writerow('ms mode n xy_rms lon_mean lat_mean lon_rms lat_rms'.split())
for step in [1,2,4,10,20]:
 m=ok&(d[:,2]==step)
 for name,k in zip(['NDT','P0','P1','P2','P3'],[12,19,29,39,49]):
  ref=(nq if name=="NDT" else q).inv().apply(integral(h,j-1)-integral(t,i))
  x=(d[:,k:k+3]+R.from_quat(d[:,k+3:k+7]).apply(arm)-arm-ref)[m,:2]
  w.writerow([step*50,name,len(x),np.mean((x*x).sum(1))**.5,*x.mean(0),*np.mean(x*x,axis=0)**.5])
