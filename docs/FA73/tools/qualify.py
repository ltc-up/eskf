"""Causal 100 Hz evidence stream in recorded receive order, no trajectory input."""
import numpy as np,sys
from scipy.ndimage import uniform_filter1d
O=dict(sim_closed=1798110232532066000,fault=1798110232532066000,l44=1763205419863639180,l7=1791984957733924379)
def avg(x,n):
 return uniform_filter1d(x,n,axis=0,origin=(n-1)//2,mode='nearest')
def qualify(k,tag="real"):
 o=O[k];z=dict(np.load(k+'_sensors.npz'))
 t=np.arange(0,int((z['0'][-1,0]-o)/1e7)+1)*.01
 def last(i,ttl):
  r=z[str(i)];j=np.searchsorted((r[:,0]-o)*1e-9,t,'right')-1
  age=t-(r[j,1]-o)*1e-9
  return r[j.clip(0),2:],(j>=0)&(age>=0)&(age<=ttl)&np.isfinite(r[j,2:]).all(1)
 imu,fi=last(0,.05);w,fw=last(3,.15);v,fv=last(1,.10);status,fs=last(2,.25);p,fp=last(7,.4)
 if k=='fault':
  h=(z['2'][:,1]-o)*1e-9
  for a,b in [(.1,46.13),(76.54,97.54),(122.5,140.59),(192.72,198.42),(228.65,253.06),(377.97,412)]:
   z['2'][(h>=a)&(h<=b),2]=1
  status,fs=last(2,.25)
 norm=lambda x: np.linalg.norm(x,axis=1)
 opt=fv&fs&(status[:,0]==0)
 wheel=np.max(abs(w),axis=1)
 # Difference between two trailing disjoint scan averages. Only vetoes motion.
 q=avg(p,50);delta=norm(q-np.vstack([np.repeat(q[:1],50,axis=0),q[:-50]]))
 acc=norm(avg(imu[:,3:],5)-avg(imu[:,3:],35))
 quiet=fi&(norm(imu[:,:3])<.015)&(acc<.12)&(abs(norm(imu[:,3:])-9.81)<.25)
 if tag=="hold":fp=fp&(avg(fp.astype(float),100)>.9999)
 ready=quiet&fw&(wheel<=.05)&np.where(opt,norm(v)<.015,fp&(delta<.06))
 # Require continuous agreement. Withdraw immediately on conflict or stale data.
 mode=avg(ready.astype(float),50)>.99999
 mode[:50]=False
 if tag=="hold":
  # Weak conflicts need to persist for a complete sensor evidence window.
  # Strong IMU departure, speed or missing evidence always vetoes immediately.
  veto=(~fi)|(~fw)|(wheel>.05)|np.where(opt,norm(v)>=.015,~fp)
  veto|=(norm(imu[:,:3])>=.015)|(abs(norm(imu[:,3:])-9.81)>=.25)|(acc>=.24)
  veto|=(avg((acc>=.12).astype(float),10)>.999)|(~opt&((delta>=.12)|(avg((delta>=.06).astype(float),50)>.999)))
  for i in range(1,len(mode)):
   mode[i]=(mode[i] or mode[i-1]) and not veto[i]
 stem=k if tag=="real" else k+"_"+tag
 np.savez(stem+'_gate',t=t,wheel=wheel,opt=opt,v=norm(v),delta=delta,acc=acc,quiet=quiet,ready=ready,mode=mode)
 with open(stem+'.txt','w') as f:
  for i,j in np.flatnonzero(np.diff(np.r_[False,mode,False])).reshape(-1,2):
   print(k,i/100,j/100)
   print(o+i*10000000,o+j*10000000,file=f)
if __name__=='__main__':
 for k in O:qualify(k,sys.argv[1] if len(sys.argv)>1 else "real")
