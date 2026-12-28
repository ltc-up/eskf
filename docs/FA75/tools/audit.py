from pathlib import Path
import numpy as np,sys,os,csv,struct,collections
D=Path.cwd();F=D.parent/'FA74';R=Path.home()/'flyagle/eskf_localizer'
sys.path.insert(0,str(R/'docs/FA74/tools'))
from score import *
wins=[(0,412),(78,97),(123,140.59),(192.72,199.5),(193.22,198.42),(198.445,199.5),(229.15,253.06),(378.47,411.44)]
def path(k,arm):
 return (D if arm in ['H','DIR','REF'] else F)/f'{k}_{arm}_pub'
def read(k,arm,i):
 z=np.load(str(path(k,arm))+str(i)+'.npz');return z['h'],z['x']
def score(k,arm,h,x):
 t=(h-O[k])*1e-9;g=interp(t,ts,gt[:,:2],.15);e=(x[:,:2]-g)*1000;ang=interp(t,ts,gy,.15)
 for a,b in wins:
  m=(t>=a)&(t<=b)&np.isfinite(e).all(1)
  u,n=axis(np.interp(a,ts,gy));l=e[m]@n
  mov=np.sum(e[m]*np.c_[-np.sin(ang[m]),np.cos(ang[m])],axis=1)
  yield dict(case=k,arm=arm,start=a,end=b,n=m.sum(),first=t[m][0],last=t[m][-1],xy_rms=rms(e[m]),fixed_ptp=np.ptp(l),moving_ptp=np.ptp(mov),entry=l[0],exit=l[-1],max_step=abs(np.diff(l)).max(),min_t=t[m][l.argmin()],max_t=t[m][l.argmax()],lon_net=np.diff(x[m][:,[0,1]][[0,-1]],axis=0)[0]@u*1000,gt_lon=(g[m][-1]-g[m][0])@u*1000)
