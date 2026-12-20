import os,json,csv,numpy as np
from scipy.spatial.transform import Rotation
from scipy.integrate import cumulative_trapezoid
import matplotlib.pyplot as plt
from pathlib import Path
U=Path(os.environ['U']);wins=json.load(open(U/'windows.json'));start=wins['lap0'][0]
g=np.arange(0,wins['lap7'][1]-start,10000000);horizons=[1,2,5,10,20,50,100,200,500]
def writer(f,h):
 w=csv.writer(open(f+'.csv','w'),lineterminator='\n');w.writerow(h.split());return w
w=writer('scales','mode ms scope stride axis n mean rms abs50 abs95 abs99 absmax ac1step ac1span crossings longest_s')
s=writer('spatial','mode lap bin_m n lon_mean lat_mean xy95')
a=writer('runs','mode ms axis start_ns end_ns sign peak_m')
fig,axs=plt.subplots(1,3,figsize=(12,4))
for mode in ['A','B','C20','Seed']:
 d=np.load(U/(mode+'.npz'));x=d['x'];t=d['t']-start
 def interp(x):return np.interp(g,t,x) if x.ndim==1 else np.array([np.interp(g,t,z) for z in x.T]).T
 R=Rotation.from_quat(x[:,3:7]);p=interp(x[:,:2]);v=interp(R.apply(x[:,7:10])[:,:2])
 z=p-cumulative_trapezoid(v,dx=.01,axis=0,initial=0)
 if mode=='A':
  yaw=interp(np.unwrap(R.as_euler('xyz')[:,2]));speed=interp(x[:,7]);rate=interp(x[:,12])
  from scipy.spatial import cKDTree
  ref=p[g<wins['lap0'][1]-start];arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(ref,axis=0),axis=1))]
  bins=(arc[cKDTree(ref).query(p)[1]]//50).astype(int)
 curves=[]
 for h in horizons:
  th=(yaw[h:]+yaw[:-h])/2;dx,dy=(z[h:]-z[:-h]).T;c=np.cos(th);b=np.sin(th)
  r=np.c_[dx*c+dy*b,dy*c-dx*b,np.hypot(dx,dy)]
  mid=g[:-h]+start+h*5000000;fast=speed[h//2:h//2+len(r)]>30;om=abs(rate[h//2:h//2+len(r)])
  scopes={'all':mid>0,'fast':fast,'bend':fast&(om>.08),'straight':fast&(om<.03),'slow':~fast}
  for k,(l,u) in wins.items():
   mask=(g[:-h]+start>=l)&(g[h:]+start<u);scopes[k]=mask
   if h==10:
    for i in np.unique(bins):
     x=r[mask&(bins[5:-5]==i)]
     if len(x):s.writerow([mode,k,50*i,len(x),*x[:,:2].mean(0),np.percentile(x[:,2],95)])
  curves.append(np.percentile(abs(r[fast]),95,axis=0))
  for k,m in scopes.items():
   for step in sorted({1,h}):
    ids=np.flatnonzero(m&(np.arange(len(m))%step==0))
    for j,key in enumerate(['lon','lat','xy']):
     q=r[ids,j];br=np.flatnonzero((np.diff(ids)!=step)|(np.signbit(q[1:])!=np.signbit(q[:-1])))+1
     def corr(lag):
      ix=np.flatnonzero(m[:-lag]&m[lag:]&(np.arange(len(m)-lag)%step==0))
      return np.corrcoef(r[ix,j],r[ix+lag,j])[0,1] if len(ix)>2 and lag>=step else ''
     cross=sum((np.diff(ids)==step)&(np.signbit(q[1:])!=np.signbit(q[:-1])))
     w.writerow([mode,h*10,k,step,key,len(q),q.mean(),np.mean(q*q)**.5,*np.percentile(abs(q),[50,95,99,100]),corr(1),corr(h),cross if j<2 else '',np.diff(np.r_[0,br,len(q)]).max()*step*.01 if j<2 else ''])
     if k=='all' and j<2 and step==1:
      bad=abs(q)>=np.percentile(abs(q),95)
      for l,u in np.flatnonzero(np.diff(np.r_[False,bad,False])).reshape(-1,2):
       if u-l>=10:a.writerow([mode,h*10,key,mid[l],mid[u-1],np.sign(q[l]),max(abs(q[l:u]))])
 for ax,v,k in zip(axs,np.array(curves).T,['Longitudinal','Lateral','XY']):
  ax.loglog(np.array(horizons)*10,v*1000,'o-',label=mode);ax.set_title(k);ax.set_xlabel('Span (ms)');ax.grid(alpha=.3)
axs[0].set_ylabel('Absolute P95 (mm), vx > 30 m/s');axs[2].legend();fig.tight_layout();fig.savefig('scales.png')
