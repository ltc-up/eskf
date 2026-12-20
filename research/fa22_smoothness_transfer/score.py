import csv,json
import numpy as np
from scipy.spatial.transform import Rotation as R
from scipy.integrate import cumulative_trapezoid
import matplotlib.pyplot as plt
wins=json.load(open('windows.json'))
def load(f,lo):
 z=np.loadtxt(f); t=np.loadtxt(f,usecols=(0,),dtype='int64')-lo
 assert (np.diff(t)>0).all()
 r=R.from_quat(z[:,4:8])
 return t,np.c_[z[:,1:4],r.apply(z[:,8:11]),z[:,8:11],z[:,11:14]]
def tr(z,t,g):return np.column_stack([np.interp(g,t,y) for y in z.T])
def q(z):return np.percentile(abs(z),95)
with open('shadow.csv','w') as f,open('phases.csv','w') as fout:
 wr=csv.writer(f); pw=csv.writer(fout)
 wr.writerow('win scope mode n chord95_mm xy95_mm pv100_95_mm dvx95_m_s dvy95_m_s dvy99_m_s dvymax_m_s vy_rate95_m_s2'.split());pw.writerow('win phase_ms mode n chord_p95_mm improve_pct'.split())
 for w,(lo,hi) in wins.items():
  data={m:load(w+'.'+m,lo) for m in ('A','C20','D20')}
  t=data["A"][0]; common=t.copy()
  for u,_ in data.values():common=np.intersect1d(common,u)
  print(w, [len(k[0]) for k in data.values()], len(common), flush=True)
  assert len(common) >= min(len(k[0]) for k in data.values())*.995
  data={m:(common,s[np.searchsorted(u,common)]) for m,(u,s) in data.items()}
  t=common
  for u,_ in data.values():assert np.array_equal(t,u)
  start=max(0,t[0]);end=min(hi-lo,t[-1]);g=np.arange(start+20_000_000,end-20_000_000,10_000_000)
  A=tr(data['A'][1],t,g); cls={'all':np.ones(len(g),bool),'fast_turn':(A[:,6]>30)&(abs(A[:,11])>.08)}
  # P95 same-time trajectory difference and regular base_link velocity consistency.
  normal=A[4:,:2]-A[:-4,:2]
  normal=np.c_[-normal[:,1],normal[:,0]]/np.maximum(np.linalg.norm(normal,axis=1,keepdims=True),1e-8)
  for m,(u,s) in data.items():
   z=tr(s,t,g); diff=z-A
   c=np.sum((z[2:-2,:2]-(z[4:,:2]+z[:-4,:2])*.5)*normal,axis=1)
   d=z[:,:2]-cumulative_trapezoid(z[:,3:5],dx=.01,initial=0,axis=0)
   for label,k in cls.items():
    good=k[2:-2:2]; ok=k[5:-5]
    if good.sum()<20:continue
    dv=np.diff(z[:,7])*100
    wr.writerow([w,label,m,good.sum(),q(c[::2][good])*1e3,q(np.linalg.norm(diff[k,:2],axis=1))*1e3,q(np.linalg.norm(d[10:]-d[:-10],axis=1)[ok])*1e3,q(diff[k,6]),q(diff[k,7]),np.percentile(abs(diff[k,7]),99),max(abs(diff[k,7])),q(dv[k[1:]])])
  for ph in range(20):
   g=np.arange(start+(20+ph)*1_000_000,end-20_000_000,20_000_000)
   A=tr(data['A'][1],t,g);d=A[2:,:2]-A[:-2,:2]
   n=np.c_[-d[:,1],d[:,0]]/np.maximum(np.linalg.norm(d,axis=1,keepdims=True),1e-8)
   for m,(u,s) in data.items():
    z=tr(s,t,g);v=q(np.sum((z[1:-1,:2]-.5*(z[:-2,:2]+z[2:,:2]))*n,axis=1))*1000
    if m=='A':base=v
    pw.writerow([w,ph,m,len(n),v,100*(1-v/base)])
z=list(csv.DictReader(open('shadow.csv'))); fig,ax=plt.subplots(1,3,figsize=(13,4))
for m in ('A','C20','D20'):
 r=[v for v in z if v['mode']==m and v['scope']=='all']
 for a,k,y in zip(ax,['chord95_mm','pv100_95_mm','dvy95_m_s'],['20 ms lateral chord P95 [mm]','100 ms XY integral error P95 [mm]','Lateral speed difference vs A P95 [m/s]']):
  a.plot([v['win'] for v in r],[float(v[k]) for v in r],'-o',label=m);a.set_ylabel(y);a.grid(alpha=.3);a.tick_params(axis='x',rotation=49)
ax[0].legend();fig.tight_layout();fig.savefig('shadow.png',dpi=155)

