import csv,sys,json,numpy as np
from pathlib import Path
from scipy.spatial.transform import Rotation
from scipy.integrate import cumulative_trapezoid
F=Path(sys.argv[1]);d=np.loadtxt('frozen.tsv',delimiter=',',skiprows=1);t=np.loadtxt('frozen.tsv',delimiter=',',skiprows=1,usecols=0,dtype='int64')
assert np.all(np.diff(t)>0); assert np.isfinite(d).all()
a=np.load(F/'A.npz'); wins=json.load(open(F/'windows.json'));orig=wins['lap0'][0]
q=lambda x:np.percentile(abs(x),95)
rm=lambda x:np.sqrt(np.mean(x*x))
def at(t,x,u):return np.column_stack([np.interp(u-orig,t-orig,y) for y in x.T])
def gvalid(u,t,dt=20_000_000):
 j=np.searchsorted(t,u).clip(1,len(t)-1);return (u>=t[0])&(u<=t[-1])&(t[j]-t[j-1]<=dt)
gc=np.arange(orig+100_000_000,wins['lap7'][1]-100_000_000,10_000_000)
z=at(t,d[:,1:],gc); xa=at(a['t'],a['x'],gc)
bdy=Rotation.from_quat(xa[:,3:7]); hdr=a['t']; x=a['x']
c=at(t,d[:,1:3],hdr);mask=gvalid(hdr,t)&(hdr>=orig)&(hdr<wins['lap7'][1]);print('R0 post-IMU grid vs online A, not same trigger snapshot (mm)',q(np.linalg.norm(c[mask]-x[mask,:2],axis=1))*1000)
p0,p1=z[:,:2],z[:,5:7]; v0,v1=z[:,2:4],z[:,7:9]
yaw=np.unwrap(z[:,4]);fwd=np.c_[np.cos(yaw),np.sin(yaw)]
qual=gvalid(gc,t); fast=(xa[:,7]>30)
ndt={m:r-cumulative_trapezoid(v,dx=.01,axis=0,initial=0) for m,r,v in [('R0',p0,v0),('KX',p1,v1)]}
with open('frozen_metrics.csv','w') as f:
 w=csv.writer(f);w.writerow('scope mode n20 chord95_mm n100 lon100_mean_mm xy100_p95_mm n1s lon1s_mean_mm xy1s_p95_mm relative_xy95_mm'.split())
 masks={'fast':fast,'fast_turn':fast&(abs(xa[:,12])>.08),'fast_straight':fast&(abs(xa[:,12])<.03),**{n:fast&(gc>=l)&(gc<h) for n,(l,h) in wins.items()}}
 refd=p0[4:]-p0[:-4];normal=np.c_[-refd[:,1],refd[:,0]]/np.maximum(np.linalg.norm(refd,axis=1,keepdims=True),1e-9)
 for scope,m in masks.items():
  cnt=np.r_[0,np.cumsum(~(qual&m))]
  def use(h):return ((cnt[h+1:]-cnt[:-h-1])==0)
  for name,p in [('R0',p0),('KX',p1)]:
   c=(p[2:-2]-(p[:-4]+p[4:])*.5)*normal; k=use(4)
   if k.sum()<20:continue
   terms=[]
   for h in [10,100]:
    e=ndt[name][h:]-ndt[name][:-h]; ok=use(h)&(np.arange(len(e))%h==0)
    ef=(e*fwd[h//2:h//2+len(e)]).sum(1)
    terms += [ok.sum(), ef[ok].mean()*1000 if ok.any() else np.nan, q(np.linalg.norm(e[ok],axis=1))*1000 if ok.any() else np.nan]
   w.writerow([scope,name,k.sum(),q(c[k].sum(1))*1000,*terms,q(np.linalg.norm(p[m]-p0[m],axis=1))*1000])
# Common A rotation for both arms: translation-only sensitivity, not true candidate antenna attitude score.
epochs=np.load(F/'epochs_all-usable.npz');u=epochs['t'];g=F.parent/'fa17_autoeagle_main_loop44.jc4ccDGK'
r=np.genfromtxt(g/'gps44.csv',delimiter=',',names=True); ts=np.rint(r['timestamp']*1e9).astype('int64')
i=np.searchsorted(ts,u).clip(1,len(ts)-1);i-=abs(ts[i-1]-u)<abs(ts[i]-u)
pos=np.c_[r['ant1_enu_x'],r['ant1_enu_y']][i]
lever=Rotation.from_quat(at(a['t'],a['x'][:,3:7],u)).apply([3.247,0,.583])[:,:2]
gq=gvalid(u,t)
with open('frozen_gps.csv','w') as f:
 w=csv.writer(f);w.writerow('scope n rmse_R0_m rmse_KX_m'.split())
 for scope,mask in [('all',gq),('fast',gq&(epochs['speed']>30)),('fast_turn',gq&(epochs['speed']>30)&(abs(epochs['rate'])>.08))]+[(k,gq&(u>=l)&(u<h)) for k,(l,h) in wins.items()]:
  w.writerow([scope,mask.sum(),*[rm(np.linalg.norm((at(t,d[:,c:c+2],u)+lever-pos)[mask],axis=1)) for c in [1,6]]])

