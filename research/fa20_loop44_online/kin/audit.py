from pathlib import Path
import sys,csv,json,struct
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.integrate import cumulative_trapezoid
from scipy.ndimage import uniform_filter1d
from mcap.reader import make_reader
D=Path(__file__).resolve().parent
F=next(D.parent.parent.glob('fa17_autoeagle_main_loop44.jc4ccDGK')) if 'test' in sys.argv else D.parent
test='test' in sys.argv
P=F if test else D.parent
O=D/'test' if test else D
O.mkdir(exist_ok=True)
laps=json.load(open(F/'lap_selection.json'))['all_laps']
origin=laps[0]['start_ns']
def sec(t):return (np.asarray(t,dtype='i8')-origin)*1e-9
lo,hi=0,sec(laps[-1]['end_ns'])
names={'/localization/pose_twist_fusion_filter/kinematic_state':'A'}
if not test:
 for key,topic in zip(['B','C20','C50'],['b','c_tau20','c_tau50']):
  names['/localization/eskf/i7/'+topic+'_delay_0ms']=key
odom={}
for k in names.values():
 d=np.load(P/(k+'.npz'));q=(d['t']>=origin-2000000000)&(d['t']<laps[-1]['end_ns']+2000000000)
 odom[k]=list(zip(d['t'][q],*d['x'][q].T))
def col(f,cols,dtype=float):
 return np.loadtxt(P/f,delimiter=',',skiprows=1,usecols=cols,dtype=dtype,ndmin=2)
e='event_trace.csv'
st,bf,af=col(e,[1,2,3],'i8').T
src=col(e,[0],'U10').ravel()
a=col(e,[11,12,14,15,20,21,23,24,7,50,27])
t=sec(af);dt=(af-bf)[:,None]*1e-9
print('frontier regressions',sum(np.diff(t)<0),flush=True)
assert np.all(np.diff(t)>=0)
v=a[:,6:8];dp=a[:,2:4];trap=dt*(v+a[:,4:6])/2
terms={}
def add(k,x):terms[k]=np.cumsum(x,axis=0)
for label in np.unique(src):
 mask=(src==label)[:,None]
 if label=='KISTLER' and not test:
  stamps,axis=col('gain.csv',[0,1],'i8').T
  used=col(e,[43,44])
  accepted,innov,x,y=col('gain.csv',[2,3,5,6]).T
  rem=dp-trap
  for j in [0,1]:
   l=axis==j
   if not l.any():continue
   k=np.flatnonzero(mask[:,0]&(used[:,j]==1));idx=np.argsort(st[k],kind='stable');order=np.argsort(stamps[l],kind='stable')
   assert len(np.unique(st[k]))==len(k)
   assert len(np.unique(stamps[l]))==sum(l)
   idx=idx[np.searchsorted(st[k[idx]],stamps[l][order])]
   assert np.array_equal(st[k[idx]],stamps[l][order])
   direct=np.zeros_like(dp)
   direct[k[idx]]=np.nan_to_num((np.c_[x,y]*(innov*accepted)[:,None])[l][order])
   add('K'+str(j),direct);rem=rem-direct
  add('K_frontier_minus_direct',mask*rem)
 else:
  replay=(a[:,8]>1)[:,None] if label!='LIDAR' else (dt<=0)
  add(label,mask*~replay*(dp-trap))
  add(label+'_replay',mask*replay*(dp-trap))
add('event_gap',np.diff(a[:,:2],axis=0,prepend=a[:1,:2])-dp)
sel=(src!='IMU')&(a[:,9]==1)&(t>=0)&(t<hi)
np.savez(P/'corrections.npz',t=af[sel],size=np.linalg.norm((dp-trap)[sel],axis=1))
grid=np.arange(0,hi,.01)
def interp(t,x,g=grid):return np.column_stack([np.interp(g,t,z) for z in x.T])
def integral(v):return cumulative_trapezoid(v,dx=.01,axis=0,initial=0)
def residual(p,v):return p-integral(v)
def delta(z,h):return z[h:]-z[:-h]
out=open(O/'stats.csv','w');writer=csv.writer(out)
writer.writerow('scope mode ms axis term count mean_mm rms_mm p95abs_mm maxabs_mm peak_ns signed_peak_mm share rho_speed rho_acc rho_yaw rho_Kinnov rho_age rho_abs_speed rho_abs_acc rho_abs_yaw rho_abs_Kinnov rho_abs_age'.split())
lever=np.array([1.465,.172,.0403])
audit={}
for mode,rows in odom.items():
 u=sec([r[0] for r in rows]);keep=u>np.maximum.accumulate(np.r_[-np.inf,u[:-1]])
 x=np.asarray(rows)[keep,1:];u=u[keep]
 audit[mode]=dict(drop=int(sum(~keep)),gap_ms=float(np.max(np.diff(u))*1e3))
 assert u[0]<=0 and u[-1]>=grid[-1]
 R=Rotation.from_quat(x[:,3:7]);w=x[:,10:13]
 p=x[:,:2];vel=R.apply(x[:,7:10])[:,:2]
 arm=R.apply(np.broadcast_to(lever,w.shape))[:,:2];av=R.apply(np.cross(w,lever))[:,:2]
 yaw=np.unwrap(R.as_euler('xyz')[:,2])
 z=residual(interp(u,p),interp(u,vel));imu=residual(interp(u,p+arm),interp(u,vel+av))
 parts={'base':z,'imu':imu}
 if mode=='A':
  y=np.interp(grid,u,yaw);speed=np.interp(grid,u,x[:,7])
  acc=uniform_filter1d(np.gradient(speed,.01),25);rate=uniform_filter1d(np.gradient(y,.01),15)
  k=(src=='KISTLER')&np.isfinite(a[:,10]);bias=np.interp(grid,t[k],a[k,10])
  lid=t[(src=='LIDAR')&(a[:,9]==1)]
  age=grid-lid[np.searchsorted(lid,grid,'right')-1]
  factors=np.c_[speed,acc,rate,bias,age]
  left=np.searchsorted(t,u);right=np.searchsorted(t,u,'right')
  print('unmatched',sum(right==left));assert np.all(right>left)
  ix=left.copy()
  for j in np.flatnonzero(right-left>1):
   sl=slice(left[j],right[j]);ix[j]+=np.argmin(np.linalg.norm(a[sl,:2]-p[j]-arm[j],axis=1))
  mismatch=p+arm-a[ix,:2];audit[mode]['max_position_mismatch_m']=float(np.max(abs(mismatch)))
  for name,val in terms.items():parts[name]=interp(u,val[ix])
  parts['sampling']=interp(u,np.cumsum(trap,axis=0)[ix])-integral(interp(u,v[ix]))
  parts['publish_position']=interp(u,mismatch)
  parts['publish_velocity']=-integral(interp(u,vel+av-v[ix]))
  flat=np.c_[np.cos(yaw),np.sin(yaw)]
  r=lever[0]*flat+lever[1]*flat[:,::-1]*[-1,1]
  parts['lever_yaw']=-residual(interp(u,r),interp(u,r[:,::-1]*[-1,1]*w[:,2,None]))
  parts['lever_tilt']=z-imu-parts['lever_yaw']
  parts['closure']=z-sum(list(parts.values())[2:])
  parts['Ktotal']=sum(b for key,b in parts.items() if key.startswith('K'))
  baseline=z
 else:parts['change']=z-baseline
 for h in [2,5,10,20,50]:
  mid=grid[:-h]+h*.005;theta=np.interp(mid,grid,y)
  c,s=np.cos(theta),np.sin(theta)
  vecs={}
  for key,b in parts.items():
   dx,dy=delta(b,h).T*1000
   vecs[key]=np.c_[dx*c+dy*s,dy*c-dx*s]
  f=interp(grid,factors,mid)
  scopes={'all':mid> -1,'fast':f[:,0]>30}
  for l in laps:
   if l['id']==4 or h==10:scopes['lap'+str(l['id'])]=(grid[:-h]>=sec(l['start_ns']))&(grid[h:]<sec(l['end_ns']))
  if h==10:
   for j in range(5):scopes['NDT'+str(j*10)]=(f[:,4]>=.01*j)&((f[:,4]<.01*(j+1))|(j==4))
   np.savez_compressed(O/(mode+'_100ms.npz'),mid_ns=origin+np.rint(mid*1e9).astype('i8'),factors=f,**vecs)
  for scope,mask in scopes.items():
   if not mask.any():continue
   for axis in range(2):
    keys=list(vecs) if scope in ['all','fast','lap4'] else ['base','imu']
    X=np.stack([vecs[k][mask,axis] for k in keys]);Y=f[mask].T
    def corr(A,B):
     def unit(Z):
      Z=Z-Z.mean(1,keepdims=True);d=np.linalg.norm(Z,axis=1,keepdims=True)
      return Z/np.where(d<1e-9,np.nan,d)
     return unit(A)@unit(B).T
    cc=np.c_[corr(X,Y),corr(abs(X),abs(Y))]
    q=np.percentile(abs(X),95,axis=1)
    for j,(k,b) in enumerate(zip(keys,X)):
     i=np.argmax(abs(b))
     writer.writerow([scope,mode,10*h,['long','lat'][axis],k,len(b),b.mean(),np.sqrt(np.mean(b*b)),q[j],abs(b[i]),origin+round(mid[mask][i]*1e9),b[i],b@X[0]/(X[0]@X[0]),*cc[j]])
out.close()
print(audit)
(O/'checks.json').write_text(json.dumps(audit,indent=2))
