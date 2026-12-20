import csv,sys,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as R
E=Path(sys.argv[1]); P=E/'fa15_loop32_map1224_2026-12-18/manual_03'; F=E/'fa20_98GjKQGV'
def rd(path,cols,numeric=float,skip=1):
 return np.loadtxt(path,delimiter=',',skiprows=skip,usecols=cols,dtype=numeric,ndmin=2)
def interp(q,t,x):return np.column_stack([np.interp(q-q[0],t-q[0],z) for z in x.T])
def gps(path,u):
 x=np.load(path); t=np.rint(x['gps1__timestamp']*1e9).astype('int64')-75_000_000;i=np.searchsorted(t,u);assert np.array_equal(t[i],u)
 v=x['gps1__velned'][i][:,[1,0,2]]*[1,1,-1]; s=np.linalg.norm(v[:,:2],axis=1);dt=(u[2:]-u[:-2])*1e-9
 near=np.r_[False,(np.diff(u)[:-1]<250_000_000)&(np.diff(u)[1:]<250_000_000),False]
 return s,np.r_[np.nan,(s[2:]-s[:-2])/dt,np.nan],near
def group(F,loop):
 L=loop==32; f=F/'event_trace.csv'; typ=rd(f,[0],'U10')[:,0]; en=rd(f,[1,3,48],'int64'); z=rd(f,[23,24,25,39,40,43,44,50])
 mask=typ=='KISTLER'; t=en[mask,0]; k=z[mask,3:]
 if L:
  u=rd(F/'gps_lever_sensitivity.csv',[1,3],'int64');u=u[u[:,1]==1,0]
  gs,acc,good=gps(F/'vectornav_raw.npz',u)
  tr=F/'seed_trace.csv'; ts=rd(tr,[3],'int64')[:,0]; q=rd(tr,[8,9,10,11]); take=np.r_[True,np.diff(ts)>0];ts,q=ts[take],q[take];assert (np.diff(ts)>0).all()
  r=R.from_quat(interp(u,ts,q)); wh=10_000_000
  om=(R.from_quat(interp(u-wh,ts,q)).inv()*R.from_quat(interp(u+wh,ts,q))).as_rotvec()/(2*wh*1e-9)
  # use the velocity from the last commit with the same frontier physical timestamp, at or before publish wall if available; no wall in log, so last revision.
  assert (np.diff(en[:,1])>=0).all()
  ix=np.searchsorted(en[:,1],ts,'right')-1; eq=en[ix,1]==ts;print('Loop32 Seed Headers, matched event frontier',len(ts),eq.sum(),flush=True)
  assert eq.mean()>.98
  v=r.inv().apply(interp(u,ts[eq],z[ix[eq],:3]))-np.cross(om,[-.044,.172,.0403])
  offsets=([1.738,0,.583],[3.247,0,.583])
  lap=((u-u[0])//65_000_000_000).astype(int)
 else:
  u=np.load(F/'epochs_all-usable.npz')['t'];gs,acc,good=gps(E/'fa17_autoeagle_main_loop44.jc4ccDGK/vectornav_raw.npz',u)
  a=np.load(F/'A.npz'); v=interp(u,a['t'],a['x'][:,7:10]);om=interp(u,a['t'],a['x'][:,10:13]); r=R.from_quat(interp(u,a['t'],a['x'][:,3:7]))
  lap=np.full(len(u),-1)
  for j,(l,h) in enumerate(json.load(open(F/'windows.json')).values()):lap[(u>=l)&(u<h)]=j
  offsets=([3.247,0,.583],)
 vals=[]
 for j in range(2):
  mask=(k[:,2+j]==1)&(k[:,4]==1); o=np.argsort(t[mask]); s=t[mask][o]; obs=k[mask,j][o]; assert np.all(np.diff(s)>0)
  ix=np.searchsorted(s,u).clip(1,len(s)-1);good&=(u>=s[0])&(u<=s[-1])&(s[ix]-s[ix-1]<20_000_000)
  vals.append(interp(u,s,obs[:,None])[:,0])
 kv=np.c_[np.array(vals).T-np.cross(om,[1.557 if L else 3.066,0,.189])[:,:2],v[:,2]]
 out={}
 for arm in offsets:
  for name,vv in [('state',v),('kistler',kv)]:
   speed=np.linalg.norm(r.apply(vv+np.cross(om,arm))[:,:2],axis=1)
   for scope,cond in [('overlap',np.ones(len(u),bool)),('straight',abs(om[:,2])<.03),('steady', (abs(om[:,2])<.03)&(abs(acc)<1)),('accel',acc>1),('brake',acc< -1)]:
    use=good&(lap>=0)&(gs>=8)&(gs<=15)&cond
    out[arm[0],name,scope]=np.c_[speed,gs-speed,acc,lap][use]
 return out
a=group(P,32);b=group(F,44)
w=csv.writer(open('transfer.csv','w'));w.writerow('source scope train test test_gps_arm n blocks mean raw_rmse constant_rmse scale_rmse accel_rmse combined_rmse transferred_scale own_scale'.split())
for x in ('state','kistler'):
 for scope in ('overlap','straight','steady','accel','brake'):
  for train,test,arm,tr,te in [(44,32,1.738,b,a),(44,32,3.247,b,a),(32,44,3.247,a,b)]:
   old=tr[(3.247 if train==44 else 1.738,x,scope)]; new=te[arm,x,scope]
   if min(len(old),len(new))<10: continue
   def mats(o):v,_,t,_=o.T;return [np.ones((len(v),1)),v[:,None],t[:,None],np.c_[v,t]]
   fit=[np.linalg.lstsq(m,old[:,1],rcond=None)[0] for m in mats(old)]
   err=new[:,1]; own=np.linalg.lstsq(mats(new)[1],err,rcond=None)[0][0]
   vals=[np.sqrt(np.mean(z*z)) for z in [err]+[err-m@k for m,k in zip(mats(new),fit)]]
   w.writerow([x,scope,train,test,arm,len(new),len(set(new[:,3])),err.mean(),*vals,fit[1][0],own])

