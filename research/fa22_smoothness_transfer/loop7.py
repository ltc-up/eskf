import csv,json,sys,numpy as np
from pathlib import Path
from mcap.reader import make_reader
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from vectornav_msgs.msg import GpsGroup
from scipy.spatial.transform import Rotation as R
case=Path(sys.argv[1]);raw=Path(sys.argv[2]); train=Path(sys.argv[3])
def ns(h):return h.stamp.sec*10**9+h.stamp.nanosec
e=[]
with next((case/'eskf_ndt_mcap').glob('*.mcap')).open('rb') as f:
 for _,_,m in make_reader(f).iter_messages(topics=['/localization/pose_twist_fusion_filter/kinematic_state']):
  x=deserialize_message(m.data,Odometry); q=x.pose.pose.orientation; v=x.twist.twist.linear; w=x.twist.twist.angular
  e.append((ns(x.header),[q.x,q.y,q.z,q.w,v.x,v.y,v.z,w.x,w.y,w.z]))
t=np.array([z[0] for z in e],dtype='int64'); x=np.array([z[1] for z in e]); assert np.all(np.diff(t)>0)
arm=[3.247,0,.583]; y=R.from_quat(x[:,:4]).apply(x[:,4:7]+np.cross(x[:,7:],arm)); va=np.linalg.norm(y[:,:2],axis=1)
# Pick one exposed high-speed span per 120s block using recorded state speed only. No residual used.
window=[]; origin=1791984957733924379
for block in range(300,1420,120):
 ids=np.flatnonzero((t>=origin+block*10**9)&(t<origin+(block+120)*10**9))
 if not len(ids):continue
 h=ids[(va[ids]>=12)&(va[ids]<=20)]; runs=np.split(h,np.flatnonzero(np.diff(h)>1)+1)
 r=max(runs,key=len)
 if len(r)<200:continue
 center=int(t[r[len(r)//2]])
 l=max(int(t[r[0]]),center-6*10**9);b=min(int(t[r[-1]]),center+6*10**9);window.append((l,b))
print('formal samples/peak and selected windows',len(t),va.max(),[(round((l-origin)*1e-9,2),round((b-origin)*1e-9,2)) for l,b in window],flush=True)
rows=[]
with raw.open('rb') as f:
 reader=make_reader(f);assert reader.get_summary()
 for j,(l,b) in enumerate(window):
  for _,_,m in reader.iter_messages(topics=['/vectornav/raw/gps'],start_time=l-10**9,end_time=b+10**9):
   g=deserialize_message(m.data,GpsGroup)
   if g.fix!=8 or not(g.group_fields&0x80) or np.hypot(g.posu.x,g.posu.y)>.30:continue
   tt=ns(g.header); sd=np.hypot(g.velned.x,g.velned.y)
   if not np.isfinite(sd):continue
   if l<=tt-75_000_000<=b and l<=tt<=b:rows.append((j,tt,sd,g.posu.x,g.posu.y))
print('valid GPS',len(rows),flush=True)
if not rows: raise SystemExit('No qualified held-out GPS; do not relax quality.')
A=np.load(train/'A.npz'); tg=np.load(train/'epochs_all-usable.npz')['t']; gps=np.load(train.parent/'fa17_autoeagle_main_loop44.jc4ccDGK/vectornav_raw.npz')
ga=np.rint(gps['gps1__timestamp']*1e9).astype('int64')-75_000_000; ix=np.searchsorted(ga,tg);assert (ga[ix]==tg).all()
gg=np.linalg.norm(gps['gps1__velned'][ix,:2],axis=1)
xx=np.column_stack([np.interp(tg-tg[0],A['t']-tg[0],u) for u in A['x'].T]);v=np.linalg.norm(R.from_quat(xx[:,3:7]).apply(xx[:,7:10]+np.cross(xx[:,10:13],arm))[:,:2],axis=1)
g=(gg>=12)&(gg<=20); delta=gg[g]-v[g]; constant=delta.mean(); beta=v[g]@delta/(v[g]@v[g]); print('Loop44 frozen train coefficient',constant,beta,flush=True)
ar=np.array(rows,dtype=[('w','i4'),('t','i8'),('gps','f8'),('U','f8'),('V','f8')])
with open('loop7_midspeed.csv','w') as f,open('loop7_epochs.csv','w') as s:
 wr=csv.writer(f); ew=csv.writer(s)
 wr.writerow('window header_shift_ms n gps_mean mean_gps_minus_A rmse_raw rmse_constant rmse_scale beta_local'.split()); ew.writerow('window gps_header_ns shift_ms gps_speed predicted_antenna_speed omega_z'.split())
 for shift in (-75,0):
  u=ar['t']+shift*1_000_000; ix=np.searchsorted(t,u); inside=(ix>0)&(ix<len(t));ix=ix.clip(1,len(t)-1); inside&=(t[ix]-t[ix-1]<21_000_000)
  vv=np.interp(u-t[0],t-t[0],va);wz=np.interp(u-t[0],t-t[0],x[:,9]);valid=inside&(ar['gps']>=12)&(ar['gps']<=20)
  for i in np.flatnonzero(valid):ew.writerow([ar['w'][i],ar['t'][i],shift,ar['gps'][i],vv[i],wz[i]])
  for key,m in [('all',valid),('straight',valid&(abs(wz)<.03)),('bend',valid&(abs(wz)>.08))]+[(str(j),valid&(ar['w']==j)) for j in range(len(window))]:
   if m.sum()<5:continue
   b=vv[m];d=ar['gps'][m]-b;rm=lambda x:np.sqrt(np.mean(x*x));wr.writerow([key,shift,len(b),ar['gps'][m].mean(),d.mean(),rm(d),rm(d-constant),rm(d-beta*b),b@d/(b@b)])

