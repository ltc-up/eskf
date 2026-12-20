import os
from pathlib import Path
D=Path.cwd()
os.chdir(os.environ["U"])
import numpy as np,json,csv
from scipy.spatial.transform import Rotation
from scipy.signal import welch
from scipy.integrate import cumulative_trapezoid
wins=json.load(open('windows.json'));lo,hi=wins['lap0'][0],wins['lap7'][1]
f='observer/ticks.txt'
now,mono,ekf,ca,ct,t,tw=np.loadtxt(f,dtype='i8',usecols=range(7)).T
z=np.loadtxt(f,usecols=range(7,17));valid=(ekf==1)&(t>=lo)&(t<hi)
print('EKF all',sum(ekf),'no twist',sum((ekf==1)&(tw==0)),'race',valid.sum(),'no twist',sum(valid&(tw==0)))
a=np.load('A.npz');ix=np.searchsorted(a['t'],t).clip(0,len(a['t'])-1)
valid&=(a['t'][ix]==t)
print('exact A',valid.sum())
z=z[valid];a=a['x'][ix[valid]];now,mono,ca,ct,t,tw=[q[valid] for q in [now,mono,ca,ct,t,tw]]
def pct(q):return np.round(np.percentile(q,[0,50,95,99,100]),8)
def cog(x):
 R=Rotation.from_quat(x[:,3:7]);ang=R.as_euler('xyz');r,p,y=ang.T
 v=x[:,7:10]+np.cross(x[:,10:],[1.332,0,0])
 return np.c_[x[:,:3]+R.apply([1.332,0,0]),y,v,x[:,12],R.apply(v)[:,:2],(x[:,11]*np.sin(r)+x[:,12]*np.cos(r))/np.cos(p)]
o2=cog(a);o1=o2.copy();o1[:,:8]=z[:,1:9];o1[:,8:10]=Rotation.from_quat(a[:,3:7]).apply(z[:,5:8])[:,:2]
for k,x in {'twist_minus_A':tw-t,'cb_ros_twist_minus_A':ct-ca,'tick_age_A':now-t,'tick_age_twist':now-tw,'tick_dt_steady':np.diff(mono)}.items():print(k,pct(x*1e-6),sum(x!=0))
for k,x in {'native_formula':z[:,0]-1.734*a[:,12]-.189*a[:,10],'z_reversed':z[:,0]-1.734*a[:,12]+.189*a[:,10],'same_source':o2[:,5]}.items():print('abs vy diff',k,pct(abs(x-z[:,6])))
print('pos XYZ mm',pct(np.linalg.norm(o1[:,:3]-o2[:,:3],axis=1)*1000))
# Candidate identity inferred only when unique within configured freshness range
f='event_trace.csv'
types=np.loadtxt(f,delimiter=',',skiprows=1,dtype='U10',usecols=0)
k=np.loadtxt(f,delimiter=',',skiprows=1,dtype='i8',usecols=1)
y,vy,fused=np.loadtxt(f,delimiter=',',skiprows=1,usecols=[40,44,50]).T
m=(types=='KISTLER')&(vy==1)&(fused==1)
order=k[m].argsort();k=k[m][order];y=y[m][order]
span=100000000
j=np.searchsorted(k,tw-span);n=np.searchsorted(k,tw+span,'right')-j
counts=np.zeros(len(j),int);stamp=counts.copy()
for i in range(n.max()):
 idx=(j+i).clip(0,len(k)-1);b=(n>i)&(abs(y[idx]-z[:,0])<1e-7);counts+=b;stamp[b]=k[idx[b]]
q=counts==1
print('K match unique',sum(q),'ambiguous',sum(counts>1),'none',sum(counts==0),'A minus K ms',pct((t-stamp)[q]*1e-6))
av=np.load('available.npz');idx=np.searchsorted(av['end'],mono,'right')-1;assert idx.min()>=0
slot=av['s'][idx];print('latest published slot minus A',pct((slot-t)*1e-6))
pairs={'tick':{'O1':o1,'O2':o2},'aligned':{'O1':o1,'O2':o2}}
for name,mode in [('O3','C20'),('O4','C50'),('B','B')]:
 d=np.load(mode+'.npz');u=d['t'];x=cog(d['x']);x[:,3]=np.unwrap(x[:,3])
 ii=np.searchsorted(u,slot);assert np.array_equal(u[ii],slot)
 pairs['tick'][name]=x[ii]
 pairs['aligned'][name]=np.column_stack([np.interp(t-lo,u-lo,r) for r in x.T])
os.chdir(D)
from scipy.signal import csd
from mcap.writer import Writer
from rclpy.serialization import serialize_message
from geometry_msgs.msg import Vector3Stamped
from mcap.reader import make_reader
from pathlib import Path
# Separate temporal interpolation at physical Kistler stamps from legacy Z correction.
j=np.searchsorted(k,t);assert j.min()>0 and j.max()<len(k)
print('bracket ms',pct((k[j]-k[j-1])*1e-6))
for tag,value in [('O1Z',z[:,0]-1.734*a[:,12]+.189*a[:,10]),('O1T',np.interp(t-lo,k-lo,y)-1.734*a[:,12]-.189*a[:,10])]:
 x=o1.copy();x[:,5]=value;x[:,8:10]=Rotation.from_quat(a[:,3:7]).apply(x[:,4:7])[:,:2]
 for r in pairs.values():r[tag]=x
def q(x):return np.percentile(abs(x),95)
for key in ['B','O3']:
 old=pairs['tick'][key];aligned=pairs['aligned'][key]
 print(key,'age95ms',q((now-slot)*1e-6),'tick/raw, movement, aligned mm',*[q(np.linalg.norm(b[:,:2],axis=1))*1000 for b in (old-o2,old-aligned,aligned-o2)])
w=csv.writer(open('observer.csv','w'),lineterminator='\n')
w.writerow('scope condition mode n vx95 vy95 vy_rate95 pv100_mm yaw100_deg power5_20 gain1_3 phase1_3 coherence'.split())
for scope,tracks in pairs.items():
 time=mono if scope=='tick' else t;keep=np.r_[True,np.diff(time)>0];u=(time[keep]-time[0])*1e-9;g=np.arange(0,u[-1],.01)
 def grid(x):
  r=x[keep].copy();r[:,3]=np.unwrap(r[:,3]);return np.stack([np.interp(g,u,y) for y in r.T],1)
 ref=grid(o2);fast=ref[:,4]>30;turn=abs(ref[:,7])>.08
 for name,x in tracks.items():
  p=grid(x);r=p[:,[0,1,3]]-cumulative_trapezoid(p[:,8:11],dx=.01,axis=0,initial=0);r=r[10:]-r[:-10]
  for cond,m in [('all',fast|~fast),('fast_turn',fast&turn),('fast_straight',fast&(abs(ref[:,7])<.03)),('slow',~fast)]:
   # Use complete two-second segments, never concatenate disjoint turns.
   ids=np.arange(0,len(g)-199,100)[:,None]+np.arange(200);ids=ids[m[ids].all(1)]
   def spec(x,y):return csd(x[ids],y[ids],fs=100,nperseg=200,detrend='linear')[1].mean(0)
   b=ref[:,5];c=p[:,5];X=spec(b,b).real;Y=spec(c,c).real;Z=spec(b,c);co=abs(Z)**2/(X*Y);sel=(co>=.8)&np.isin(np.arange(len(X)),range(2,7))
   H=Z[sel].sum()/X[sel].sum() if sel.sum()>=2 and X[sel].sum()>.5*X[2:7].sum() else np.nan+1j*np.nan
   e=r[m[5:-5]]
   w.writerow([scope,cond,name,m.sum(),q((p-ref)[m,4]),q((p-ref)[m,5]),q(np.diff(c)[m[1:]]*100),q(np.linalg.norm(e[:,:2],axis=1))*1000,q(np.degrees(e[:,2])),Y[10:41].sum()*.5,abs(H),np.angle(H,deg=True),np.average(co[2:7],weights=X[2:7])])
# Vector3Stamped = body velocity, same state time, lap 4.
f='Loop44_FA21_lap4_CoG_velocity.mcap'
with open(f,'wb') as o:
 W=Writer(o);W.start(profile='ros2')
 schema='std_msgs/Header header\ngeometry_msgs/Vector3 vector\n'+'='*80+'\nMSG: std_msgs/Header\nbuiltin_interfaces/Time stamp\nstring frame_id\n'+'='*80+'\nMSG: builtin_interfaces/Time\nint32 sec\nuint32 nanosec\n'+'='*80+'\nMSG: geometry_msgs/Vector3\nfloat64 x\nfloat64 y\nfloat64 z\n'
 sid=W.register_schema('geometry_msgs/msg/Vector3Stamped','ros2msg',schema.encode())
 ch={n:W.register_channel('/FA21/'+n+'/cog_velocity','cdr',sid) for n in tracks}
 msg=Vector3Stamped();msg.header.frame_id='cog'
 for i in np.flatnonzero(keep&(t>=wins['lap4'][0])&(t<wins['lap4'][1])):
  h=int(t[i]);msg.header.stamp.sec,msg.header.stamp.nanosec=divmod(h,10**9)
  for n,x in pairs['aligned'].items():
   msg.vector.x,msg.vector.y,msg.vector.z=map(float,x[i,4:7]);W.add_message(ch[n],h,serialize_message(msg),h)
 W.finish()
with open(f,'rb') as o:print('messages',sum(1 for _ in make_reader(o,validate_crcs=True).iter_messages()))
