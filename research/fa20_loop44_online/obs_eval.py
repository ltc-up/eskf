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
out=open('observer/comparison.csv','w');w=csv.writer(out);w.writerow('scope group mode n dxy95_mm dvx95 dvy95 dyaw95_deg dwz95 pv100mm yaw100deg vy_rate95 vy5_20_power wz5_20_power'.split())
for scope,tracks in pairs.items():
 time=mono if scope=='tick' else t
 keep=np.r_[True,np.diff(time)>0]
 for group,(l,h) in {'race':(lo,hi),'lap4':wins['lap4']}.items():
  m=keep&(t>=l)&(t<h)
  u=(time[m]-time[m][0])*1e-9;g=np.arange(0,u[-1],.01)
  for name,x in tracks.items():
   v=x[m].copy();v[:,3]=np.unwrap(v[:,3]);p=np.column_stack([np.interp(g,u,r) for r in v.T])
   z=p[:,[0,1,3]]-cumulative_trapezoid(p[:,8:11],dx=.01,axis=0,initial=0)
   r=z[10:]-z[:-10];d=v-o2[m];d[:,3]=np.angle(np.exp(1j*d[:,3]))
   def q(x):return np.percentile(abs(x),95)
   def power(x):
    f,S=welch(x,fs=100,nperseg=400);return S[(f>=5)&(f<=20)].sum()*.25
   w.writerow([scope,group,name,len(u),q(np.linalg.norm(d[:,:2],axis=1))*1000,q(d[:,4]),q(d[:,5]),q(np.degrees(d[:,3])),q(d[:,7]),q(np.linalg.norm(r[:,:2],axis=1))*1000,q(np.degrees(r[:,2])),q(np.diff(p[:,5])*100),power(p[:,5]),power(p[:,7])])
out.close()
