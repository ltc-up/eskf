import numpy as np,os,csv,json
from pathlib import Path
from scipy.spatial.transform import Rotation
U=Path(os.environ['U']);F=next(U.parent.glob('fa17_auto*'))
g=np.load(F/'vectornav_raw.npz');a=np.load(U/'A.npz');x=a['x'];t=a['t'];u=np.load(U/'epochs_all-usable.npz')['t']
gt=np.rint(g['gps1__timestamp']*1e9).astype('i8')-75000000
i=np.searchsorted(gt,u);assert np.array_equal(gt[i],u)
vel=g['gps1__velned'][i][:,[1,0,2]]*[1,1,-1]
def at(t,v):
 return np.stack([np.interp(u-u[0],t-u[0],y) for y in v.T],1)
R=Rotation.from_quat(at(t,x[:,3:7]));omega=at(t,x[:,10:]);vb=at(t,x[:,7:10]);arm=[3.247,0,.583]
gps=R.inv().apply(vel)-np.cross(omega,arm)
f=U/'event_trace.csv';m=np.loadtxt(f,delimiter=',',skiprows=1,dtype='U10',usecols=0)=='KISTLER'
kt=np.loadtxt(f,delimiter=',',skiprows=1,dtype='i8',usecols=1)[m]
z=np.loadtxt(f,delimiter=',',skiprows=1,usecols=[39,40,43,44,50])[m]
kv=[]
for j in [0,1]:
 ok=(z[:,2+j]==1)&(z[:,4]==1);s=kt[ok];q=s.argsort();s=s[q];assert np.diff(s).min()>0
 assert np.diff(s)[np.searchsorted(s,u)-1].max()<20000000
 kv.append(at(s,z[ok,j][q,None])[:,0])
k=np.array(kv).T-np.cross(omega,[3.066,0,.189])[:,:2]
# Residual of integrated velocity vs map displacement at GPS antenna (one second).
p=x[:,:3]+Rotation.from_quat(x[:,3:7]).apply(arm)
v=Rotation.from_quat(x[:,3:7]).apply(x[:,7:10]+np.cross(x[:,10:],arm))
from scipy.integrate import cumulative_trapezoid
I=at(t,cumulative_trapezoid(v,(t-t[0])*1e-9,axis=0,initial=0));p=at(t,p)
speed=vb[:,0];om=omega[:,2]
w=csv.writer(open('doppler.csv','w'),lineterminator='\n');w.writerow('group signal axis n mean rms abs95'.split())
for name,m in {'fast':speed>30,'straight':(speed>30)&(abs(om)<.03),'left':(speed>30)&(om>.08),'right':(speed>30)&(om<-.08),**{k:(u>=l)&(u<h) for k,(l,h) in json.load(open(U/'windows.json')).items()}}.items():
 def emit(key,d):
  for j in (0,1):
   r=d[:,j];w.writerow([name,key,j,len(r),r.mean(),np.mean(r*r)**.5,np.percentile(abs(r),95)])
 emit('gps-A',(gps-vb)[m]);emit('gps-K',(gps[:,:2]-k)[m])
 idx=np.flatnonzero(m[:-5]&m[5:]&((u[5:]-u[:-5])<1050000000))
 dg=cumulative_trapezoid(vel,(u-u[0])*1e-9,axis=0,initial=0)
 for key,y in [('disp-A',p-I),('disp-gps',p-dg),('gpsInt-A',dg-I)]:
  d=y[idx+5]-y[idx];d[:,2]=0;emit(key,R[idx+2].inv().apply(d))
w2=csv.writer(open('speed_bins.csv','w'),lineterminator='\n');w2.writerow('start end n source mean_speed_delta rms p95_abs'.split())
for lo in range(0,80,10):
 m=(speed>=lo)&(speed<lo+10)
 if m.sum()<5:continue
 for key,r in [('A',vb),('K',np.c_[k,vb[:,2]])]:
  # Antenna speed norm eliminates yaw projection; K lacks vz, so use A vertical speed.
  diff=np.linalg.norm(vel,axis=1)-np.linalg.norm(r+np.cross(omega,arm),axis=1)
  y=diff[m];w2.writerow([lo,lo+10,len(y),key,y.mean(),np.mean(y*y)**.5,np.percentile(abs(y),95)])
