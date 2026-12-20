import numpy as np, json,csv,sys
from scipy.spatial.transform import Rotation
from scipy.integrate import cumulative_trapezoid
from scipy.signal import butter,sosfiltfilt,welch,csd
from scipy.ndimage import uniform_filter1d
from pathlib import Path
from collections import defaultdict
wins=json.load(open('windows.json'))
modes='B C20 C50'.split()
if 'split' in sys.argv:modes+='C16 H1 H2 H3 H4'.split()
data=defaultdict(list)
def pct(x):return np.percentile(abs(x),[50,95,99,100])
def q(x):return pct(x)[1]
def rms(x):return np.sqrt(np.mean(x*x))
def vec(p,d):return (p*d).sum(1)
def read(w,m,lo,hi):
 f=np.load(m+".npz");t=f["t"];k=(t>=lo-20000000)&(t<=hi+20000000);x=np.c_[t[k],f["x"][k]];t=t[k]-lo
 assert np.all(np.diff(t)>0)
 R=Rotation.from_quat(x[:,4:8]);roll,pitch,yaw=R.as_euler('xyz').T
 rate=(x[:,12]*np.sin(roll)+x[:,13]*np.cos(roll))/np.cos(pitch)
 return t,np.c_[x[:,1:3],np.unwrap(yaw),R.apply(x[:,8:11])[:,:2],rate,x[:,8:10]]
def sp(a,b,w,m,k):
 n=min(len(a),200);p=dict(fs=100,nperseg=n,noverlap=n//2,detrend='linear')
 f,X=welch(a,**p);_,Y=welch(b,**p);_,Z=csd(a,b,**p)
 for l,h in [(1,3),(3,8),(5,20),(8,20),(20,40)]:
  g=(f>=l)&(f<=h if h==3 else f<h)
  coh=abs(Z)**2/np.maximum(X*Y,1e-35)
  s=g&(coh>=.8)&(X>=X[g].max()*.05)
  valid=s.sum()>=2 and X[s].sum()>.5*X[g].sum() and X[g].sum()*(f[1]-f[0])>1e-8
  phase=np.angle(Z[s].sum(),deg=True) if valid else np.nan
  gain=abs(Z[s].sum())/X[s].sum() if valid else np.nan
  data['spectra'].append([w,m,k,l,h,np.sqrt(Y[g].sum()/X[g].sum()),gain,phase,np.average(coh[g],weights=X[g]),s.sum(),np.sqrt(X[g].sum()*(f[1]-f[0]))])
  if l==1:first=(gain,phase)
 return first
for w,(lo,hi) in wins.items():
 t,x=read(w,'B',lo,hi)
 start,end=(t[0],t[-1]) if w in ('w550','w809','w1217') else (0,hi-lo)
 g=np.arange(start+20000000,end-20000000,20000000,dtype=np.int64)
 def interp(z,s):return np.column_stack([np.interp(s,t,y) for y in z.T])
 for m in modes:
  u,a=read(w,m,lo,hi);assert np.array_equal(t,u),(w,m,len(t),len(u))
  p=interp(a,g);v=p[:,3:5];r=p[:,:3]-cumulative_trapezoid(p[:,3:6],dx=.02,axis=0,initial=0)
  if m=='B':
   ref=p;ch=p[2:,:2]-p[:-2,:2];normal=np.c_[-ch[:,1],ch[:,0]]/np.maximum(1e-10,np.linalg.norm(ch,axis=1)[:,None])
   side=np.c_[-np.sin(p[:,2]),np.cos(p[:,2])];forward=side[:,::-1]*[1,-1]
   vel=p[:,6];om=uniform_filter1d(p[:,5],15);acc=uniform_filter1d(np.gradient(vel,.02),25)
   cond={'straight':abs(om)<.03,'fast_straight':(abs(om)<.03)&(vel>30),'fast_turn':(abs(om)>.08)&(vel>30),'left':om>.08,'right':om<-.08,'brake':acc< -3,'accel':acc>1,'vy':abs(p[:,7])>.5}
  chord=-500*vec(np.diff(p[:,:2],2,axis=0),normal)
  clean=-500*vec(np.diff(r[:,:2],2,axis=0),normal)
  err=r[5:]-r[:-5];d=p-ref;lat=vec(d[:,:2],side)*1000;lon=vec(d[:,:2],forward)*1000
  phi=np.rad2deg(np.angle(np.exp(1j*d[:,2])))
  if m=='B':base=q(chord)
  z=interp(a,np.arange(t[0],t[-1],10000000))
  if m=='B':
   Z=z;N=np.c_[-np.sin(z[:,2]),np.cos(z[:,2])]
  def high(z):
   return vec(z[2:,:2]+z[:-2,:2]-2*z[1:-1,:2],N[1:-1])*1000
  gain,phase=sp(high(Z),high(z),w,m,'lateral_second_mm')
  sp(np.diff(Z[:,2]),np.diff(z[:,2]),w,m,'yaw_step_rad')
  sp(Z[:,6],z[:,6],w,m,'vx')
  sp(Z[:,7],z[:,7],w,m,'vy')
  def band(z):return vec(sosfiltfilt(butter(4,[1,3],fs=100,btype='bandpass',output='sos'),z[:,:2],axis=0),N)[75:-75]
  bg=rms(band(z))/rms(band(Z))
  data['metrics'].append([w,m,len(chord),*pct(chord),100*(1-q(chord)/base),q(clean),q(np.linalg.norm(err[:,:2],axis=1)*1000),q(np.rad2deg(err[:,2])),q(np.hypot(lat,lon)),q(lat),q(lon),q(phi),q(d[:,6]),q(d[:,7]),bg,gain,phase])
  for k,mask in cond.items():
   idx=mask[1:-1]
   if idx.sum()>=20:data['conditions'].append([w,m,k,idx.sum(),q(chord[idx]),q(clean[idx]),q(lat[mask]),q(phi[mask]),q(d[mask,6]),q(d[mask,7])])
  np.savez(w+'.'+m+'.npz',time=g,p=p,chord=chord,clean=clean,lat=lat,lon=lon,phi=phi,err=err)
 print(w,[(r[1],round(r[4],2),round(r[7]),round(r[11],2),round(r[-1],1)) for r in data['metrics'] if r[0]==w],flush=True)
headers={'metrics':'window mode n p50 p95 p99 max improvement_pct decurved95_mm pv100_95_mm yaw100_95_deg xy95_mm lat95_mm long95_mm heading95_deg vx95 vy95 band_rms_ratio H1gain phase_deg','conditions':'window mode condition n p95 clean95 lat95 heading95 vx95 vy95','spectra':'window mode signal low high rms_ratio H1gain phase_deg weighted_coherence selected_bins input_rms','cost':'window mode operation n us50 us95 us99 usmax'}
for k,b in data.items():
 with open(k+'.csv','w') as f:
  wr=csv.writer(f);wr.writerow(headers[k].split());wr.writerows(b)
