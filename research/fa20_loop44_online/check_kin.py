import numpy as np,csv,json
from pathlib import Path
d=np.load('kin/A_100ms.npz');t=d['mid_ns'];v,acc,rate,innov,age=d['factors'].T
laps=json.load(open('windows.json'))
out=open('kin/relations.csv','w');w=csv.writer(out)
w.writerow('scope term axis n mean rms p95abs peak correlation_v correlation_acc correlation_wz correlation_innov correlation_age corr_abs_v corr_abs_acc corr_abs_wz corr_abs_innov corr_abs_age'.split())
g={'all':v>-1,'fast_curve':(v>30)&(abs(rate)>.08),'straight':(v>30)&(abs(rate)<.03),'braking':acc< -3,'fast':v>30}
for k,(lo,hi) in laps.items():g[k]=(t>=lo)&(t<hi)
for k,m in g.items():
 for name in ['base','Ktotal','LIDAR_replay','lever_yaw','sampling','closure']:
  for j in (0,1,2):
   a=d[name][m];x=a[:,j] if j<2 else np.linalg.norm(a,axis=1)
   z=np.c_[x,d['factors'][m]]
   w.writerow([k,name,['lon','lat','xy'][j],len(x),x.mean(),np.mean(x*x)**.5,*np.percentile(abs(x),[95,100]),*np.corrcoef(z.T)[0,1:],*np.corrcoef(abs(z.T))[0,1:]])
out.close()
# Test 20Hz phase on single steps instead of only on two-period windows.
e='event_trace.csv'
src=np.loadtxt(e,skiprows=1,delimiter=',',usecols=0,dtype='U10')
stamp,front,replay,fused=np.loadtxt(e,skiprows=1,delimiter=',',usecols=(1,3,7,50),dtype='i8').T
print('replay counts',np.percentile(replay,[50,95,99,100]),'total',sum(replay))
l=(src=='LIDAR')&(fused==1);print('lidar unique events',sum(l),len(np.unique(stamp[l])))
for mode in ['A','B','C20','C50']:
 d=np.load(mode+'.npz');s=d['t'];x=d['x']
 from scipy.spatial.transform import Rotation
 p=x[:,:2];vel=Rotation.from_quat(x[:,3:7]).apply(x[:,7:10])[:,:2]
 z=np.linalg.norm(np.diff(p,axis=0)-.5*np.diff(s)[:,None]*1e-9*(vel[1:]+vel[:-1]),axis=1)*1000
 n=np.diff(np.searchsorted(front[l],s,side='left'));m=(s[:-1]>=t[0])&(s[1:]<=t[-1])&(x[:-1,7]>30)
 for b in [0,1]:
  a=z[m&((n>0)==b)]
  print(mode,'NDT front bucket',b,len(a),np.round(np.percentile(a,[50,95,99,100]),3))
