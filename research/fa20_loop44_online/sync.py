import numpy as np,struct,json
from pathlib import Path
from mcap.reader import make_reader
rows=[]
with next(Path('ndt_capture').glob('*.mcap')).open('rb') as f:
 for schema,ch,msg in make_reader(f).iter_messages(topics=['/localization/twist_estimator/twist_from_ins']):
  b=msg.data[4:];sec,n,sz=struct.unpack_from('<iII',b)
  rows.append((sec*10**9+n,struct.unpack_from('<d',b,((12+sz+7)&~7)+8)[0]))
t=np.array([r[0] for r in rows]);y=np.array([r[1] for r in rows]);assert np.all(np.diff(t)>0)
wins=json.load(open('windows.json'))
f='observer/ticks.txt';ekf,h,k=np.loadtxt(f,usecols=[2,5,6],dtype='i8').T
vy,vx,o1,wz,vbase=np.loadtxt(f,usecols=[7,12,13,15,16]).T
d=np.load('A.npz');m=np.searchsorted(d['t'],h).clip(0,len(d['t'])-1);wx=d['x'][m,10]
a=np.searchsorted(t,h).clip(0,len(t)-1);b=np.searchsorted(t,k).clip(0,len(t)-1)
ok=(ekf==1)&(t[a]==h)&(t[b]==k)&(d['t'][m]==h)
print('twist recorder vs native max',max(abs(y[b[ok]]-vy[ok])))
parts={'mixed_epoch':vy-y[a],'sign':-.378*wx,'same_epoch_sensor_minus_estimate':y[a]-3.066*wz+.189*wx-vbase}
total=o1-(vbase+1.332*wz)
parts['float']=total-sum(parts.values());parts['total']=total
import csv
out=open('observer/vy_terms.csv','w');w=csv.writer(out)
w.writerow('group total matched different term mean rms p95abs maxabs share'.split())
for scope,(l,r) in {'race':(wins['lap0'][0],wins['lap7'][1]),**wins}.items():
 mask=(h>=l)&(h<r)&(ekf==1)
 for tag,sel in [('all',ok),('fast_curve',ok&(vx>30)&(abs(wz)>.08)),('different',ok&(k!=h))]:
  j=mask&sel
  for name,x in parts.items():
   v=x[j];z=total[j]
   w.writerow([scope+'_'+tag,mask.sum(),len(v),sum(k[j]!=h[j]),name,v.mean(),np.mean(v**2)**.5,*np.percentile(abs(v),[95,100]),v@z/(z@z)])
out.close()
