import numpy as np,csv
t=np.loadtxt('timing.csv',delimiter=',',dtype='i8')
r=np.loadtxt('receipt.csv',delimiter=',',dtype='i8')
def get(i):return t[t[:,0]==i]
def join(src,dst):
 order=src.argsort(kind='stable'); ix=order[np.minimum(np.searchsorted(src[order],dst),len(src)-1)]
 return ix,src[ix]==dst
out=open('latency.csv','w');w=csv.writer(out);w.writerow('metric n mean_ms p50_ms p95_ms p99_ms max_ms min_ms'.split())
def stats(k,x):
 if len(x):w.writerow([k,len(x),*(np.r_[x.mean(),np.percentile(x,[50,95,99,100,0])]/1e6)])
imu=get(13);sched=get(14)
print('IMU',len(imu),'switched',imu[:,8].sum(),'epoch',np.unique(imu[:,7]),'mismatch frontier',sum(imu[:,1]!=imu[:,6]))
stats('fusion_and_output',imu[:,3]-imu[:,2]);stats('AB4_total',sched[:,3]-sched[:,2])
stats('AB4_publish_ticks',sched[np.isin(sched[:,1],get(0)[:,5]),3]-sched[np.isin(sched[:,1],get(0)[:,5]),2])
s=get(0)[:,1]
for i in [0,2,4,20,22,24]:
 a=get(i);u,c=np.unique(a[:,1],return_counts=True)
 print(i,len(a),'nonincreasing',sum(np.diff(a[:,1])<=0),'duplicate',sum(c>1),'maxgap',np.diff(u).max())
 s=np.intersect1d(s,u[c==1])
def aligned(i):
 a=get(i);return a[join(a[:,1],s)[0]]
ref=aligned(0)
ok=np.logical_and.reduce([(aligned(i)[:,5:8]==ref[:,5:8]).all(1) for i in [2,4,20,22,24]])
s=s[ok];ref=aligned(0)
print('same imu',len(s),'gap >10ms',sum(np.diff(s)>10000000))
np.save('slots.npy',s)
stats('cover_header',ref[:,5]-s)
for i in (11,12):
 a=get(i);j,k=join(a[:,1],ref[:,5]);print('sensor',i,k.sum())
 if k.any():
  stats(str(i)+'_callback_to_B',ref[k,2]-a[j[k],2]);stats(str(i)+'_cb_ros_age',a[j[k],4]-s[k])
j,k=join(imu[:,1],ref[:,5]);assert k.all()
stats('pre_schedule_age',imu[j,4]-s)
for i,n in zip([0,2,4,15,16],['B','C20','C50','A','Seed']):
 a=aligned(i) if i<5 else get(i)
 stats(n+'_publish',a[:,3]-a[:,2])
 b=r[r[:,0]==i];idx,m=join(b[:,1],a[:,1]);b=b[idx]
 print(n,len(a),m.sum())
 stats(n+'_sub_age',(b[:,3]-a[:,1])[m]);stats(n+'_dispatch',(b[:,2]-a[:,2])[m])
 if i<5:
  z=aligned(20+i);stats(n+'_pub_ros_age',z[:,4]-s)
  stats(n+'_from_sched',a[:,3]-imu[j,3])
  if i==0:bb=b;bm=m
  else:
   stats(n+'_minus_B_pub',a[:,3]-ref[:,3]);stats(n+'_minus_B_sub',(b[:,2]-bb[:,2])[m&bm])
np.savez('available.npz',s=s,end=np.maximum.reduce([aligned(i)[:,3] for i in [0,2,4]]),imu=ref[:,5])
out.close()
