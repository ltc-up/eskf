import sys,json
from pathlib import Path
import numpy as np,rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation
B=Path('/media/ltc/新加卷/autoeagle/eskf_data/datasets/SIM-0/20261207T073901Z_autoverse_eav24_template_eav26_can2026_cropped/rosbag')
topics={'/flyeagle/ground_truth':'geometry_msgs/msg/PoseStamped','/sensor/kistler/measurement':'eav25_bsu_msgs/msg/Kistler','/vehicle/eav26_bsu/wheels_speed':'eav26_bsu_msgs/msg/WheelSpeed','/vehicle/eav26_bsu/psa_status':'eav26_bsu_msgs/msg/PsaStatus','/sensor/bosch/imu':'sensor_msgs/msg/Imu'}
r=rosbag2_py.SequentialReader();r.open(rosbag2_py.StorageOptions(uri=str(B),storage_id='mcap'),rosbag2_py.ConverterOptions('',''));r.set_filter(rosbag2_py.StorageFilter(topics=list(topics)));d={k:[] for k in topics}
def ts(h):return h.stamp.sec+h.stamp.nanosec*1e-9
while r.has_next():
 t,p,_=r.read_next();m=deserialize_message(p,get_message(topics[t]));d[t].append(m)
g=d['/flyeagle/ground_truth'];t=np.array([ts(m.header) for m in g]);p=np.array([[m.pose.position.y,m.pose.position.x,-m.pose.position.z] for m in g]);q=Rotation.from_euler('z',90,degrees=True)*Rotation.from_quat([[m.pose.orientation.x,m.pose.orientation.y,m.pose.orientation.z,m.pose.orientation.w] for m in g]);p-=q.apply([1.5,0,.31]);v=np.gradient(p,t,axis=0);bv=q.inv().apply(v);yaw=np.unwrap(q.as_euler('xyz')[:,2]);rate=np.gradient(yaw,t);speed=np.linalg.norm(v[:,:2],axis=1);curv=np.abs(rate)/np.maximum(speed,.5);acc=np.gradient(bv[:,0],t)
def score(name,tm,val):
 idx=np.searchsorted(t,tm).clip(1,len(t)-1);ok=(tm>=t[0])&(tm<=t[-1])&(t[idx]-t[idx-1]<.03);idx=np.where(abs(tm-t[idx-1])<abs(tm-t[idx]),idx-1,idx);err=val-bv[idx,0];mask={'all':ok,'stationary':ok&(speed[idx]<1),'low':ok&(speed[idx]>=1)&(speed[idx]<10),'high_straight':ok&(speed[idx]>=25)&(curv[idx]<.005),'high_bend':ok&(speed[idx]>=25)&(curv[idx]>=.005),'accelerate':ok&(acc[idx]>1),'brake':ok&(acc[idx]<-1)}
 out={}
 for key,z in mask.items():
  x=err[z];out[key]={'n':int(len(x)),'mean':float(x.mean()),'rmse':float(np.sqrt(np.mean(x*x))),'p95':float(np.percentile(abs(x),95)),'p99':float(np.percentile(abs(x),99))} if len(x) else None
 return out
w=d['/vehicle/eav26_bsu/wheels_speed'];tw=np.array([ts(m.header) for m in w]);rw=np.array([[m.fl_rad_s,m.fr_rad_s,m.rl_rad_s,m.rr_rad_s] for m in w])*.30672
s=d['/vehicle/eav26_bsu/psa_status'];st=np.array([ts(m.header) for m in s]);steer=np.array([m.actual_pos_rad for m in s]);si=np.searchsorted(st,tw).clip(1,len(st)-1);si=np.where(abs(tw-st[si-1])<abs(tw-st[si]),si-1,si);wheel=rw[:,2:].mean(axis=1)*np.cos(steer[si]*1.10430802e-04)
k=d['/sensor/kistler/measurement'];tk=np.array([ts(m.header) for m in k]);kv=np.array([[m.velocity_raw.x,m.velocity_raw.y] for m in k]);wi=np.searchsorted(tw,tk).clip(1,len(tw)-1);wi=np.where(abs(tk-tw[wi-1])<abs(tk-tw[wi]),wi-1,wi)
pred_vy=np.interp(tk,t,bv[:,1])+3.157*np.interp(tk,t,rate);vyerr=kv[:,1]-pred_vy;res_vy={'mean':float(vyerr.mean()),'rmse':float(np.sqrt(np.mean(vyerr**2))),'p95':float(np.percentile(abs(vyerr),95)),'high_bend_rmse':float(np.sqrt(np.mean(vyerr[(speed[np.searchsorted(t,tk).clip(0,len(t)-1)]>=25)&(curv[np.searchsorted(t,tk).clip(0,len(t)-1)]>=.005)]**2)))}
res={'kistler_vy':res_vy,'steer_range':np.percentile(abs(steer),[50,95,99,100]).tolist(),'gt_yawrate_range':np.percentile(abs(rate),[50,95,99,100]).tolist(),'counts':{k:len(v) for k,v in d.items()},'wheel':score('wheel',tw,wheel),'kistler':score('kistler',tk,kv[:,0]),'wheel_at_kistler':score('wheel_at_kistler',tk,wheel[wi]),'wheel_spread':{'rear_abs_p95':float(np.percentile(abs(rw[:,2]-rw[:,3]),95)),'front_abs_p95':float(np.percentile(abs(rw[:,0]-rw[:,1]),95))},'kistler_wheel_diff':{'mean':float(np.mean(kv[:,0]-wheel[wi])),'p95_abs':float(np.percentile(abs(kv[:,0]-wheel[wi]),95))},'time_delta_ms_p95':float(np.percentile(abs(tk-tw[wi]),95)*1000)}
gi=np.searchsorted(t,tk).clip(1,len(t)-1);gi=np.where(abs(tk-t[gi-1])<abs(tk-t[gi]),gi-1,gi);ke=kv[:,0]-bv[gi,0];we=wheel[wi]-bv[gi,0];delta=abs(kv[:,0]-wheel[wi]);rear=abs(rw[wi,2]-rw[wi,3]);frontrear=abs(rw[wi,:2].mean(axis=1)-rw[wi,2:].mean(axis=1));classes={'agree':delta<.25,'disagree':delta>.5,'disagree_rear_consistent':(delta>.5)&(rear<.35),'disagree_rear_consistent_nohardbrake':(delta>.5)&(rear<.35)&(acc[gi]>-1)};res['discrepancy_groups']={};
for label,mask in classes.items():
 res['discrepancy_groups'][label]={'n':int(mask.sum()),'k_rmse':float(np.sqrt(np.mean(ke[mask]**2))),'w_rmse':float(np.sqrt(np.mean(we[mask]**2))),'wheel_better_fraction':float(np.mean(abs(we[mask])<abs(ke[mask]))),'k_p95':float(np.percentile(abs(ke[mask]),95)),'w_p95':float(np.percentile(abs(we[mask]),95))} if mask.sum() else None
print(json.dumps(res,indent=2));Path('/tmp/sim5_probe.json').write_text(json.dumps(res,indent=2))
