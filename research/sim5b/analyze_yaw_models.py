from pathlib import Path
exec((Path(__file__).resolve().parents[1] / 'sim5/probe_velocity.py').read_text().split("res={'kistler_vy'")[0])
import json
from pathlib import Path
L=2.971;track=1.524;xk=3.157
s=d['/vehicle/eav26_bsu/psa_status'];st=np.array([ts(m.header) for m in s]);steer=np.array([m.actual_pos_rad for m in s]);
imu=d['/sensor/bosch/imu'];ti=np.array([ts(m.header) for m in imu]);m0=np.array([m.angular_velocity.z for m in imu]);
def near(a,x):
 i=np.searchsorted(a,x).clip(1,len(a)-1);return np.where(abs(x-a[i-1])<abs(x-a[i]),i-1,i)
si=near(st,tk);wi=near(tw,tk);ii=near(ti,tk);gi=near(t,tk);delta=steer[si]/57.3
vx=kv[:,0];vy=kv[:,1];m1=vx*np.tan(delta)/L;m3=(rw[wi,3]-rw[wi,2])/track
# M2 uses the IMU to transport Kistler velocity from x=3.157m to rear axle x=0.
vyrear=vy-xk*m0[ii];m2=(vx*np.tan(delta)-vyrear)/L
truth=rate[gi];sp=speed[gi];cv=curv[gi];a=acc[gi];beta=np.arctan2(vyrear,np.maximum(abs(vx),.5))
masks={'all':np.ones(len(tk),bool),'low':(sp>=1)&(sp<10),'high_straight':(sp>=25)&(cv<.005),'high_bend':(sp>=25)&(cv>=.005),'accel':a>1,'brake':a< -1,'low_sideslip':(sp>=10)&(abs(beta)<np.deg2rad(2)),'high_sideslip':(sp>=10)&(abs(beta)>=np.deg2rad(2))}
out={'parameters':{'wheelbase_m':L,'rear_track_m':track,'kistler_x_from_rear_m':xk,'steering_ratio':57.3},'m2_uses_m0_for_lever_correction':True,'by_condition':{}}
for name,z in masks.items():
 out['by_condition'][name]={'n':int(z.sum())}
 for k,pred in {'M0_imu':m0[ii],'M1_bicycle':m1,'M2_vyrear':m2,'M3_rear_wheel':m3}.items():
  e=pred[z]-truth[z];out['by_condition'][name][k]={'rmse_rad_s':float(np.sqrt(np.mean(e*e))),'bias_rad_s':float(e.mean()),'p95_abs_rad_s':float(np.percentile(abs(e),95))}
print(json.dumps(out,indent=2));Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-5B/yaw_models.json').write_text(json.dumps(out,indent=2))
