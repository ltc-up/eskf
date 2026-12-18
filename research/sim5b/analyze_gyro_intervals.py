from pathlib import Path
import csv,json
import numpy as np
exec((Path(__file__).resolve().parents[1]/'sim5/probe_velocity.py').read_text().split("res={'kistler_vy'")[0])
from scipy.integrate import cumulative_trapezoid
p=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/eskf_ndt_omp_full2/events.csv')
with p.open() as f:lid=np.array(sorted({int(x['event_stamp_ns'])*1e-9 for x in csv.DictReader(f) if x['source']=='LIDAR' and x['accepted']=='1'}))
imu=d['/sensor/bosch/imu'];ti=np.array([ts(m.header) for m in imu]);wz=np.array([m.angular_velocity.z for m in imu]);cum=cumulative_trapezoid(wz,ti,initial=0);valid=(lid>=ti[0])&(lid<=ti[-1])&(lid>=t[0])&(lid<=t[-1]);lid=lid[valid];dt=np.diff(lid);d_imu=np.diff(np.interp(lid,ti,cum));d_gt=np.diff(np.interp(lid,t,yaw));err=np.rad2deg(d_imu-d_gt);mid=(lid[:-1]+lid[1:])/2;gi=np.searchsorted(t,mid).clip(0,len(t)-1);sp=speed[gi];cv=curv[gi]
out={'interval_count':len(err),'dt_ms_p95':float(np.percentile(dt,95)*1000),'by_condition':{}}
for name,z in {'all':dt<.2,'high_bend':(dt<.2)&(sp>=25)&(cv>=.005),'high_straight':(dt<.2)&(sp>=25)&(cv<.005)}.items():
 e=err[z];out['by_condition'][name]={'n':int(len(e)),'mean_deg':float(e.mean()),'rmse_deg':float(np.sqrt(np.mean(e*e))),'p95_abs_deg':float(np.percentile(abs(e),95))}
print(json.dumps(out,indent=2));Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-5B/gyro_intervals.json').write_text(json.dumps(out,indent=2))
